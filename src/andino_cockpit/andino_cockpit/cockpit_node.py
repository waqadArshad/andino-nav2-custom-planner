#!/usr/bin/env python3
"""
Andino spatial cockpit — rescue / exploration HRI over ROS 2.

A* vs Dijkstra vs D* Lite, click goals, spawn debris for incremental replan demo.
"""
from __future__ import annotations

import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path as FsPath
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def path_to_points(msg: NavPath) -> List[Dict[str, float]]:
    return [{"x": p.pose.position.x, "y": p.pose.position.y} for p in msg.poses]


class CockpitState:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.robot: Optional[Dict[str, float]] = None
        self.path: List[Dict[str, float]] = []
        self.path_astar: List[Dict[str, float]] = []
        self.path_dijkstra: List[Dict[str, float]] = []
        self.path_dstar: List[Dict[str, float]] = []
        self.map_meta: Optional[Dict[str, Any]] = None
        self.occupied: List[Tuple[int, int]] = []
        # World-frame lethal cells from live Nav2 costmap (Gazebo objects via lidar)
        self.dynamic: List[Dict[str, float]] = []
        self.last_goal: Optional[Dict[str, float]] = None
        self.metrics: Optional[Dict[str, Any]] = None
        self.active_algorithm: str = "astar"
        self.debris: List[Dict[str, float]] = []

    def set_robot(self, x, y, yaw) -> None:
        with self._lock:
            self.robot = {"x": x, "y": y, "yaw": yaw}

    def set_path(self, poses) -> None:
        with self._lock:
            self.path = poses

    def set_path_astar(self, poses) -> None:
        with self._lock:
            self.path_astar = poses

    def set_path_dijkstra(self, poses) -> None:
        with self._lock:
            self.path_dijkstra = poses

    def set_path_dstar(self, poses) -> None:
        with self._lock:
            self.path_dstar = poses

    def set_map(self, meta, occupied) -> None:
        with self._lock:
            self.map_meta = meta
            self.occupied = occupied

    def set_goal(self, x, y, yaw) -> None:
        with self._lock:
            self.last_goal = {"x": x, "y": y, "yaw": yaw}

    def set_metrics(self, metrics) -> None:
        # Do NOT take active_algorithm from metrics — Nav2 cache hits often
        # republish an old compare (still saying dstar) and would snap the
        # A*/D* toggle back after the user clicks a different mode.
        with self._lock:
            self.metrics = metrics

    def set_active_algorithm(self, name: str) -> None:
        with self._lock:
            self.active_algorithm = name

    def set_debris(self, cells: List[Dict[str, float]]) -> None:
        with self._lock:
            self.debris = cells

    def set_dynamic(self, cells: List[Dict[str, float]]) -> None:
        with self._lock:
            self.dynamic = cells

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "robot": self.robot,
                "path": list(self.path),
                "path_astar": list(self.path_astar),
                "path_dijkstra": list(self.path_dijkstra),
                "path_dstar": list(self.path_dstar),
                "map": self.map_meta,
                "occupied": list(self.occupied),
                "dynamic": list(self.dynamic),
                "goal": self.last_goal,
                "metrics": self.metrics,
                "active_algorithm": self.active_algorithm,
                "debris": list(self.debris),
                "scenario": "rescue_exploration",
            }


STATE = CockpitState()
GOAL_PUBLISHER = None
MODE_PUBLISHER = None
DEBRIS_PUBLISHER = None
NODE_CLOCK = None


class CockpitHTTPHandler(BaseHTTPRequestHandler):
    web_root: FsPath = FsPath(".")

    def log_message(self, fmt: str, *args) -> None:
        pass

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, code: int, obj: Any) -> None:
        self._send(code, json.dumps(obj).encode("utf-8"), "application/json")

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            self._send(
                200,
                (self.web_root / "index.html").read_bytes(),
                "text/html; charset=utf-8",
            )
            return
        if path == "/api/state":
            self._send_json(200, STATE.snapshot())
            return
        safe = path.lstrip("/").replace("..", "")
        file_path = self.web_root / safe
        if file_path.is_file():
            ctype = "text/plain"
            if safe.endswith(".css"):
                ctype = "text/css"
            elif safe.endswith(".js"):
                ctype = "application/javascript"
            self._send(200, file_path.read_bytes(), ctype)
            return
        self._send_json(404, {"error": "not found"})

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length) if length else b"{}"
        try:
            payload = json.loads(raw.decode("utf-8") or "{}")
        except json.JSONDecodeError:
            self._send_json(400, {"error": "invalid json"})
            return

        if path == "/api/goal":
            try:
                x = float(payload["x"])
                y = float(payload["y"])
                yaw = float(payload.get("yaw", 0.0))
            except (KeyError, TypeError, ValueError):
                self._send_json(400, {"error": "need x, y"})
                return
            if not publish_goal(x, y, yaw):
                self._send_json(503, {"error": "goal publisher not ready"})
                return
            STATE.set_goal(x, y, yaw)
            self._send_json(200, {"ok": True, "x": x, "y": y, "yaw": yaw})
            return

        if path == "/api/algorithm":
            name = str(payload.get("algorithm", "")).strip().lower()
            if name in ("a*", "a_star"):
                name = "astar"
            if name in ("dstar_lite", "d*"):
                name = "dstar"
            if name not in ("astar", "dijkstra", "dstar"):
                self._send_json(400, {"error": "astar|dijkstra|dstar"})
                return
            if not publish_mode(name):
                self._send_json(503, {"error": "mode publisher not ready"})
                return
            STATE.set_active_algorithm(name)
            self._send_json(200, {"ok": True, "algorithm": name})
            return

        if path == "/api/debris":
            action = str(payload.get("action", "add")).lower()
            if action == "clear":
                ok = publish_debris({"action": "clear"})
            else:
                try:
                    body = {
                        "action": "add",
                        "x": float(payload["x"]),
                        "y": float(payload["y"]),
                        "radius": float(payload.get("radius", 0.55)),
                        "replace": bool(payload.get("replace", False)),
                    }
                except (KeyError, TypeError, ValueError):
                    self._send_json(400, {"error": "need x,y for debris"})
                    return
                ok = publish_debris(body)
            if not ok:
                self._send_json(503, {"error": "debris publisher not ready"})
                return
            self._send_json(200, {"ok": True, "action": action})
            return

        self._send_json(404, {"error": "not found"})


def publish_goal(x, y, yaw) -> bool:
    global GOAL_PUBLISHER, NODE_CLOCK
    if GOAL_PUBLISHER is None:
        return False
    msg = PoseStamped()
    msg.header.frame_id = "map"
    if NODE_CLOCK is not None:
        msg.header.stamp = NODE_CLOCK.now().to_msg()
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    GOAL_PUBLISHER.publish(msg)
    return True


def publish_mode(name: str) -> bool:
    global MODE_PUBLISHER
    if MODE_PUBLISHER is None:
        return False
    msg = String()
    msg.data = name
    MODE_PUBLISHER.publish(msg)
    return True


def publish_debris(payload: Dict[str, Any]) -> bool:
    global DEBRIS_PUBLISHER
    if DEBRIS_PUBLISHER is None:
        return False
    msg = String()
    msg.data = json.dumps(payload)
    DEBRIS_PUBLISHER.publish(msg)
    return True


class CockpitNode(Node):
    def __init__(self) -> None:
        super().__init__("andino_cockpit")
        self.declare_parameter("http_port", 8080)
        self.declare_parameter("map_stride", 2)
        port = int(self.get_parameter("http_port").value)
        self._map_stride = int(self.get_parameter("map_stride").value)
        self._have_amcl = False

        global GOAL_PUBLISHER, MODE_PUBLISHER, DEBRIS_PUBLISHER, NODE_CLOCK
        NODE_CLOCK = self.get_clock()
        GOAL_PUBLISHER = self.create_publisher(PoseStamped, "goal_pose", 10)
        MODE_PUBLISHER = self.create_publisher(String, "planner_mode", 10)
        DEBRIS_PUBLISHER = self.create_publisher(String, "planner_debris", 10)

        self.create_subscription(NavPath, "plan", self._on_plan, 10)
        self.create_subscription(NavPath, "planner_path_astar", self._on_path_astar, 10)
        self.create_subscription(
            NavPath, "planner_path_dijkstra", self._on_path_dijkstra, 10
        )
        self.create_subscription(NavPath, "planner_path_dstar", self._on_path_dstar, 10)
        self.create_subscription(String, "planner_metrics", self._on_metrics, 10)
        self.create_subscription(String, "planner_debris_state", self._on_debris_state, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "amcl_pose", self._on_amcl, 10
        )
        self.create_subscription(Odometry, "odom", self._on_odom, 10)

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, "map", self._on_map, map_qos)
        # Live Nav2 costmap — this is what sees Gazebo-dropped boxes via lidar
        costmap_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.create_subscription(
            OccupancyGrid,
            "/global_costmap/costmap",
            self._on_costmap,
            costmap_qos,
        )
        self._last_costmap_pub = 0.0
        self._static_map: Optional[OccupancyGrid] = None

        web_root = self._resolve_web_root()
        CockpitHTTPHandler.web_root = web_root
        self._httpd = ThreadingHTTPServer(("0.0.0.0", port), CockpitHTTPHandler)
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()
        self.get_logger().info(
            f"Rescue/exploration cockpit http://127.0.0.1:{port}/ "
            "(A* · Dijkstra · D* Lite + debris)"
        )

    def _resolve_web_root(self) -> FsPath:
        here = FsPath(__file__).resolve()
        src_web = here.parents[1] / "web"
        if (src_web / "index.html").is_file():
            return src_web
        try:
            share = FsPath(get_package_share_directory("andino_cockpit")) / "web"
            if (share / "index.html").is_file():
                return share
        except Exception:
            pass
        return src_web

    def _on_plan(self, msg: NavPath) -> None:
        STATE.set_path(path_to_points(msg))

    def _on_path_astar(self, msg: NavPath) -> None:
        STATE.set_path_astar(path_to_points(msg))

    def _on_path_dijkstra(self, msg: NavPath) -> None:
        STATE.set_path_dijkstra(path_to_points(msg))

    def _on_path_dstar(self, msg: NavPath) -> None:
        STATE.set_path_dstar(path_to_points(msg))

    def _on_metrics(self, msg: String) -> None:
        try:
            STATE.set_metrics(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _on_debris_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            STATE.set_debris(list(data.get("cells", [])))
        except json.JSONDecodeError:
            pass

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self._have_amcl = True
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        STATE.set_robot(p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w))

    def _on_odom(self, msg: Odometry) -> None:
        if self._have_amcl:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        STATE.set_robot(p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w))

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._static_map = msg
        info = msg.info
        stride = max(1, self._map_stride)
        occupied = []
        w, h = info.width, info.height
        data = msg.data
        for my in range(0, h, stride):
            row = my * w
            for mx in range(0, w, stride):
                if data[row + mx] >= 50:
                    occupied.append((mx, my))
        STATE.set_map(
            {
                "resolution": info.resolution,
                "width": w,
                "height": h,
                "origin_x": info.origin.position.x,
                "origin_y": info.origin.position.y,
                "stride": stride,
            },
            occupied,
        )

    def _static_occupied_at(self, wx: float, wy: float) -> bool:
        """True if the static /map already has an obstacle here."""
        m = self._static_map
        if m is None:
            return False
        info = m.info
        mx = int((wx - info.origin.position.x) // info.resolution)
        my = int((wy - info.origin.position.y) // info.resolution)
        if not (0 <= mx < info.width and 0 <= my < info.height):
            return False
        return m.data[my * info.width + mx] >= 50

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        """Show sensed obstacles that are not on the static map (e.g. Gazebo boxes)."""
        import time as _time

        now = _time.monotonic()
        if now - self._last_costmap_pub < 0.35:
            return
        self._last_costmap_pub = now

        info = msg.info
        w, h = info.width, info.height
        data = msg.data
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        stride = max(1, int(0.08 / max(res, 1e-6)))
        robot = STATE.robot
        rx = robot["x"] if robot else 0.0
        ry = robot["y"] if robot else 0.0
        # Prefer cells near the robot so a dropped box isn't drowned out by
        # far-away inflation elsewhere on the map.
        near: List[Tuple[float, float, float]] = []  # dist2, x, y
        for my in range(0, h, stride):
            row = my * w
            for mx in range(0, w, stride):
                # 100 = lethal obstacle in OccupancyGrid costmaps; skip soft inflation
                if data[row + mx] < 100:
                    continue
                wx = ox + (mx + 0.5) * res
                wy = oy + (my + 0.5) * res
                if self._static_occupied_at(wx, wy):
                    continue
                # Also skip if static map has obstacle within ~1 cell (inflation bleed)
                if self._static_occupied_at(wx + res, wy) or self._static_occupied_at(
                    wx - res, wy
                ):
                    continue
                if self._static_occupied_at(wx, wy + res) or self._static_occupied_at(
                    wx, wy - res
                ):
                    continue
                d2 = (wx - rx) * (wx - rx) + (wy - ry) * (wy - ry)
                near.append((d2, wx, wy))
        near.sort(key=lambda t: t[0])
        dynamic = [{"x": wx, "y": wy} for _, wx, wy in near[:1500]]
        STATE.set_dynamic(dynamic)

    def destroy_node(self) -> bool:
        try:
            self._httpd.shutdown()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CockpitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
