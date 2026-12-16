#!/usr/bin/env python3
"""
Custom Nav2 planner — A* / Dijkstra / incremental path repair.

The repair mode is called "dstar" in the code and topics because the idea comes
from D*, but it is not textbook D* Lite (see dstar_lite.py).

Lecture 6: A*, Dijkstra, D* for incremental replan.
Lecture 7 app area: robot exploration & path planning (rescue-style debris).
"""
from __future__ import annotations

import copy
import json
import math
import struct
import threading
import time
from typing import Dict, List, Optional, Set, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String, ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray
from create_plan_msgs.srv import CreatePlan

from path_planner_ex.dstar_lite import DStarLitePlanner, inflate_debris
from path_planner_ex.map_gap_fill import fill_narrow_gaps, overlay_filled

# OccupancyGrid from Nav2: 100 = lethal. Mid inflation still costs extra.
# Narrow under-crate gaps are sealed via fill_gap_m on /map (not huge inflation).
BLOCKED_THRESHOLD = 80
LETHAL_THRESHOLD = 99
UNKNOWN_COST = 50.0
OCCUPIED_COST = float("inf")

NEIGHBORS = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (-1, -1, math.sqrt(2.0)),
)

Cell = Tuple[int, int]


class PathPlannerExNode(Node):

    def __init__(self):
        super().__init__("path_planner_ex_node")
        self.declare_parameter("algorithm", "astar")  # astar | dijkstra | dstar
        # Seal free gaps narrower than this (under-crate lidar holes). 0 = off.
        self.declare_parameter("fill_gap_m", 0.7)
        self.declare_parameter("fill_safety_m", 0.2)
        self._algorithm = self.get_parameter("algorithm").get_parameter_value().string_value.lower()
        if self._algorithm in ("a*", "a_star"):
            self._algorithm = "astar"
        if self._algorithm in ("dstar_lite", "d*"):
            self._algorithm = "dstar"
        if self._algorithm not in ("astar", "dijkstra", "dstar"):
            self._algorithm = "astar"
        self._fill_gap_m = float(self.get_parameter("fill_gap_m").value)
        self._fill_safety_m = float(self.get_parameter("fill_safety_m").value)

        costmap_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )
        self._costmap: Optional[OccupancyGrid] = None
        self._static_map: Optional[OccupancyGrid] = None
        self._filled_cells: Set[Cell] = set()
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._costmap_cb, costmap_qos
        )
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, map_qos)
        self.create_subscription(String, "planner_mode", self._on_mode, 10)
        self.create_subscription(String, "planner_debris", self._on_debris, 10)

        self.metrics_pub = self.create_publisher(String, "planner_metrics", 10)
        self.path_astar_pub = self.create_publisher(Path, "planner_path_astar", 10)
        self.path_dijkstra_pub = self.create_publisher(Path, "planner_path_dijkstra", 10)
        self.path_dstar_pub = self.create_publisher(Path, "planner_path_dstar", 10)
        self.debris_pub = self.create_publisher(String, "planner_debris_state", 10)
        self.debris_markers_pub = self.create_publisher(
            MarkerArray, "planner_debris_markers", 10
        )
        # Fake lidar hits for Nav2 costmaps so local controller + inflation see debris
        # (markers alone are RViz-only; without this DWB cuts through the "free" gap).
        self.debris_cloud_pub = self.create_publisher(
            PointCloud2, "planner_debris_cloud", 10
        )
        # Filled under-crate gaps → Nav2 costmap (so local controller also refuses them)
        self.keepout_cloud_pub = self.create_publisher(
            PointCloud2, "planner_keepout_cloud", 10
        )

        self._compare_lock = threading.Lock()
        self._dstar_lock = threading.Lock()
        self._compare_generation = 0
        self._plan_cache: Optional[Dict] = None
        self._last_metrics_json: Optional[str] = None
        # Last comparison made when the path had to change (goal, debris, metrics)
        self._held_compare: Optional[Dict] = None
        self._dstar = DStarLitePlanner()
        self._pending_changed_cells: Set[Cell] = set()
        self._debris_cloud_cells: List[Dict] = []
        self._keepout_cloud_cells: List[Dict] = []

        self.srv = self.create_service(CreatePlan, "create_plan", self.create_plan_cb)
        # Keep publishing so costmap observations do not go stale
        self.create_timer(0.5, self._republish_debris_cloud)
        self.create_timer(1.0, self._republish_keepout_cloud)
        self.get_logger().info(
            f"path_planner_ex ready (active={self._algorithm}, "
            f"fill_gap_m={self._fill_gap_m}) | "
            "A*/Dijkstra/incremental repair | rescue debris via planner_debris"
        )

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self._static_map = msg
        info = msg.info
        self._filled_cells = fill_narrow_gaps(
            msg.data,
            info.width,
            info.height,
            info.resolution,
            fill_gap_m=self._fill_gap_m,
            safety_m=self._fill_safety_m,
        )
        self._keepout_cloud_cells = []
        for mx, my in self._filled_cells:
            wx = info.origin.position.x + (mx + 0.5) * info.resolution
            wy = info.origin.position.y + (my + 0.5) * info.resolution
            self._keepout_cloud_cells.append({"x": wx, "y": wy})
        self.get_logger().info(
            f"Map gap-fill: sealed {len(self._filled_cells)} cells "
            f"(fill_gap_m={self._fill_gap_m}, safety_m={self._fill_safety_m})"
        )
        self._republish_keepout_cloud()
        # Force planner to pick up the new mask on next costmap tick
        self._plan_cache = None

    def _costmap_cb(self, msg: OccupancyGrid) -> None:
        info = msg.info
        data = list(msg.data)
        filled = self._filled_cells
        if filled:
            sm = self._static_map
            if (
                sm is None
                or sm.info.width != info.width
                or sm.info.height != info.height
                or abs(sm.info.resolution - info.resolution) > 1e-6
            ):
                self.get_logger().warn(
                    "Gap-fill mask size/resolution does not match costmap — "
                    "planning without fill this tick"
                )
            else:
                data = overlay_filled(data, info.width, info.height, filled, lethal=100)

        # Store the overlaid grid so A*/Dijkstra/Repair all share the same sealed map
        planning = OccupancyGrid()
        planning.header = msg.header
        planning.info = msg.info
        planning.data = data
        self._costmap = planning
        self._dstar.set_map(
            info.width,
            info.height,
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
            data,
        )
        # Drop a cached path as soon as lidar/costmap makes it illegal (e.g. shelf legs).
        cached = self._plan_cache
        if cached is not None and not path_is_free(cached["path"], self._dstar):
            self._plan_cache = None

    def _on_mode(self, msg: String) -> None:
        mode = msg.data.strip().lower()
        if mode in ("astar", "a*", "a_star"):
            self._algorithm = "astar"
        elif mode in ("dijkstra", "dij"):
            self._algorithm = "dijkstra"
        elif mode in ("dstar", "dstar_lite", "d*"):
            self._algorithm = "dstar"
        else:
            self.get_logger().warn(
                f"Unknown planner_mode '{msg.data}' (use astar|dijkstra|dstar)"
            )
            return
        self._plan_cache = None
        # Keep republished metrics from claiming the wrong active mode
        if self._last_metrics_json:
            try:
                data = json.loads(self._last_metrics_json)
                data["active"] = self._algorithm
                self._last_metrics_json = json.dumps(data)
            except (json.JSONDecodeError, TypeError, KeyError):
                pass
        self.get_logger().info(f"Active Nav2 planner set to {self._algorithm}")

    def _on_debris(self, msg: String) -> None:
        """
        JSON commands:
          {"action":"add","x":1.0,"y":2.0,"radius":0.6}
          {"action":"clear"}
        """
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn("Bad planner_debris JSON")
            return

        action = str(payload.get("action", "add")).lower()
        if action == "clear":
            with self._dstar_lock:
                changed = self._dstar.clear_debris()
                self._dstar.reset_search()  # next D* plan is a fresh baseline
            self._pending_changed_cells |= changed
            self._plan_cache = None
            self._held_compare = None
            self._publish_debris_state()
            self.get_logger().info(f"Debris cleared ({len(changed)} cells)")
            return

        try:
            x = float(payload["x"])
            y = float(payload["y"])
            radius = float(payload.get("radius", 0.45))
        except (KeyError, TypeError, ValueError):
            self.get_logger().warn("debris add needs x,y,(radius)")
            return

        if self._costmap is None:
            self.get_logger().warn("No costmap yet — cannot place debris")
            return

        replace = bool(payload.get("replace", False))
        with self._dstar_lock:
            old: Set[Cell] = set()
            if replace and self._dstar.debris:
                # Swap debris field without wiping the warm path tree
                old = self._dstar.clear_debris()
            added = self._dstar.add_debris_disk(x, y, radius)
        self._pending_changed_cells |= old | added
        self._plan_cache = None
        if replace:
            self._held_compare = None
        self._publish_debris_state()
        self.get_logger().info(
            f"Rescue debris at ({x:.2f},{y:.2f}) r={radius:.2f} → "
            f"{len(added)} cells"
            + (f" (replaced {len(old)})" if old else "")
        )

    def _publish_debris_state(self) -> None:
        # Include halo so costmap marks a thick disk (then Nav2 inflation expands more)
        zone = inflate_debris(self._dstar.debris) if self._dstar.debris else set()
        cells = []
        for mx, my in zone:
            wx, wy = self._dstar.map_to_world(mx, my)
            cells.append({"x": wx, "y": wy})
        self._debris_cloud_cells = cells
        msg = String()
        # Cockpit still wants the raw debris cells for the red overlay
        raw = []
        for mx, my in self._dstar.debris:
            wx, wy = self._dstar.map_to_world(mx, my)
            raw.append({"x": wx, "y": wy})
        msg.data = json.dumps({"count": len(raw), "cells": raw[:2000]})
        self.debris_pub.publish(msg)
        self._publish_debris_markers(raw)
        self._publish_debris_cloud(cells)

    def _republish_debris_cloud(self) -> None:
        self._publish_xy_cloud(self.debris_cloud_pub, self._debris_cloud_cells, z=0.15)

    def _republish_keepout_cloud(self) -> None:
        self._publish_xy_cloud(self.keepout_cloud_pub, self._keepout_cloud_cells, z=0.12)

    def _publish_debris_cloud(self, cells: List[Dict]) -> None:
        self._publish_xy_cloud(self.debris_cloud_pub, cells, z=0.15)

    def _publish_xy_cloud(self, pub, cells: List[Dict], z: float = 0.15) -> None:
        """PointCloud2 in map frame for Nav2 obstacle layers."""
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "map"
        cloud = PointCloud2()
        cloud.header = header
        cloud.height = 1
        cloud.width = len(cells)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * len(cells)
        cloud.is_dense = True
        buf = bytearray()
        for c in cells:
            buf.extend(struct.pack("<fff", float(c["x"]), float(c["y"]), float(z)))
        cloud.data = bytes(buf)
        pub.publish(cloud)

    def _publish_debris_markers(self, cells: List[Dict]) -> None:
        """RViz markers for rescue debris (not Gazebo physics)."""
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        # Clear previous
        clear = Marker()
        clear.header.frame_id = "map"
        clear.header.stamp = stamp
        clear.ns = "rescue_debris"
        clear.id = 0
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        # One sphere per cluster center + a few samples (keep RViz light)
        if cells:
            xs = [c["x"] for c in cells]
            ys = [c["y"] for c in cells]
            cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
            span = max(
                max(xs) - min(xs),
                max(ys) - min(ys),
                self._dstar.resolution * 4,
            )
            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = stamp
            sphere.ns = "rescue_debris"
            sphere.id = 1
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = cx
            sphere.pose.position.y = cy
            sphere.pose.position.z = 0.25
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = span + 0.3
            sphere.scale.y = span + 0.3
            sphere.scale.z = 0.5
            sphere.color = ColorRGBA(r=1.0, g=0.35, b=0.2, a=0.55)
            arr.markers.append(sphere)
        self.debris_markers_pub.publish(arr)

    def create_plan_cb(self, request, response):
        goal_pose = request.goal
        start_pose = request.start
        time_now = self.get_clock().now().to_msg()

        self.get_logger().info(
            f"Plan request: start=({start_pose.pose.position.x:.2f}, "
            f"{start_pose.pose.position.y:.2f}) "
            f"goal=({goal_pose.pose.position.x:.2f}, {goal_pose.pose.position.y:.2f}) "
            f"active={self._algorithm} debris={len(self._dstar.debris)}"
        )

        if self._costmap is None:
            self.get_logger().warn("No global costmap yet — empty path")
            response.path = empty_path(goal_pose.header.frame_id, time_now)
            return response

        # Cache for Nav2 replan spam (same goal / nearby start). Only reuse a path
        # that is still free of debris and of obstacles on the latest costmap.
        cached = self._plan_cache
        if (
            cached is not None
            and cached["algorithm"] == self._algorithm
            and not self._pending_changed_cells
            and pose_close(cached["goal"], goal_pose, 0.15)
            and pose_close(cached["start"], start_pose, 0.45)
            and path_is_free(cached["path"], self._dstar)
        ):
            response.path = cached["path"]
            self._publish_active_path(response.path)
            # Republish last metrics so cockpit recovers after refresh / late subscribe
            if self._last_metrics_json:
                try:
                    data = json.loads(self._last_metrics_json)
                    data["active"] = self._algorithm
                    self._last_metrics_json = json.dumps(data)
                except (json.JSONDecodeError, TypeError, KeyError):
                    pass
                mmsg = String()
                mmsg.data = self._last_metrics_json
                self.metrics_pub.publish(mmsg)
            self.get_logger().info(
                f"Cache hit ({self._algorithm}): {len(response.path.poses)} poses"
            )
            return response

        changed = set(self._pending_changed_cells)
        self._pending_changed_cells.clear()

        active = self._run_active(start_pose, goal_pose, time_now, changed)
        # If the path still crosses debris, force a full D*/A* replan once.
        if path_hits_debris(active["path"], self._dstar.debris, self._dstar):
            self.get_logger().warn(
                "Path intersected rescue debris — forcing full replan"
            )
            if self._algorithm == "dstar":
                active = self._run_dstar(
                    start_pose, goal_pose, time_now, set(), force_reinit=True
                )
            else:
                active = self._run_active(start_pose, goal_pose, time_now, set())
        response.path = active["path"]
        # A failed plan is not cached: the map may have changed by the next request.
        self._plan_cache = {
            "algorithm": self._algorithm,
            "start": start_pose,
            "goal": goal_pose,
            "path": active["path"],
        } if active["ok"] else None
        self._publish_active_path(active["path"])

        self.get_logger().info(
            f"Active {self._algorithm}: exp={active['expansions']}, "
            f"{active['time_ms']:.1f} ms, len={active['path_length_m']:.2f} m, "
            f"poses={len(active['path'].poses)}, "
            f"incremental={active.get('incremental', False)}"
        )

        # Skip heavy compare on pure motion updates towards the same goal;
        # keep the last comparison on the wire for the cockpit.
        if (
            not changed
            and self._algorithm == "dstar"
            and not active.get("incremental", False)
            and cached is not None
            and pose_close(cached["goal"], goal_pose, 0.15)
            and self._last_metrics_json
        ):
            mmsg = String()
            mmsg.data = self._last_metrics_json
            self.metrics_pub.publish(mmsg)
            return response

        costmap_copy = copy.deepcopy(self._costmap)
        debris_copy = set(self._dstar.debris)
        with self._compare_lock:
            self._compare_generation += 1
            generation = self._compare_generation
        threading.Thread(
            target=self._background_compare,
            args=(
                start_pose,
                goal_pose,
                time_now,
                costmap_copy,
                debris_copy,
                active,
                generation,
                changed,
            ),
            daemon=True,
        ).start()
        return response

    def _publish_active_path(self, path: Path) -> None:
        if self._algorithm == "astar":
            self.path_astar_pub.publish(path)
        elif self._algorithm == "dijkstra":
            self.path_dijkstra_pub.publish(path)
        else:
            self.path_dstar_pub.publish(path)

    def _run_active(self, start, goal, time_now, changed: Set[Cell]) -> Dict:
        if self._algorithm == "dstar":
            return self._run_dstar(start, goal, time_now, changed)
        use_heuristic = self._algorithm == "astar"
        return run_search(
            start,
            goal,
            time_now,
            self._costmap,
            use_heuristic=use_heuristic,
            debris=self._dstar.debris,
            map_meta=self._dstar,
        )

    def _run_dstar(
        self, start, goal, time_now, changed: Set[Cell], force_reinit: bool = False
    ) -> Dict:
        with self._dstar_lock:
            result = self._dstar.plan(
                (start.pose.position.x, start.pose.position.y),
                (goal.pose.position.x, goal.pose.position.y),
                changed_cells=changed or None,
                force_reinit=force_reinit,
            )
            # If incremental extract fails, fall back to a full D* reinit so
            # Nav2 still gets a path (metrics keep the incremental attempt).
            if not result.get("ok") and not force_reinit:
                retry = self._dstar.plan(
                    (start.pose.position.x, start.pose.position.y),
                    (goal.pose.position.x, goal.pose.position.y),
                    force_reinit=True,
                )
                if retry.get("ok"):
                    result = {
                        **retry,
                        "expansions": result.get("expansions", 0)
                        + retry.get("expansions", 0),
                        "time_ms": result.get("time_ms", 0.0)
                        + retry.get("time_ms", 0.0),
                        "incremental": bool(changed),
                    }
            path = cells_to_path(
                result.get("cells", []), start, goal, time_now, self._dstar
            )
        return {
            "ok": result["ok"],
            "path": path,
            "expansions": result["expansions"],
            "time_ms": result["time_ms"],
            "path_length_m": path_length_m(path),
            "incremental": result.get("incremental", False),
        }

    def _background_compare(
        self,
        start,
        goal,
        time_now,
        costmap,
        debris,
        active_result,
        generation,
        changed_cells,
    ):
        try:
            # Never run full Dijkstra in the background: it explores most of the map
            # and would delay the cockpit numbers.
            # Compare story: A* (full replan) vs repair of the previous path.
            meta = SimpleMapMeta(costmap, debris)
            skipped = {
                "ok": False,
                "path": empty_path(goal.header.frame_id, time_now),
                "expansions": 0,
                "time_ms": 0.0,
                "path_length_m": 0.0,
                "skipped": True,
            }

            if self._algorithm == "astar":
                astar = active_result
            else:
                astar = run_search(
                    start, goal, time_now, costmap, True, debris, meta
                )

            if self._algorithm == "dijkstra":
                dijkstra = active_result
            else:
                dijkstra = skipped

            if self._algorithm == "dstar":
                dstar = active_result
            else:
                # Keep the repair planner's path up to date for the next change.
                with self._dstar_lock:
                    raw = self._dstar.plan(
                        (start.pose.position.x, start.pose.position.y),
                        (goal.pose.position.x, goal.pose.position.y),
                        changed_cells=changed_cells or None,
                        force_reinit=False,
                    )
                    path = cells_to_path(
                        raw.get("cells", []), start, goal, time_now, self._dstar
                    )
                dstar = {
                    "ok": raw["ok"],
                    "path": path,
                    "expansions": raw["expansions"],
                    "time_ms": raw["time_ms"],
                    "path_length_m": path_length_m(path),
                    "incremental": raw.get("incremental", False),
                }

            metrics = {
                "active": self._algorithm,
                "scenario": "rescue_exploration",
                "debris_cells": len(debris),
                "astar": summarize_result(astar),
                "dijkstra": summarize_result(dijkstra),
                "dstar": summarize_result(dstar),
            }
            # Nav2 asks for a new plan all the time. Hold the comparison from the
            # moment the path had to change, whichever planner did better, until
            # the goal or the debris changes.
            with self._compare_lock:
                held = self._held_compare
                if changed_cells or metrics["dstar"]["incremental"]:
                    self._held_compare = {
                        "goal": goal, "debris": debris, "metrics": dict(metrics)
                    }
                elif (
                    held is not None
                    and held["debris"] == debris
                    and pose_close(held["goal"], goal, 0.15)
                ):
                    metrics["astar"] = held["metrics"]["astar"]
                    metrics["dstar"] = held["metrics"]["dstar"]
                else:
                    self._held_compare = None
                if generation != self._compare_generation:
                    return

            self.path_astar_pub.publish(astar["path"])
            if not dijkstra.get("skipped"):
                self.path_dijkstra_pub.publish(dijkstra["path"])
            self.path_dstar_pub.publish(dstar["path"])

            mmsg = String()
            mmsg.data = json.dumps(metrics)
            self._last_metrics_json = mmsg.data
            self.metrics_pub.publish(mmsg)
            dij_txt = (
                "skipped"
                if dijkstra.get("skipped")
                else f"{metrics['dijkstra']['expansions']} exp"
            )
            self.get_logger().info(
                "Compare — "
                f"A*: {metrics['astar']['expansions']} exp / {metrics['astar']['time_ms']:.1f} ms | "
                f"Dijkstra: {dij_txt} | "
                f"Repair: {metrics['dstar']['expansions']} exp / {metrics['dstar']['time_ms']:.1f} ms "
                f"(incremental={dstar.get('incremental', False)})"
            )
        except Exception as exc:
            self.get_logger().error(f"Background compare failed: {exc}")


class SimpleMapMeta:
    """Adapter so run_search can use debris + costmap without the repair planner."""

    def __init__(self, costmap: OccupancyGrid, debris: Set[Cell]):
        info = costmap.info
        self.width = info.width
        self.height = info.height
        self.resolution = info.resolution
        self.origin_x = info.origin.position.x
        self.origin_y = info.origin.position.y
        self.data = costmap.data
        self.debris = debris

    def world_to_map(self, wx, wy):
        return (
            int((wx - self.origin_x) // self.resolution),
            int((wy - self.origin_y) // self.resolution),
        )

    def map_to_world(self, mx, my):
        return (
            self.origin_x + (mx + 0.5) * self.resolution,
            self.origin_y + (my + 0.5) * self.resolution,
        )


def summarize_result(result: Dict) -> Dict:
    return {
        "ok": result["ok"],
        "expansions": result["expansions"],
        "time_ms": result["time_ms"],
        "path_poses": len(result.get("path").poses) if result.get("path") is not None else 0,
        "path_length_m": result["path_length_m"],
        "incremental": bool(result.get("incremental", False)),
        "skipped": bool(result.get("skipped", False)),
    }


def pose_close(a: PoseStamped, b: PoseStamped, tol: float) -> bool:
    return math.hypot(
        a.pose.position.x - b.pose.position.x,
        a.pose.position.y - b.pose.position.y,
    ) <= tol


def path_hits_debris(path: Path, debris: Set[Cell], meta) -> bool:
    """True if any path pose falls exactly on a debris cell."""
    if not debris or path is None or not path.poses:
        return False
    for pose in path.poses:
        cell = meta.world_to_map(pose.pose.position.x, pose.pose.position.y)
        if cell in debris:
            return True
    return False


def path_is_free(path: Path, meta) -> bool:
    """True if no pose after the first (the robot itself) is blocked."""
    return all(
        not meta.blocked(
            *meta.world_to_map(pose.pose.position.x, pose.pose.position.y)
        )
        for pose in path.poses[1:]
    )


def set_goal_pose(pose: PoseStamped, goal: PoseStamped, cell: Cell, mapper) -> None:
    """
    Use the exact goal, or the centre of the last cell if the goal was blocked.

    The requested heading is kept in both cases.
    """
    gx, gy = goal.pose.position.x, goal.pose.position.y
    if mapper.world_to_map(gx, gy) != tuple(cell):
        gx, gy = mapper.map_to_world(*cell)
    pose.pose.position.x = gx
    pose.pose.position.y = gy
    pose.pose.orientation = goal.pose.orientation


def empty_path(frame_id: str, time_now) -> Path:
    path = Path()
    path.header.frame_id = frame_id
    path.header.stamp = time_now
    return path


def path_length_m(path: Path) -> float:
    if len(path.poses) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(path.poses)):
        a = path.poses[i - 1].pose.position
        b = path.poses[i].pose.position
        total += math.hypot(b.x - a.x, b.y - a.y)
    return total


def cells_to_path(cells, start, goal, time_now, mapper) -> Path:
    frame_id = goal.header.frame_id
    path = empty_path(frame_id, time_now)
    if not cells:
        return path
    for i, (mx, my) in enumerate(cells):
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = time_now
        if i == 0:
            pose.pose.position.x = start.pose.position.x
            pose.pose.position.y = start.pose.position.y
            pose.pose.orientation = start.pose.orientation
        elif i == len(cells) - 1:
            set_goal_pose(pose, goal, (mx, my), mapper)
        else:
            wx, wy = mapper.map_to_world(mx, my)
            pose.pose.position.x = wx
            pose.pose.position.y = wy
        path.poses.append(pose)
    return path


def octile(a: Cell, b: Cell) -> float:
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)


def run_search(
    start,
    goal,
    time_now,
    costmap: OccupancyGrid,
    use_heuristic: bool,
    debris: Optional[Set[Cell]] = None,
    map_meta=None,
) -> Dict:
    t0 = time.perf_counter()
    frame_id = goal.header.frame_id
    debris = debris or set()
    debris_zone = inflate_debris(debris)
    if map_meta is None:
        map_meta = SimpleMapMeta(costmap, debris)
    width = map_meta.width
    height = map_meta.height
    resolution = map_meta.resolution
    origin_x = map_meta.origin_x
    origin_y = map_meta.origin_y
    data = map_meta.data

    def world_to_map(wx, wy):
        return (
            int((wx - origin_x) // resolution),
            int((wy - origin_y) // resolution),
        )

    def map_to_world(mx, my):
        return (
            origin_x + (mx + 0.5) * resolution,
            origin_y + (my + 0.5) * resolution,
        )

    def in_bounds(mx, my):
        return 0 <= mx < width and 0 <= my < height

    def near_debris(mx, my):
        return (mx, my) in debris_zone

    def is_blocked(mx, my):
        if not in_bounds(mx, my):
            return True
        if near_debris(mx, my):
            return True
        return data[my * width + mx] >= BLOCKED_THRESHOLD

    def traversal_penalty(mx, my):
        if near_debris(mx, my):
            return OCCUPIED_COST
        v = data[my * width + mx]
        if v < 0:
            return UNKNOWN_COST
        if v >= LETHAL_THRESHOLD:
            return OCCUPIED_COST
        return float(v) / 25.0

    def nearest_free(mx, my, max_radius=20):
        if in_bounds(mx, my) and not is_blocked(mx, my):
            return mx, my
        for r in range(1, max_radius + 1):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    nx, ny = mx + dx, my + dy
                    if in_bounds(nx, ny) and not is_blocked(nx, ny):
                        return nx, ny
        return None

    start_cell = nearest_free(*world_to_map(start.pose.position.x, start.pose.position.y))
    goal_cell = nearest_free(*world_to_map(goal.pose.position.x, goal.pose.position.y))

    def fail():
        return {
            "ok": False,
            "path": empty_path(frame_id, time_now),
            "expansions": 0,
            "time_ms": (time.perf_counter() - t0) * 1000.0,
            "path_length_m": 0.0,
        }

    if start_cell is None or goal_cell is None:
        return fail()

    if start_cell == goal_cell:
        path = empty_path(frame_id, time_now)
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = time_now
        set_goal_pose(pose, goal, goal_cell, map_meta)
        path.poses.append(pose)
        return {
            "ok": True,
            "path": path,
            "expansions": 0,
            "time_ms": (time.perf_counter() - t0) * 1000.0,
            "path_length_m": 0.0,
        }

    import heapq

    def h(cell):
        return octile(cell, goal_cell) if use_heuristic else 0.0

    open_heap = []
    counter = 0
    g_score = {start_cell: 0.0}
    came_from = {}
    heapq.heappush(open_heap, (h(start_cell), counter, start_cell))
    closed = set()
    expansions = 0
    found = False

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        if current == goal_cell:
            found = True
            break
        closed.add(current)
        expansions += 1
        cx, cy = current
        for dx, dy, step in NEIGHBORS:
            nx, ny = cx + dx, cy + dy
            if not in_bounds(nx, ny) or is_blocked(nx, ny):
                continue
            if dx != 0 and dy != 0:
                if is_blocked(cx + dx, cy) or is_blocked(cx, cy + dy):
                    continue
            neighbor = (nx, ny)
            if neighbor in closed:
                continue
            tentative_g = g_score[current] + step + traversal_penalty(nx, ny)
            if tentative_g >= g_score.get(neighbor, float("inf")):
                continue
            came_from[neighbor] = current
            g_score[neighbor] = tentative_g
            counter += 1
            heapq.heappush(open_heap, (tentative_g + h(neighbor), counter, neighbor))

    if not found:
        out = fail()
        out["expansions"] = expansions
        return out

    cells = []
    node = goal_cell
    while node != start_cell:
        cells.append(node)
        node = came_from[node]
    cells.append(start_cell)
    cells.reverse()

    path = empty_path(frame_id, time_now)
    for i, (mx, my) in enumerate(cells):
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = time_now
        if i == 0:
            pose.pose.position.x = start.pose.position.x
            pose.pose.position.y = start.pose.position.y
            pose.pose.orientation = start.pose.orientation
        elif i == len(cells) - 1:
            set_goal_pose(pose, goal, (mx, my), map_meta)
        else:
            wx, wy = map_to_world(mx, my)
            pose.pose.position.x = wx
            pose.pose.position.y = wy
        path.poses.append(pose)

    return {
        "ok": True,
        "path": path,
        "expansions": expansions,
        "time_ms": (time.perf_counter() - t0) * 1000.0,
        "path_length_m": path_length_m(path),
    }


def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerExNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
