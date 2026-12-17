# Andino Nav2 custom planner + Rescue Cockpit

IMLEX / Robotics & XR course final project (continues [Exercise 5 — Path Planning](https://github.com/henki-robotics/robotics_essentials_ros2/tree/main/5-path_planning)).

**Team:** Waqad · Ekansh Abrol · Syed Abrar Zihan

Obstacle-aware global planning for Andino in Gazebo (ROS 2 Humble): **A\*** and **Dijkstra** on Nav2’s costmap, plus an incremental **path repair** mode for a rescue-style demo. A browser **Rescue Cockpit** shows the map, paths, metrics, goals, and virtual debris.

## Packages (`src/`)

| Package | Role |
| --- | --- |
| `path_planner_ex` | Planner service (`create_plan`): A\*, Dijkstra, incremental repair |
| `andino_cockpit` | Local web UI at http://127.0.0.1:8080/ |
| `custom_nav2_planner` | Course Nav2 plugin that calls `create_plan` (service wait/result timeout **5 s**, vs 1 s in the Exercise 5 starter) |
| `create_plan_msgs` | `CreatePlan` service definition (unchanged from the course) |

## Nav2 config (`config/`)

Stock Andino uses `NavfnPlanner`. This project needs `custom_nav2_planner/CustomPlanner`.

Pass the settings file from this folder when you launch (see **Run** below):

```bash
ros2 launch andino_gz andino_gz.launch.py nav2:=True \
  params_file:=$PWD/config/nav2_params_custom_planner.yaml
```

This works in the course Docker container and on a normal ROS 2 install, and no
system files are changed.

Active planner block in that file:

```yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 10.0
    use_sim_time: True
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "custom_nav2_planner/CustomPlanner"
```

Without this, Gazebo/RViz/cockpit can still look fine (Navfn still drives), but
`create_plan` is never called — cockpit paths stay empty and metrics stay on
**waiting…**.

Optional, only if `andino_gz` is installed with apt: make these settings the default,
so that `params_file` is not needed. Repeat this after any `andino_gz` reinstall.

```bash
sudo cp config/nav2_params_custom_planner.yaml \
  /opt/ros/humble/share/andino_gz/config/nav2_params.yaml
```

## Build

```bash
source /opt/ros/humble/setup.bash
cd /path/to/this/repo
colcon build --packages-select create_plan_msgs custom_nav2_planner \
  path_planner_ex andino_cockpit --symlink-install
source install/setup.bash
```

**In the course Docker container:** `andino_gz` is in `~/ros2_ws`, so source that
workspace before building:

```bash
source ~/ros2_ws/install/setup.bash
```

That workspace also has the original `custom_nav2_planner`, which waits only 1 s for a
path. Always source this repo's `install/setup.bash` **last**, so that our version
(5 s) is used. A colcon warning about overriding `custom_nav2_planner` and
`create_plan_msgs` is expected.

## Run

In **each** terminal, go to this folder and source `/opt/ros/humble/setup.bash`, then
`install/setup.bash` (last).

```bash
# Terminal 1 — Gazebo + Andino + Nav2 + RViz
# params_file makes Nav2 use our planner instead of its own (Navfn):
ros2 launch andino_gz andino_gz.launch.py nav2:=True \
  params_file:=$PWD/config/nav2_params_custom_planner.yaml

# Terminal 2 — planner
ros2 run path_planner_ex path_planner_ex_node --ros-args -p use_sim_time:=True

# Terminal 3 — cockpit
ros2 run andino_cockpit cockpit_node --ros-args -p use_sim_time:=True
```

In RViz, set a **2D Pose Estimate** if needed, then open http://127.0.0.1:8080/  
(The page loads Three.js from the network.)

Optional:

- Other default algorithm: `-p algorithm:=dijkstra` or `-p algorithm:=dstar` on the planner node (cockpit buttons do the same).
- Cockpit reachable from another host/container: `-p http_host:=0.0.0.0` on `cockpit_node`.

## Demo notes

- **Repair** in the UI is incremental path repair (lecture idea from D\*), **not** textbook D\* Lite. Topic/algorithm id remains `dstar`.
- **Red debris** is virtual (planner overlay only). The Gazebo robot can drive through it. A real Gazebo box is physics + costmap and can jam Nav2 — don’t mix that into the virtual-debris demo.
- Cockpit: **double-click** or **Shift+click** sets a goal; left-drag orbits the camera. Use a **far** goal before **Spawn debris**.
- **Spawn debris** also switches the active planner to **Repair**. Select A\* or Dijkstra again afterwards if needed.
