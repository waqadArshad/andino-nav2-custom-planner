# Obstacle-Avoiding Path Planner for the Andino Robot

Course project, continuing from [Exercise 5 – Path Planning](https://github.com/henki-robotics/robotics_essentials_ros2/tree/main/5-path_planning).

**Team:** Waqad, Ekansh Abrol, Syed Abrar Zihan

The straight line planner from the exercise is replaced with **A\*** and **Dijkstra**, which plan around obstacles on Nav2's global costmap. As an extra, the **Rescue Cockpit** web page shows the planner at work, and a **Repair** mode plans around new debris.

Made for ROS 2 Humble with `andino_gz` and Nav2, as in the course Docker container.

## 1. Open the folder

Unzip the project anywhere and open a terminal in the `course_project_code` folder.

**Only if you use the course Docker container:** unzip it into `~/exercises_ws/src` on your computer, because that is the folder the container can see. Then open each terminal like this:

```bash
docker exec -it -w /home/user/exercises_ws/src/course_project_code robotics_essentials_ros2 bash
```

## 2. Build (only once)

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

A warning about overriding `custom_nav2_planner` and `create_plan_msgs` is normal in the course container.

## 3. Run

Open three terminals in the `course_project_code` folder and paste one block into each.

**Terminal 1: simulation, Nav2 and RViz**

```bash
source install/setup.bash
ros2 launch andino_gz andino_gz.launch.py nav2:=True params_file:=$PWD/config/nav2_params_custom_planner.yaml
```

**Terminal 2: our planner**

```bash
source install/setup.bash
ros2 run path_planner_ex path_planner_ex_node --ros-args -p use_sim_time:=True
```

**Terminal 3: Rescue Cockpit**

```bash
source install/setup.bash
ros2 run andino_cockpit cockpit_node --ros-args -p use_sim_time:=True
```

## 4. Try it

1. Press play in Gazebo if the simulation is paused.
2. In RViz, set the robot's position with **2D Pose Estimate**.
3. Open <a href="http://127.0.0.1:8080" target="_blank" rel="noopener">http://127.0.0.1:8080</a> in a new browser tab (Ctrl+click the link, or copy it). The page needs an internet connection.
4. Double-click the floor to set a goal. The robot plans a path and drives there.
5. Switch between **A\***, **Dijkstra** and **Repair** with the buttons.
6. Set a goal far away and press **Spawn debris on path**. The robot plans a way around it.

Good to know:

- **Spawn debris** also switches the planner to Repair. Choose A\* or Dijkstra again afterwards if you need them.
- The debris is virtual. Our planner avoids it, but it does not exist in Gazebo.
- The cockpit shows numbers for Dijkstra only while Dijkstra is selected.
- The cockpit is optional. Goals can also be set in RViz with **Nav2 Goal**.

## If something does not work

**The robot drives, but the cockpit shows "waiting…"**
Nav2 is using its own planner. Check that Terminal 1 was started with the full command above, including `params_file`.

**`andino_gz` is not found**
Run this in the same terminal, then repeat the step that failed:

```bash
source ~/ros2_ws/install/setup.bash
```

**Dijkstra stops with a timeout**
Nav2 may be using the original course plugin, which waits 1 second instead of 5. In a terminal where you have sourced `install/setup.bash`, run:

```bash
ros2 pkg prefix custom_nav2_planner
```

The result should contain `course_project_code`. If not, open a new terminal and paste the Terminal 1 block again.

## What is in the folder

| Folder | What it does |
| --- | --- |
| `src/path_planner_ex` | Our planner node, with A\*, Dijkstra and Repair |
| `src/andino_cockpit` | The Rescue Cockpit web page |
| `src/custom_nav2_planner` | The Nav2 plugin from the course. Only change: it waits 5 s for a path instead of 1 s |
| `src/create_plan_msgs` | The `create_plan` service from the course, not changed |
| `config` | The Nav2 settings that make Nav2 use our planner |

Repair is our own simple method, inspired by D\*. It is not D\* Lite, although the code calls it `dstar`.
