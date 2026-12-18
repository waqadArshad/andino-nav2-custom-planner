# Obstacle-Avoiding Path Planner for the Andino Robot

Course project, continuing from [Exercise 5 – Path Planning](https://github.com/henki-robotics/robotics_essentials_ros2/tree/main/5-path_planning).

**Team:** Waqad, Ekansh Abrol, Syed Abrar Zihan

The straight line planner from the exercise is replaced with **A\*** and **Dijkstra**, which plan around obstacles on Nav2's global costmap. As an extra, the **Rescue Cockpit** web page shows the planner at work, and a **Repair** mode plans around new debris.

## 1. What you need

| Your computer | What to do |
| --- | --- |
| Ubuntu 22.04 | Follow Option A or Option B below |
| Windows or another Linux version | Use Ubuntu 22.04 in a virtual machine, then follow Option A |
| Mac with Apple Silicon | Set up Ubuntu 22.04 with the [course guide](https://github.com/henki-robotics/robotics_essentials_ros2/blob/main/0-setup/apple_silicon_UTM_installation_steps.md), then follow Option A |

You also need an internet connection. Gazebo downloads its models the first time, and the cockpit page loads one library from the internet.

### Option A: install on Ubuntu 22.04

1. Install **ROS 2 Humble** (`ros-humble-desktop`) with the [official guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Skip this if you already have it.
2. Install the Andino simulation, Nav2 and the build tools:

   ```bash
   sudo apt update
   sudo apt install -y ros-dev-tools ros-humble-andino-gz ros-humble-navigation2 ros-humble-nav2-bringup python3-numpy unzip
   ```

3. Unzip `course_project_code.zip` anywhere. The path to the folder should not contain spaces.

### Option B: use the course Docker container

1. Set up the container with the [course guide](https://github.com/henki-robotics/robotics_essentials_ros2/blob/main/0-setup/README.md). It needs an Intel or AMD processor.
2. Unzip `course_project_code.zip` into `~/exercises_ws/src` on your computer. This is the folder that the container can see.
3. Open every terminal for the steps below like this:

   ```bash
   docker exec -it -w /home/user/exercises_ws/src/course_project_code robotics_essentials_ros2 bash
   ```

## 2. Build (only once)

Open a terminal in the `course_project_code` folder and run:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

It should end with `4 packages finished`. A warning about overriding `custom_nav2_planner` and `create_plan_msgs` is normal in the course container.

## 3. Run

Open three terminals in the `course_project_code` folder and paste one block into each.

**Terminal 1: simulation, Nav2 and RViz**

```bash
source install/setup.bash
ros2 launch andino_gz andino_gz.launch.py nav2:=True world_name:=depot.sdf map:=depot params_file:="$PWD/config/nav2_params_custom_planner.yaml"
```

The first start can take a few minutes. If Gazebo says that it is not responding, press **Wait**.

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

The cockpit uses port 8080. If another program already uses this port, choose another one at the end of the command, for example `-p http_port:=8081`, and use that number in the address in step 4. See [If something does not work](#if-something-does-not-work).

## 4. Try it

1. Press play in Gazebo if the simulation is paused.
2. In RViz, set the robot's position with **2D Pose Estimate**.
3. Open this address in a browser on the same computer: `http://127.0.0.1:8080`

   On Ubuntu, you can also paste this into a new terminal (not inside Docker):

   ```bash
   xdg-open http://127.0.0.1:8080
   ```

4. Double-click the floor to set a goal. The robot plans a path and drives there.
5. Switch between **A\***, **Dijkstra** and **Repair** with the buttons.
6. Set a goal far away and press **Spawn debris on path**. The robot plans a way around it.

Good to know:

- **Spawn debris** also switches the planner to Repair. Choose A\* or Dijkstra again afterwards if you need them.
- The debris is virtual. Our planner avoids it, but it does not exist in Gazebo.
- The cockpit is optional. Goals can also be set in RViz with **Nav2 Goal**.

## If something does not work

**The robot drives, but the cockpit shows "waiting…"**
Nav2 is using its own planner. Check that Terminal 1 was started with the full command above, including `params_file`.

**`andino_gz` is not found**
With Option A, repeat the `sudo apt install` step. If you built `andino_gz` yourself, or use the course container, run this in the same terminal and repeat the step that failed:

```bash
source ~/ros2_ws/install/setup.bash
```

**The build fails**
If the error mentions a missing Python module such as `em` or `catkin_pkg`, Anaconda is probably active. Turn it off with `conda deactivate`. Then, or if you moved the folder or copied it from another computer after building, delete the old build and repeat step 2:

```bash
rm -rf build install log
```

**The cockpit does not start because the address is already in use**
Another program uses port 8080. Start the cockpit on another port, for example 8081, and open `http://127.0.0.1:8081` instead. Any free port works.

```bash
ros2 run andino_cockpit cockpit_node --ros-args -p use_sim_time:=True -p http_port:=8081
```

**Gazebo or RViz stays black or closes (often in a virtual machine)**
Run this in Terminal 1 before the launch command. It is slower, but it does not need a graphics card:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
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
