nav2_params_custom_planner.yaml
================================
Verified backup of Andino GZ Nav2 params used with this project.

Use it from the repo root (also works in the course Docker container):

  ros2 launch andino_gz andino_gz.launch.py nav2:=True \
    params_file:=$PWD/config/nav2_params_custom_planner.yaml

Optional, only if andino_gz is installed with apt (ros-humble-andino-gz):

  sudo cp config/nav2_params_custom_planner.yaml \
    /opt/ros/humble/share/andino_gz/config/nav2_params.yaml

Must use custom_nav2_planner/CustomPlanner (not NavfnPlanner).
See the repo root README.md for full build/run steps.
