nav2_params_custom_planner.yaml
================================
Backup of Andino GZ Nav2 params from the lab machine where this project was developed.

On a new machine, after installing ros-humble-andino-gz, install it with:

  sudo cp nav2_params_custom_planner.yaml \
    /opt/ros/humble/share/andino_gz/config/nav2_params.yaml

Critical difference vs stock Andino: planner_server uses
  custom_nav2_planner/CustomPlanner
instead of
  nav2_navfn_planner/NavfnPlanner

Without that, Nav2 will not call path_planner_ex via the create_plan service.
