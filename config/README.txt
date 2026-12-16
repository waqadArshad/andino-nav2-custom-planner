nav2_params_custom_planner.yaml
================================
Verified Andino GZ Nav2 params for this project.

Install:
  sudo cp nav2_params_custom_planner.yaml \
    /opt/ros/humble/share/andino_gz/config/nav2_params.yaml

Must use custom_nav2_planner/CustomPlanner (not NavfnPlanner).

Clearance tuning (depot shelves / under-pallet false free space):
  - inflation_radius 0.45 (was 0.2)
  - obstacle_max_range 5.0 (was 2.5)
  - larger robot_radius on local/global costmaps

2D lidar sits low on Andino and can see between pallet legs while the
robot body cannot fit under the wood. Larger inflation + planner blocking
mid/high cost cells is how we make Nav2 refuse those gaps and replan.

See the repo root README.md for build/run steps.
