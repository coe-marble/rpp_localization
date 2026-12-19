#!/usr/bin/env bash
# Run from the GitHub Actions workspace; dependencies are checked out by ci.yml.
set -eo pipefail
source /opt/ros/lyrical/setup.bash

# Resolve ROS dependencies from the checked-out revisions. Let --ignore-src
# find local RPP packages without pulling in dependencies of unrelated demos.
apt-get update
rosdep update --rosdistro "$ROS_DISTRO"
ROS_PACKAGE_PATH="$PWD/rpp_dev/src${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}" \
  rosdep install --from-paths rpp_dev/src/rpp_interfaces rpp_dev/src/rpp_ros2 \
    libraries/rpp_ros_interfaces libraries/rpp_localization \
    --ignore-src --rosdistro "$ROS_DISTRO" -y

# Use the Python tooling pinned by rpp_dev.
for package in rpp_common rpp_plugin_registrator rpp_orchestrator rpp_py rpp_cli; do
  python -m pip install --no-deps -e "rpp_dev/src/$package"
done

colcon build --base-paths rpp_dev/src/rpp_cpp libraries/rpp_ros_interfaces \
  --symlink-install --cmake-args -DBUILD_TESTING=OFF \
  -DPython3_EXECUTABLE=/opt/rpp-test-venv/bin/python
source install/setup.bash
rpp init-home

rpp library register "$PWD/rpp_dev/src/rpp_interfaces" --link
colcon build --base-paths rpp_dev/src/rpp_interfaces --symlink-install --cmake-args \
  -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/opt/rpp-test-venv/bin/python
source install/setup.bash

colcon build --base-paths rpp_dev/src/rpp_ros2 --symlink-install --cmake-args \
  -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/opt/rpp-test-venv/bin/python
source install/setup.bash
rpp library register "$PWD/rpp_dev/src/rpp_ros2" --link

rpp library register "$PWD/libraries/rpp_localization" --link

colcon build --base-paths libraries/rpp_localization --symlink-install --cmake-args \
  -DBUILD_TESTING=ON -DPython3_EXECUTABLE=/opt/rpp-test-venv/bin/python \
  -DRPP_LOCALIZATION_ENABLE_PLUGIN_TESTS=ON \
  -DRPP_LOCALIZATION_ENABLE_BENCHMARK_METRICS=ON \
  -DRPP_LOCALIZATION_ENABLE_ROSBAG_INTEGRATION_TESTS=ON
source install/setup.bash

colcon test --packages-select rpp_localization --event-handlers console_direct+ \
  --return-code-on-test-failure
colcon test-result --verbose
