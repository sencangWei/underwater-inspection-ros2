#!/bin/bash
set -eu
cd ~/underwater-inspection-ros2
exec 9>~/.b0-rviz.lock
flock 9
if ! docker inspect b0-map-rviz >/dev/null 2>&1; then
docker run --rm -d --name b0-map-rviz --network none --shm-size=512m --user "$(id -u):$(id -g)" \
  -v "$PWD/stage3:/view:ro" -v "$PWD/evidence/local-b0:/runs:ro" -v "$HOME/b0-logs:/logs:ro" \
  -e HOME=/tmp -e DISPLAY -e QT_X11_NO_MITSHM=1 -e ROS_DOMAIN_ID=74 -e ROS_LOCALHOST_ONLY=1 -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -v "$HOME/mesa25/usr/lib/x86_64-linux-gnu:/opt/mesa25:ro" -e LD_LIBRARY_PATH=/opt/mesa25:/usr/lib/wsl/lib -e LIBGL_DRIVERS_PATH=/opt/mesa25/dri \
  -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA rov-b0:rviz-humble bash -c 'source /opt/ros/humble/setup.bash; exec python3 -B /view/rviz_live.py'
fi
docker cp -L /usr/lib/x86_64-linux-gnu/libXtst.so.6 b0-map-rviz:/tmp/libXtst.so.6
docker exec b0-map-rviz pkill -f "rviz2 -d /view" >/dev/null 2>&1 || true
sleep 1
for view in "${@:-cloud}"; do
  case "$view" in cloud|voxel) ;; *) exit 2;; esac
  docker exec -d b0-map-rviz bash -c "source /opt/ros/humble/setup.bash; exec rviz2 -d /view/$view.rviz --ros-args -r __node:=rviz_$view >/tmp/$view.log 2>&1"
done
