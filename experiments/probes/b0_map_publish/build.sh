#!/bin/bash
# Use a scratch build directory with the pinned inputs and Humble overlay.
set -e
source /opt/ros/humble/setup.bash
r=/ros/opt/ros/humble
export LD_LIBRARY_PATH=$r/lib:$r/lib/x86_64-linux-gnu:/ros/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH
python3 -B prepare.py
python3 -m py_compile nav_transport.py run_maps.py
g++ -std=c++17 -O2 check_schedule.cpp -o check_schedule
./check_schedule < stamps.txt
inc=()
for dir in /opt/ros/humble/include/*/ "$r"/include/*/; do inc+=("-I$dir"); done
flags=(-std=c++17 -O2 -DNDEBUG -DWITH_OCTOMAP_MSGS -DWITH_GRID_MAP_ROS -DDISABLE_PCAP -DDISABLE_PNG
       -I$r/include -I$r/include/rtabmap-0.23 -I/usr/include/eigen3 -I/usr/include/opencv4
       -I/ros/usr/include/pcl-1.12 -I/ros/usr/include/vtk-9.1 -idirafter /ros/usr/include)
libs=(-L$r/lib -L$r/lib/x86_64-linux-gnu -L/ros/usr/lib/x86_64-linux-gnu -L/opt/ros/humble/lib)
g++ -std=c++17 -O2 -idirafter /ros/usr/include binary_slab.cpp -o binary_slab "${libs[@]}" -loctomap -loctomath
g++ "${flags[@]}" "${inc[@]}" -shared -fPIC publish.cpp -o publish.so "${libs[@]}" \
    -lrtabmap_util -lrtabmap_core -lrtabmap_utilite -lrtabmap_conversions -loctomap -loctomath \
    -lopencv_core -lpcl_common -lpcl_filters -lrclcpp -lrcutils -lrmw \
    -loctomap_msgs__rosidl_typesupport_cpp -lsensor_msgs__rosidl_typesupport_cpp -lnav_msgs__rosidl_typesupport_cpp
ldd -r publish.so >publish.deps
if grep -E 'not found|undefined symbol' publish.deps; then exit 1; fi
nm -DC publish.so |grep ' T rtabmap_util::MapsManager::publishMaps'
sha256sum publish.so binary_slab nav_transport.py run_maps.py
