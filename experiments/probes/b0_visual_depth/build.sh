#!/bin/bash
# Run in an isolated build directory with the matching Humble overlay at /ros.
set -e
source /opt/ros/humble/setup.bash
r=/ros/opt/ros/humble
export LD_LIBRARY_PATH=$r/lib:$r/lib/x86_64-linux-gnu:/ros/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH
flags=(-std=c++17 -DNDEBUG -O2 -I$r/include/rtabmap-0.23 -I/usr/include/eigen3 -I/usr/include/opencv4 -I/ros/usr/include/pcl-1.12 -I/ros/usr/include/vtk-9.1 -idirafter /ros/usr/include)
libs=(-L$r/lib/x86_64-linux-gnu -L/ros/usr/lib/x86_64-linux-gnu -lrtabmap_core -lrtabmap_utilite -lopencv_core -lopencv_imgproc -lopencv_features2d -lopencv_calib3d -lpcl_common -lpcl_io -lpcl_filters -lpcl_search -lpcl_kdtree)
python3 -B prepare.py
g++ "${flags[@]}" -UNDEBUG check_depth.cpp -o check_depth "${libs[@]}"
./check_depth
g++ "${flags[@]}" -UNDEBUG check_continuity.cpp -o check_continuity "${libs[@]}"
./check_continuity
g++ "${flags[@]}" -shared -fPIC -Wl,-z,defs guarded.cpp -o guarded.so "${libs[@]}"
ldd -r guarded.so >guarded.deps
if grep -E 'not found|undefined symbol' guarded.deps; then exit 1; fi
