"""Isolated Humble publication overlay. Never edit installed sources."""
from pathlib import Path
from hashlib import sha256


def source(name, digest):
    raw = Path(name).read_bytes()
    if sha256(raw).hexdigest() != digest:
        raise ValueError(f"Unexpected input version: {name}")
    return raw.decode()


def replace(text, old, new):
    if text.count(old) != 1:
        raise ValueError(old)
    return text.replace(old, new)


# Extract publishMaps and the declaration of subtractFiltering from 0.23.13.
lines = source('MapsManager.cpp', '6322ade647e0bb94df3faa51cfa559eef507eaa7af8e36802faf9f831002620c').splitlines(True)


def part(first, last):
    return ''.join(lines[first-1:last])


body = part(755, 1458)
body = replace(body, part(760, 760), part(760, 760) + r"""
    // The single MapsManager can run on different ROS executor workers.
    static SnapshotSchedule cloudSchedule, treeSchedule;
    const bool finish = ::access("/manual/flush_maps", F_OK) == 0;
    const int64_t now = stamp.nanoseconds();
    bool sentCloud = false, sentTree = false, sentBinary = false;
""")
# Leave incremental assembly and all real-time publications on the native path.
# Only defer the two full encoders, preserving the stamp of the last change.
body = replace(body, part(1045, 1051), '        bool cloudChanged = ' + part(1045, 1051).strip()[2:] + ';\n        if(cloudChanged)\n')
cloud = part(1071, 1084).replace('if(cloudMapPub_->get_subscription_count())',
    'if(cloudMapPub_->get_subscription_count() && cloudSchedule.due(this, now, finish, cloudChanged))', 1)
cloud = replace(cloud, 'cloudMsg->header.stamp = stamp;', 'cloudMsg->header.stamp = rclcpp::Time(cloudSchedule.stamp(), stamp.get_clock_type());')
cloud = replace(cloud, 'latched_.at(&cloudMapPub_) = true;', 'latched_.at(&cloudMapPub_) = true; cloudSchedule.sent(now); sentCloud = true;')
body = replace(body, part(1071, 1085), part(1085, 1085) + cloud)
body = replace(body, part(1132, 1143), '    bool treeChanged = ' + part(1132, 1143).strip()[2:] + ';\n    if(treeChanged)\n')
body = replace(body, 'octoMapPubBin_->publish(msg);', 'octoMapPubBin_->publish(msg); sentBinary = true;')
tree = part(1155, 1163).replace('if(octoMapPubFull_->get_subscription_count())',
    'if(octoMapPubFull_->get_subscription_count() && treeSchedule.due(this, now, finish, treeChanged))')
tree = replace(tree, 'msg.header.stamp = stamp;', 'msg.header.stamp = rclcpp::Time(treeSchedule.stamp(), stamp.get_clock_type());')
tree = replace(tree, 'latched_.at(&octoMapPubFull_) = true;', 'latched_.at(&octoMapPubFull_) = true; treeSchedule.sent(now); sentTree = true;')
body = replace(body, part(1155, 1163), '')
body = replace(body, part(1295, 1296), tree + part(1295, 1296))
body = replace(body, part(1449, 1450), r"""
    std::fprintf(stderr, "B0_MAP_PUBLISH %lld %d %d %d %d\n",
                 static_cast<long long>(now), sentBinary, sentTree, sentCloud, finish);
""" + part(1449, 1450))
Path('publish.cpp').write_text('#include "schedule.h"\n#include <cstdio>\n#include <unistd.h>\n' +
                               part(1, 62) + part(728, 732) + ';\n' + body + '}\n')

# Only change the map transport. Preserve all projection and confirmation rules.
nav = source('nav2_replanner_node.py', 'cf80496dacaccbf48acc6b3be893109e427f15fce487d522e4d68cf1b418d298')
nav = replace(nav, "'/stage3/map/octomap_full'", "'/stage3/map/octomap_binary'")
nav = replace(nav, "msg.id != 'ColorOcTree' or msg.binary", "msg.id != 'ColorOcTree' or not msg.binary")
nav = replace(nav, 'self.raw_octo_wall = time.monotonic()', '''self.raw_octo_wall = time.monotonic()
        self._event('octomap_binary_received', stamp_ns=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec, size=len(msg.data))''')
Path('nav_transport.py').write_text(nav)
slab = source('project_octomap_slab.cpp', 'f51b359497209e124c1e1ed2dcb0a5c100c6e9b7710eb49811ce48039d42a290')
Path('binary_slab.cpp').write_text(replace(slab, 'tree.readData(payload);', 'tree.readBinaryData(payload);'))
runner = source('runner.py', 'd678fdcb180b6c53d6a3f938845c3ed917059d67d4b52dc66e61013a3100e962')
runner = replace(runner, 'LD_PRELOAD={lib}', 'LD_PRELOAD={lib}:/maps/publish.so')
runner = replace(runner, "('/stage3/map/octomap_full',)", "('/stage3/map/octomap_full', '/stage3/map/octomap_binary')")
Path('run_maps.py').write_text(runner)
