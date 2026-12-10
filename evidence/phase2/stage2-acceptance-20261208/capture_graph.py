"""Read-only DDS endpoint snapshot from the isolated comparison domain."""
import argparse
import json
from pathlib import Path
import time

import rclpy


TOPICS=('/bluerov2/odometry','/stage2_vio/okvis_odometry','/stage2/feedback/odometry',
        '/stage2/feedback/status','/stage2/feedback/depth','/stage2/feedback/svin2_pressure',
        '/bluerov2/pressure','/bluerov2/thruster_manager/input_stamped','/clock','/tf','/tf_static',
        '/stage3/b1_fiducial/odometry','/stage3/b1_fiducial/quality')


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out',type=Path)
    a=cli.parse_args()
    rclpy.init(args=[])
    n=rclpy.create_node('stage2_graph_snapshot')
    try:
        until=time.monotonic()+8
        while rclpy.ok() and time.monotonic()<until:
            rclpy.spin_once(n,timeout_sec=.1)
        def identities(endpoints):
            return sorted([dict(node=x.node_name,namespace=x.node_namespace,type=x.topic_type,
                                gid=bytes(x.endpoint_gid).hex()) for x in endpoints],key=lambda x:(x['namespace'],x['node'],x['gid']))
        topics={topic:dict(publishers=identities(n.get_publishers_info_by_topic(topic)),
                           subscribers=identities(n.get_subscriptions_info_by_topic(topic))) for topic in TOPICS}
        with a.out.open('x') as f:
            json.dump(topics,f,indent=2)
            f.write('\n')
    finally:
        n.destroy_node(); rclpy.try_shutdown()


if __name__=='__main__':
    main()
