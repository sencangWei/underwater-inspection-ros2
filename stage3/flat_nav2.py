"""Plan-only Humble Nav2 adapter for a depth slab of a native estimated map."""

from array import array
import math
import time

import numpy as np

from run_b0_costmap_replay import COSTMAP, FRAME, planner_config as base_planner_config


GRID_TOPIC = '/stage3/map/flat_nav2_grid'
KNOWN_GRID_TOPIC = '/stage3/demo_known/map'
PLAN_TOPIC = '/stage3/flat_nav2/path'
FLAT_PLAN_TIMEOUT_S = .40


def planner_config(*, known_fixture=False):
    config = base_planner_config('smac2d')
    costmap = config['global_costmap']['global_costmap']['ros__parameters']
    costmap['octomap_projection']['map_topic'] = KNOWN_GRID_TOPIC if known_fixture else GRID_TOPIC
    if known_fixture:
        from swept_clearance import B0_HALF_AXES_M

        # Smac2D is only a route proposer here. Base the hard radius on the
        # widest body half-axis and let the exact oriented braking sweep make
        # the final decision. Shorter-range soft costs keep the route away
        # from both the post and the edge of this narrow known basin.
        costmap['robot_radius'] = max(B0_HALF_AXES_M)
        costmap['inflation'].update(inflation_radius=.85,cost_scaling_factor=8.)
    config['planner_server']['ros__parameters']['GridBased']['max_planning_time'] = .20
    return config


def planner_jobs(config_path):
    return {
        'flat_nav2_planner': ['ros2','run','nav2_planner','planner_server','--ros-args',
                              '--params-file',str(config_path),'-r','/tf:=/stage3/live_tf',
                              '-r','/tf_static:=/stage3/live_tf_static'],
        'flat_nav2_lifecycle': ['ros2','run','nav2_lifecycle_manager','lifecycle_manager','--ros-args',
                                '-r','__node:=stage3_flat_nav2_lifecycle','-p','autostart:=true',
                                '-p','node_names:=[planner_server]'],
    }


def slab_cells(volume, depth_m, half_height_m):
    """Project intersecting half-open depth intervals into [north,east] cells."""
    from volume_planner import FREE, OCCUPIED, UNKNOWN

    if not math.isfinite(depth_m) or not math.isfinite(half_height_m) or half_height_m<=0.:
        raise ValueError('expected finite fixed depth and positive half-height')
    indices = [(d-volume.origin[2])/volume.step for d in (depth_m-half_height_m,depth_m+half_height_m)]
    indices = [round(x) if abs(x-round(x))<1e-9 else x for x in indices]
    lo,hi = math.floor(indices[0]),math.ceil(indices[1])
    if lo>=hi:
        raise ValueError('empty fixed depth slab')
    cells = volume.voxels
    projected = np.full(cells.shape[:2],UNKNOWN,dtype=np.int8)
    depth = cells[:,:,max(lo,0):max(0,min(hi,cells.shape[2]))]
    if lo>=0 and hi<=cells.shape[2]:
        projected[np.all(depth==FREE,axis=2)] = FREE
    projected[np.any(depth==OCCUPIED,axis=2)] = OCCUPIED
    return projected


def grid_message(volume, source_ns, depth_m, half_height_m):
    from nav_msgs.msg import OccupancyGrid
    from volume_planner import FREE, OCCUPIED

    if not 0<source_ns<(1<<31)*1_000_000_000:
        raise ValueError('source time outside positive ROS stamp range')
    projected = slab_cells(volume,depth_m,half_height_m)
    # The native importer converts map XYZ to [north, east, depth]
    # with diag(1,-1,-1). Undo east reflection and transpose for ROS rows.
    rows = projected[:,::-1].T
    values = np.where(rows==FREE,0,np.where(rows==OCCUPIED,100,-1)).astype(np.int8)
    msg = OccupancyGrid()
    msg.header.frame_id = FRAME
    msg.header.stamp.sec,msg.header.stamp.nanosec = divmod(source_ns,1_000_000_000)
    msg.info.map_load_time = msg.header.stamp
    msg.info.resolution = volume.step
    msg.info.height,msg.info.width = values.shape
    msg.info.origin.position.x = float(volume.origin[0])
    msg.info.origin.position.y = float(-volume.origin[1]-projected.shape[1]*volume.step)
    msg.info.origin.orientation.w = 1.
    msg.data = array('b',values.tobytes())
    return msg


def matching_costmap(costmap, grid):
    """Check the observable StaticLayer/inflation contract, not source identity."""
    if costmap is None or costmap.header.frame_id!=FRAME:
        return False
    a,b = costmap.metadata,grid.info
    if ((a.size_x,a.size_y)!=(b.width,b.height) or len(costmap.data)!=len(grid.data)
            or not all(math.isclose(x,y,abs_tol=1e-6) for x,y in (
                (a.origin.position.x,b.origin.position.x),(a.origin.position.y,b.origin.position.y),
                (a.resolution,b.resolution)))
            or (costmap.header.stamp.sec,costmap.header.stamp.nanosec)<
            (grid.header.stamp.sec,grid.header.stamp.nanosec)):
        return False
    projected = np.asarray(grid.data)
    costs = np.asarray(costmap.data)
    return (np.array_equal(costs==254,projected==100)
            and not np.any((projected==0) & (costs==255))
            and not np.any((projected==-1) & (costs<253)))


def route_ned(path, start, goal, resolution):
    if path.header.frame_id!=FRAME or not path.poses:
        return ()
    points = []
    for pose in path.poses:
        p = pose.pose.position
        if pose.header.frame_id!=FRAME or not all(math.isfinite(x) for x in (p.x,p.y,p.z)):
            return ()
        points.append((p.x,-p.y,start[2]))
    # Smac2D returns cell centers. Reattach the caller's exact endpoints.
    if (math.dist(points[0],start)>resolution or math.dist(points[-1],goal)>resolution):
        return ()
    output = [start]
    for point in (*points,goal):
        if math.dist(point,output[-1])>1e-9:
            output.append(point)
    return tuple(output) if len(output)>1 else ()


class FlatNav2:
    """Use one private ROS executor in the observer's serial planning worker."""

    def __init__(self, *, known_fixture=False):
        import rclpy
        from nav2_msgs.action import ComputePathToPose
        from nav2_msgs.msg import Costmap
        from nav_msgs.msg import OccupancyGrid, Path
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile

        self.node = rclpy.create_node('stage3_flat_nav2_request',use_global_arguments=False)
        self.executor = SingleThreadedExecutor(context=self.node.context)
        self.executor.add_node(self.node)
        durable = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grids = self.node.create_publisher(OccupancyGrid,
            KNOWN_GRID_TOPIC if known_fixture else GRID_TOPIC,durable)
        self.routes = self.node.create_publisher(Path,PLAN_TOPIC,durable)
        self.client = ActionClient(self.node,ComputePathToPose,'/compute_path_to_pose')
        self.costmap = None
        self.node.create_subscription(Costmap,COSTMAP,self._receive_costmap,durable)
        self.pending_goal = self.pending_result = None
        self.last_status = 'no_request'

    def _receive_costmap(self,msg):
        self.costmap = msg

    def _wait(self,condition,deadline):
        while not condition():
            if (left := deadline-time.monotonic())<=0.:
                return False
            self.executor.spin_once(timeout_sec=left)
        return True

    def _stop(self,reason):
        self.last_status = reason
        return ()

    def publish_grid(self, volume, source_ns, depth_m, half_height_m):
        grid = grid_message(volume,source_ns,depth_m,half_height_m)
        self.costmap = None
        self.grids.publish(grid)
        return grid

    def plan(self, volume, map_source_ns, start_map_ned_m, goal_map_ned_m, *, half_height_m):
        from action_msgs.msg import GoalStatus
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import ComputePathToPose
        from nav_msgs.msg import Path

        start,goal = tuple(start_map_ned_m),tuple(goal_map_ned_m)
        if (len(start)!=3 or len(goal)!=3 or not all(map(math.isfinite,(*start,*goal)))
                or abs(start[2]-goal[2])>1e-9):
            return self._stop('invalid_fixed_depth_endpoints')
        deadline = time.monotonic()+FLAT_PLAN_TIMEOUT_S
        grid = self.publish_grid(volume,map_source_ns,start[2],half_height_m)
        if self.pending_goal is not None:
            if not self._wait(self.pending_goal.done,deadline):
                return self._stop('previous_goal_response_pending')
            old = self.pending_goal.result()
            if old is not None and old.accepted:
                self.pending_result = old.get_result_async()
                old.cancel_goal_async()
            self.pending_goal = None
        if self.pending_result is not None:
            if not self._wait(self.pending_result.done,deadline):
                return self._stop('previous_plan_cancelling')
            self.pending_result = None
        if not self._wait(lambda: matching_costmap(self.costmap,grid),deadline):
            return self._stop('no_matching_costmap')
        if not self.client.server_is_ready():
            return self._stop('nav2_action_unavailable')

        def pose_at(point, *, show_depth=False):
            pose = PoseStamped()
            pose.header = grid.header
            pose.pose.position.x,pose.pose.position.y = point[0],-point[1]
            if show_depth:
                pose.pose.position.z = -point[2]
            pose.pose.orientation.w = 1.
            return pose

        cmd = ComputePathToPose.Goal()
        cmd.start,cmd.goal = pose_at(start),pose_at(goal)
        cmd.use_start,cmd.planner_id = True,'GridBased'
        self.pending_goal = self.client.send_goal_async(cmd)
        if not self._wait(self.pending_goal.done,deadline):
            return self._stop('nav2_goal_response_timeout')
        handle = self.pending_goal.result()
        self.pending_goal = None
        if handle is None or not handle.accepted:
            return self._stop('nav2_goal_rejected')
        self.pending_result = handle.get_result_async()
        if not self._wait(self.pending_result.done,deadline):
            handle.cancel_goal_async()
            return self._stop('nav2_result_timeout')
        result = self.pending_result.result()
        self.pending_result = None
        if not result or result.status!=GoalStatus.STATUS_SUCCEEDED:
            return self._stop('nav2_no_route')
        route = route_ned(result.result.path,start,goal,volume.step)
        if not route:
            return self._stop('nav2_bad_path')
        # This deliberately carries no motion authority. The caller must
        # recheck every edge against its exact source map/pose/TF.
        self.routes.publish(Path(header=grid.header,poses=[pose_at(p,show_depth=True) for p in route]))
        self.last_status = 'candidate'
        return route

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
