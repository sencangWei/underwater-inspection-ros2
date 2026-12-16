"""Opt-in local map for the sample-clock FLS bridge and calibrated pillar stereo."""
from collections import Counter, OrderedDict
from queue import SimpleQueue
import json

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2

from live_opti_acoustic_cloud import (
    ACOUSTIC_COLOR, OPTICAL_COLOR, RAW_FLS, build_cloud, decode_fls,
    DIRECTIONS, MIN_PEAK, fls_peaks, downsample_into, pose_at, pose_values, sonar_mount,
)
from fls_free import projected_free_ends
from live_pillar_cloud import PillarCloud, main
from local_mapping_odom import ODOM, convert_odom, source_ns

TOPIC = '/stage3/pillar/observed_map'


def supported_weak_mask(xyz, strength):
    """Stonefish vertical sweeps only. Require a vertical strong return and three adjacent peaks."""
    from pillar_range_track import vertical_return
    center = vertical_return(xyz[strength >= MIN_PEAK])
    mask = np.zeros(len(strength), dtype=bool)
    if center is not None:
        supported = (strength >= 5) & (np.linalg.norm(xyz[:, :2] - center, axis=1) < .045)
        mask[1:-1] = supported[:-2] & supported[1:-1] & supported[2:] & (strength[1:-1] < MIN_PEAK)
    return mask


class LocalMap:
    """Keep measured endpoints in separate grids. A shared voxel can carry both sources."""
    def __init__(self, scene, archive=None, *, enrich=False, navigation=False):
        self.enrich = enrich
        self.navigation = navigation
        self.prescan = False
        self.on_scan = None
        self.on_pose_candidate = None
        self.archive = archive
        self.offset, self.rotation = sonar_mount(scene)
        self.poses = OrderedDict()
        self.pending = OrderedDict()
        self.epoch = None
        self.last_image = 0
        self.latest = 0
        self.acoustic = {}
        self.optical = {}
        self.counts = Counter()

    def check_epoch(self, epoch):
        if not epoch or (self.epoch is not None and self.epoch != epoch):
            raise ValueError('cannot combine odometry epochs')
        self.epoch = epoch

    def pose(self, stamp, epoch, msg):
        self.check_epoch(epoch)
        if stamp != source_ns(msg.header.stamp) or stamp <= next(reversed(self.poses), 0):
            self.counts['pose_rejected'] += 1
            return
        pose = convert_odom(msg).pose.pose
        self.poses[stamp] = pose_values(pose.position, pose.orientation)
        if len(self.poses) > 64:
            self.poses.popitem(last=False)
        self.integrate()

    def image(self, msg):
        stamp = source_ns(msg.header.stamp)
        self.counts['received'] += 1
        if stamp <= self.last_image:
            self.counts['out_of_order'] += 1
            return
        if self.enrich or self.navigation:
            points, strength = fls_peaks(msg)
            empty = not np.any(strength >= MIN_PEAK)
        else:
            points = decode_fls(msg)
            empty = not len(points)
        self.last_image = stamp
        if empty:
            self.counts['empty'] += 1
            if not (self.prescan and self.navigation and not self.enrich):
                return
        body = self.offset + self.rotation.apply(points)
        if self.enrich or self.navigation:
            image = np.frombuffer(msg.data, 'u1').reshape(msg.height, msg.step)[:, :msg.width]
            self.pending[stamp] = body, strength, image.copy()
        else:
            self.pending[stamp] = body
        if len(self.pending) > 64:
            self.pending.popitem(last=False)
            self.counts['without_pose'] += 1
        self.integrate()

    def integrate(self):
        while self.pending and next(iter(self.pending)) <= next(reversed(self.poses), 0):
            stamp, points = self.pending.popitem(last=False)
            pose = pose_at(self.poses, stamp)
            if pose is None:
                self.counts['without_pose'] += 1
                continue
            p, q, bracket = pose
            if self.enrich or self.navigation:
                body, strength, image = points
                profile = p + q.apply(body)
                xyz = profile[strength >= MIN_PEAK]
                if self.enrich:
                    weak = profile[supported_weak_mask(profile, strength)]
                    self.counts['supported_weak'] += len(weak)
            else:
                xyz = p + q.apply(points)
            if len(xyz) and self.on_pose_candidate is not None:
                self.on_pose_candidate(stamp, self.epoch, p, q, xyz)
            if self.archive is not None:
                tmp = self.archive/'pending.npz'
                center = p + q.apply(self.offset)
                extra = {}
                if self.navigation:
                    extra.update(body_xyz=p,forward=q.apply([1.,0.,0.]))
                if self.enrich or self.navigation:
                    extra['free_ends'] = projected_free_ends(image, center, q, self.rotation, DIRECTIONS)
                np.savez(tmp, xyz=xyz.astype('f4'), center=center,
                         bracket=bracket, epoch=self.epoch, **extra)
                tmp.replace(self.archive/f'{stamp}.npz')
                if self.enrich and len(weak):
                    # Same odometry frame as stereo, before any shadow translation.
                    np.save(self.archive/'weak.tmp.npy', weak.astype('f4'))
                    (self.archive/'weak.tmp.npy').replace(self.archive/f'weak-{stamp}.npy')
            downsample_into(self.acoustic, xyz, .025)
            if self.on_scan is not None:
                if self.enrich:
                    self.on_scan(stamp, p, xyz, weak)
                else:
                    self.on_scan(stamp, p, xyz)
            self.counts['integrated' if len(xyz) else 'pose_only'] += 1
            self.latest = max(stamp, self.latest)

    def stereo(self, stamp, epoch, xyz):
        self.check_epoch(epoch)
        if len(xyz):
            downsample_into(self.optical, xyz, .025)
            self.latest = max(stamp, self.latest)
            self.counts['stereo'] += 1

    def cloud(self):
        if not self.acoustic:
            return None
        sizes = len(self.optical), len(self.acoustic)
        xyz = np.asarray(list(self.optical.values()) + list(self.acoustic.values()))
        return build_cloud(ODOM, self.latest, xyz,
                           np.repeat([OPTICAL_COLOR, ACOUSTIC_COLOR], sizes),
                           np.repeat([1, 2], sizes))


class PillarFusion(PillarCloud):
    def __init__(self, run):
        self.archive = run/'fls_cloud'
        self.archive.mkdir()
        quick = (run/'config_snapshot/quick-sweep').exists()
        area = (run/'config_snapshot/area-sweep').exists()
        no_orbits = any((run/'config_snapshot'/marker).exists()
                        for marker in ('crate-sweep', 'pipe-return-sweep'))
        perimeter = (run/'config_snapshot/perimeter-sweep').exists()
        profile_path=run/'config_snapshot/sensor-profile.json'
        profile=json.loads(profile_path.read_text()) if profile_path.is_file() else {}
        self.local = LocalMap(run/'config_snapshot/robot.scn', self.archive,
                              enrich=quick or area or no_orbits or perimeter,
                              navigation=profile.get('native_sonar_factors',False))
        self.local.prescan = (run/'config_snapshot/detour-prescan').is_file()
        self.pairs = {}
        self.completed = SimpleQueue()
        super().__init__(run)
        if (run/'config_snapshot/fls-normal-candidate').is_file():
            from fls_normal_track import NormalTrack
            from geometry_msgs.msg import PoseStamped
            self.normal_track = NormalTrack()
            self.candidate_output = self.create_publisher(PoseStamped, '/stage3/pillar/fls_candidate_pose', 4)
            self.local.on_pose_candidate = self.publish_candidate
        self.create_subscription(Image, RAW_FLS, self.local.image, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(PointCloud2, TOPIC, qos)
        if (run/'config_snapshot/pillar_range_track.py').is_file():
            from pillar_range_track import SweepClock, SweepObserver
            self.sweep_clock = SweepClock(run/'pilot.jsonl')
            wall = None
            if (run/'config_snapshot/sweep_wall.py').is_file():
                from sweep_wall import WallTrack, TOPIC as WALL_TOPIC
                from geometry_msgs.msg import Vector3Stamped
                wall = WallTrack()
                self.wall_output = self.create_publisher(Vector3Stamped, WALL_TOPIC, 8)
            windows = None
            if self.local.enrich:
                self.enriched = self.create_publisher(PointCloud2, '/stage3/pillar/sweep_enriched_scan', 4)
            if quick:
                from sonar_sweep_reference import QUICK_LAPS, QUICK_PERIOD
                windows = [(min(laps.values()),max(laps.values())+QUICK_PERIOD,name)
                           for name,laps in QUICK_LAPS.items()]
            if area:
                from sonar_sweep_reference import AREA_WINDOWS
                windows = AREA_WINDOWS
            if perimeter:
                from sonar_sweep_reference import PERIMETER_WINDOWS
                windows = PERIMETER_WINDOWS
            if no_orbits:
                windows = []  # no observed circular landmark on these short routes
            self.observer = SweepObserver(wall,windows)
            self.shadow = self.create_publisher(PointCloud2, '/stage3/pillar/sweep_shadow_scan', 4)
            self.local.on_scan = self.shadow_scan
        self.last_publish = None
        self.create_timer(1., self.publish_cloud)

    def publish_candidate(self, stamp, epoch, position, rotation, xyz):
        from geometry_msgs.msg import PoseStamped
        track = self.normal_track
        status = track.observe(stamp, epoch, xyz)
        msg = PoseStamped()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.header.frame_id = ODOM
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = map(float, position + np.r_[track.shift, 0.])
        q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
        self.candidate_output.publish(msg)
        with (self.archive/'normal_candidate.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(stamp=stamp, epoch=epoch, status=status,
                                         raw=position.tolist(), shift=track.shift.tolist()))+'\n')

    def shadow_scan(self, stamp, position, xyz, weak=None):
        elapsed = self.sweep_clock.elapsed(stamp)
        if not len(xyz):
            # Commit the pose to the native stream without synthesizing echoes
            # or updating the shadow tracker on a blank frame.
            self.record_scan(stamp, elapsed, position, self.observer.shift)
            return
        offset = self.observer.predict(elapsed, stamp, xyz)
        delta = np.r_[offset, 0.]
        # Experimental map frame only. Keep odometry, control and raw archives intact.
        self.shadow.publish(build_cloud('sweep_shadow', stamp, xyz + delta, ACOUSTIC_COLOR, 2))
        if weak is not None:
            sizes = len(xyz), len(weak)
            self.enriched.publish(build_cloud(
                'sweep_shadow', stamp, np.vstack((xyz, weak)) + delta,
                np.repeat([ACOUSTIC_COLOR, 0x31dbe2], sizes), np.repeat([2, 3], sizes)))
        wall = self.observer.wall
        if wall is not None and wall.updates and 46 <= elapsed < 79:
            from geometry_msgs.msg import Vector3Stamped
            msg = Vector3Stamped()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp,10**9)
            msg.header.frame_id = self.local.epoch
            msg.vector.x, msg.vector.y = map(float,wall.shift)
            self.wall_output.publish(msg)
        self.record_scan(stamp, elapsed, position, offset)

    def record_scan(self, stamp, elapsed, position, offset):
        delta = np.r_[offset, 0.]
        with (self.archive/'sweep_shadow.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(stamp=stamp, elapsed=elapsed, shift=offset.tolist(),
                                         position=(position+delta).tolist()))+'\n')

    def receive(self, name, value, stamp=None):
        # The parent throttles stereo independently. Keep every admitted pose for FLS.
        if name in ('pose', 'epoch'):
            if stamp is None:
                stamp = source_ns(value.header.stamp)
            pair = self.pairs.setdefault(stamp, {})
            pair[name] = value
            if len(pair) == 2:
                self.local.pose(stamp, pair['epoch'], pair['pose'])
                del self.pairs[stamp]
            while len(self.pairs) > 64:
                del self.pairs[min(self.pairs)]
        super().receive(name, value, stamp)

    def write(self, stamp, packet):
        xyz = super().write(stamp, packet)
        self.completed.put((stamp, packet['epoch'], xyz))

    def publish_cloud(self):
        while not self.completed.empty():
            self.local.stereo(*self.completed.get())
        key = len(self.local.optical), len(self.local.acoustic)
        status = dict(stereo=key[0],fls=key[1],counts=dict(self.local.counts),
                      pending=len(self.local.pending),epoch=self.local.epoch,
                      latest=self.local.latest)
        tmp = self.archive/'status.tmp'
        tmp.write_text(json.dumps(status)+'\n')
        tmp.replace(self.archive/'status.json')
        if key == self.last_publish:
            return
        cloud = self.local.cloud()
        if cloud is not None:
            self.output.publish(cloud)
            self.last_publish = key
            tmp = self.archive/'points.tmp'
            tmp.write_bytes(bytes(cloud.data))
            tmp.replace(self.archive/'points.bin')


if __name__ == '__main__':
    main(PillarFusion)
