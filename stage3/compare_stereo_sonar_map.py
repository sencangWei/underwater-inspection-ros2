"""Same-bag B0 stereo map vs stereo plus a veto-only uncertain sonar layer."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[1]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'stage4'))
from volume_planner import CertifiedSpace, Volume
from sonar_obstacle_evidence import SonarObstacleEvidence

FLIP = np.array([1.,-1.,-1.])
CLEARANCE_M = .55


class StereoWithSonar(CertifiedSpace):
    """Existing stereo planner with an additional veto, never a clearance source."""

    def __init__(self, base, sonar):
        self.volume, self.safe = base.volume, base.safe
        self.base, self.sonar = base, sonar

    def contains(self, point):
        point_flu = np.asarray(point)*FLIP
        return self.base.contains(point) and not self.sonar.blocks_edge(point_flu,point_flu,CLEARANCE_M)

    def edge_free(self, start, end):
        return self.base.edge_free(start,end) and not self.sonar.blocks_edge(
            np.asarray(start)*FLIP,np.asarray(end)*FLIP,CLEARANCE_M)


def planner_probe(base, with_sonar):
    volume = base.volume
    # Every certified lattice start, six cardinal motions (including depth)
    # with a fixed three-voxel displacement. Independent of the pillar model.
    dirs = np.concatenate((np.eye(3),-np.eye(3)))*volume.step*3
    start_cells = np.argwhere(base.safe)
    result = dict(certified_stereo_starts=len(start_cells), stereo_allowed_starts=0, sonar_vetoed_starts=0,
                  step_m=float(3*volume.step), attempted_edges=0, stereo_allowed_edges=0, both_allowed_edges=0,
                  sonar_vetoed_stereo_allowed_edges=0, sonar_vetoed_examples_ned_m=[])
    for cell in start_cells:
        start = np.asarray(volume.center(cell))
        result['stereo_allowed_starts'] += 1
        result['sonar_vetoed_starts'] += int(not with_sonar.contains(start))
        for d in dirs:
            end = start+d
            result['attempted_edges'] += 1
            if not base.edge_free(start,end):
                continue
            result['stereo_allowed_edges'] += 1
            if with_sonar.edge_free(start,end):
                result['both_allowed_edges'] += 1
            else:
                result['sonar_vetoed_stereo_allowed_edges'] += 1
                if len(result['sonar_vetoed_examples_ned_m'])<8:
                    result['sonar_vetoed_examples_ned_m'].append([start.tolist(),end.tolist()])
    return result


def connector_fixture(layer):
    """Test the planner adapter with recorded echoes on an explicitly synthetic free grid."""
    if not len(layer.xy_m):
        return None
    x,y = layer.xy_m[0]
    middle = float(layer.possible_z_m[0].mean())
    above = float(np.max(layer.possible_z_m[:,1]))+CLEARANCE_M+.25
    crossing = np.array([[x-.8,y,middle],[x+.8,y,middle]])*FLIP
    over = np.array([[x-.8,y,above],[x+.8,y,above]])*FLIP
    both = np.vstack((crossing,over))
    origin = both.min(axis=0)-1.1
    shape = np.ceil((both.max(axis=0)+1.1-origin)/.10).astype(int)
    base = CertifiedSpace(Volume(np.zeros(shape,dtype=np.int8),origin,.10,'local_ned'),CLEARANCE_M)
    candidate = StereoWithSonar(base,layer)
    result = dict(scope='synthetic free space over real sonar positions, adapter check only')
    for name,edge in (('crossing_in_possible_return_band',crossing),('above_all_possible_return_bands',over)):
        result[name]=dict(baseline_clear=bool(base.edge_free(*edge)), with_sonar_clear=bool(candidate.edge_free(*edge)))
    if (not result['crossing_in_possible_return_band']['baseline_clear']
            or result['crossing_in_possible_return_band']['with_sonar_clear']
            or not result['above_all_possible_return_bands']['with_sonar_clear']):
        raise AssertionError('the connector fixture did not separate band crossings from outside-band movement')
    return result


def world_xy(scoring_run, anchor, stereo, acoustic):
    """Only for held-out reporting; never fed back into either map arm."""
    from local_mapping_odom import FLIP as FLIP_ROTATION
    from score_surface_reconstruction import source_odometry, surface_targets, truth_at, truth_poses
    (db,) = (scoring_run/'raw').glob('*.db3')
    local_rot,local_center = source_odometry(db)[anchor]
    truth_rot,truth_center = truth_at(truth_poses(db),anchor)
    rot = (truth_rot*FLIP_ROTATION.inv()*local_rot.inv()).as_matrix()
    offset = truth_center-rot@local_center
    target = surface_targets(scoring_run/'config_snapshot/world.scn')['pillar_main']
    xy = lambda points: (points@rot.T+offset)[:,:2]-target[0][:2]
    # For sonar compute horizontal world alignment with a yaw-only transform;
    # local projected Z is the beam centerline and is not an observed height.
    angle = np.arctan2(rot[1,0],rot[0,0])
    # Local FLU left is opposite NED east at zero heading.
    flat = np.array([[np.cos(angle),np.sin(angle)],[np.sin(angle),-np.cos(angle)]])
    acoustic_xy = (acoustic-local_center[:2])@flat.T+truth_center[:2]-target[0][:2]
    return xy(stereo),acoustic_xy,target[1][0]


def bins(points,radius):
    r = np.linalg.norm(points,axis=1)
    hits = points[abs(r-radius)<=.15]
    sector = np.floor(np.rad2deg(np.arctan2(hits[:,1],hits[:,0]))%360/10).astype(int)
    return hits,set(map(int,sector))


def plot(path, stereo, acoustic, radius, sa, merged):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager
    from matplotlib.patches import Circle
    font = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),'axes.unicode_minus':False})
    fig, axes = plt.subplots(1,2,figsize=(11,5.9),layout='constrained')
    for i, ax in enumerate(axes):
        ax.scatter(stereo[:,1],stereo[:,0],s=11,c='#295b80',alpha=.48,label='双目深度样本',edgecolors='none')
        if i:
            ax.scatter(acoustic[:,1],acoustic[:,0],s=16,c='#00836f',alpha=.70,label='重复声呐回波 · 高度未分辨',edgecolors='none')
        ax.add_patch(Circle((0,0),radius,fill=False,linestyle='--',color='#a95234',label='仿真柱面 · 只用于评分'))
        span=radius+.29
        ax.set(xlim=(-span,span),ylim=(-span,span),aspect='equal',xlabel='相对柱心东向 / 米',ylabel='相对柱心北向 / 米')
        ax.grid(alpha=.20)
        ax.set_title(f'{["纯双目","同一双目 + 声呐水平证据"][i]} · {len(merged if i else sa)}/36 个方位格有支持')
        ax.legend(loc='lower left',fontsize=8)
    fig.suptitle('第 04 趟同包对照 · 柱面附近水平证据',fontsize=17)
    fig.savefig(path,dpi=150)
    plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for item in ('run','stereo_npz','volume','meta','sonar_npz','output'):
        p.add_argument(item,type=Path)
    a=p.parse_args()
    meta=json.loads(a.meta.read_text())
    anchor=int(meta['anchor_tick_ns'])
    with np.load(a.stereo_npz,allow_pickle=False) as stereo, np.load(a.sonar_npz,allow_pickle=False) as sonar:
        for data in (stereo,sonar):
            if str(data['frame'])!='stage3_odom' or int(data['anchor_tick_ns'])!=anchor:
                p.error('map inputs must use the exact same startup anchor and FLU frame')
        layer = SonarObstacleEvidence.from_outline(sonar, through_tick_ns=int(meta['last_camera_source_ns']))
        xyz=stereo['xyz']
    volume=Volume.read(a.volume)
    before=sha256(volume.voxels.tobytes()).hexdigest()
    base=CertifiedSpace(volume,CLEARANCE_M)
    probes=planner_probe(base,StereoWithSonar(base,layer))
    assert sha256(volume.voxels.tobytes()).hexdigest()==before
    stereo_xy, acoustic_xy, radius = world_xy(a.run,anchor,xyz,layer.xy_m)
    stereo_hits, sa=bins(stereo_xy,radius)
    acoustic_hits, ac=bins(acoustic_xy,radius)
    together=sa|ac
    a.output.mkdir(parents=True,exist_ok=False)
    result=dict(scope='sealed same bag; offline admission and evaluation, no command',
                paired_anchor_ns=anchor, sonar_cutoff_ns=meta['last_camera_source_ns'],
                stereo_volume_sha256=before, voxel_states_untouched=True,new_free_voxels=0,
                added_occupied_3d_voxels=0, advisory_echoes=len(layer.xy_m), clearance_m=CLEARANCE_M,
                outline=dict(tolerance_m=.15,bin_width_deg=10,stereo_only=len(sa),sonar_only=len(ac),
                             combined=len(together),new_bins=sorted(ac-sa),combined_bins=sorted(together)),
                planner_shadow=probes, planner_connector_fixture=connector_fixture(layer))
    (a.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    plot(a.output/'horizontal-stereo-sonar-ab.png',stereo_hits,acoustic_hits,radius,sa,together)
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    main()
