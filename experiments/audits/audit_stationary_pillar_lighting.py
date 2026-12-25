"""Compare actual 720p pixel measurements under two matched lamp positions."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo, Image
from rclpy.serialization import deserialize_message

from audit_pillar_optical_depth import audit_regions
from audit_rear_pillar_coverage import image_ticks
from local_mapping_odom import source_ns
from reconstruct_stereo_surface import rgb_decode, stereo_depth, stereo_matcher, x_texture
from score_b0_clouds import bag_messages, truth_poses
from score_surface_reconstruction import surface_targets, truth_at
from stereo_rig import read_stereo_rig, rectified_projection

ARMS = ('ambient','axial','oblique')
TARGET_S = (1.8,2.5,3.2,3.9,4.6)


def topic_dict(db, name, cls, wanted):
    result={}
    for raw, in bag_messages(db,name):
        msg=deserialize_message(raw,cls)
        tick=source_ns(msg.header.stamp)
        if tick in wanted:
            result[tick]=msg
    return result


def measure_arm(folder):
    (db,)=(folder/'raw').glob('*.db3')
    common=sorted(image_ticks(db,'left')&image_ticks(db,'right'))
    if not common:
        raise ValueError('no exactly paired stereo frames')
    relative=(np.array(common,dtype=np.int64)-common[0])/1e9
    if relative.max()<TARGET_S[-1]:
        raise ValueError(f'{folder.name} capture too short: {relative.max()}')
    keys={common[np.argmin(abs(relative-t))] for t in TARGET_S}
    truth=truth_poses(db)
    fixed_position=truth[1].mean(axis=0)
    span=float(np.linalg.norm(np.ptp(truth[1],axis=0)))
    rotations=truth[2]((truth[0]-truth[0][0])/1e9)
    angle=np.rad2deg(np.max((rotations[0].inv()*rotations).magnitude()))
    if span>.005 or angle>.1:
        raise ValueError('stationary fixture moved in recorded odometry')
    rig,base=read_stereo_rig(folder/'config_snapshot/robot.scn')
    center,(radius,lo,hi),*_=surface_targets(folder/'config_snapshot/world.scn')['pillar_main']
    left_mount=rig['left']
    streams={}
    for e in rig:
        st=f'/bluerov2/stereo/{e}'
        streams[e]=(topic_dict(db,st+'/image_color',Image,keys),
                    topic_dict(db,st+'/camera_info',CameraInfo,keys))
    rows=[]
    for tick in sorted(keys):
        left,right=(rgb_decode(streams[e][0][tick]) for e in ('left','right'))
        if left.shape!=right.shape or left.shape[:2]!=(720,1280):
            raise ValueError('comparison must preserve original 720p raster')
        p,r=(rectified_projection(streams[e][1][tick],e,base) for e in ('left','right'))
        if not np.allclose(p[:3],r[:3]) or not np.allclose(p[4:],r[4:]):
            raise ValueError('left, right calibration disagree')
        fx,fy,cx,cy=p[0],p[5],p[2],p[6]
        depth,_,_=stereo_depth(left,right,fx*base,stereo_matcher(fx*base))
        gray=cv2.cvtColor(left,cv2.COLOR_RGB2GRAY)
        textured=x_texture(gray)
        rot,where=truth_at(truth,tick)
        camera=where+rot.apply(left_mount.position)
        rot=rot*left_mount.rotation
        # 4-pixel audit sampling, identical to the previous raw-frame check.
        v,u=np.mgrid[0:720:4,0:1280:4]
        ray=rot.apply(np.stack(((u-cx)/fx,(v-cy)/fy,np.ones_like(u)),axis=-1).reshape(-1,3))
        expected,regions=audit_regions(ray,camera,center,radius,(lo,hi))
        got=depth[v,u].ravel()
        agrees=(got>0)&(abs(got-expected)<=.15)
        texture=textured[v,u].ravel()
        row=dict(source_ns=tick,elapsed_s=(tick-common[0])/1e9)
        for name,region in regions.items():
            pixels=gray[v,u].ravel()[region]
            row[name]=dict(pixels=int(region.sum()),texture_pass=int((region&texture).sum()),
                           admitted_stereo=int((region&(got>0)).sum()),agree_within_15cm=int((region&agrees).sum()),
                           median_gray=float(np.median(pixels)),
                           clipped_gray=int(np.count_nonzero(pixels>=250)))
        rows.append(row)
        if len(rows)==3:
            view=(left.copy(),depth[v,u].copy(),(regions['center']&agrees).reshape(v.shape))
    summary=dict(source_folder=folder.name,matched_pairs=len(common),frames=rows,rotation_span_deg=float(angle),
                 pose_span_m=span,position_world_ned_m=fixed_position.tolist(),
                 body_quaternion_xyzw=rotations[0].as_quat().tolist(),camera_projection=list(p))
    return summary,view


def plot(path,data):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import font_manager,pyplot as plt
    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),'axes.unicode_minus':False})
    fig,axes=plt.subplots(2,3,figsize=(12.1,6.3),layout='constrained',facecolor='#edf4f6')
    fig.suptitle('同一艇位与柱面 · 只改变灯位',fontsize=18)
    names=('环境光参考','正向补光','斜侧补光')
    for j,(name,(report,(image,depth,verified))) in enumerate(zip(names,data)):
        axes[0,j].imshow(image)
        axes[0,j].set_title(name+' · 左目原图')
        axes[1,j].imshow(image[::4,::4],alpha=.26)
        y,x=np.nonzero(verified)
        axes[1,j].scatter(x,y,c='#0d715f',s=3)
        count=sum(f['center']['agree_within_15cm'] for f in report['frames'])
        total=sum(f['center']['pixels'] for f in report['frames'])
        axes[1,j].set_title(f'柱面中央 · {100*count/total:.2f}% 有可靠深度')
        for a in axes[:,j]:
            a.axis('off')
    fig.savefig(path,dpi=145)
    plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw_parent',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    cv2.setNumThreads(2)
    arms=[measure_arm(args.raw_parent/m) for m in ARMS]
    positions=np.array([a['position_world_ned_m'] for a,_ in arms])
    attitudes=np.array([a['body_quaternion_xyzw'] for a,_ in arms])
    if np.linalg.norm(np.ptp(positions,axis=0))>.005 or not all(
            np.array_equal(a['camera_projection'], arms[0][0]['camera_projection']) for a,_ in arms
            ) or np.min(np.abs(attitudes@attitudes[0]))<np.cos(np.deg2rad(.1)/2):
        raise ValueError('arms have different camera calibration or fixture position')
    args.out.mkdir(parents=True,exist_ok=False)
    plot(args.out/'same-pose-lighting.png',arms)
    report=dict(scope='same fixed simulator scene, no truth enters stereo matching; truth selects and scores real surface pixels',
                sampling_stride_px=4, depth_tolerance_m=.15, arms={k:a[0] for k,a in zip(ARMS,arms)})
    (args.out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
