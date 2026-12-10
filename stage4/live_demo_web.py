"""Serve a read-only Stage 4 monitor dashboard on IPv4 loopback."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import os
from pathlib import Path
from threading import Event, Thread
from time import monotonic, time


LEFT = '/bluerov2/stereo/left/image_color'
RIGHT = '/bluerov2/stereo/right/image_color'
STATUS_LIMIT = 256 * 1024
STALE_IMAGE_S = STALE_STATUS_S = 3.


HTML = '''<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>水下机器人 · 实时演示</title><style>
*{box-sizing:border-box}body{color:#e9f7ff;background:#102331;font:16px system-ui;margin:24px auto;max-width:1080px;padding:0 16px}
[hidden]{display:none!important}
h1{font-size:28px;margin-bottom:4px}h2{font-size:18px;margin-top:0}p{color:#bcd6e1}main{display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(260px,1fr))}
section{padding:16px;background:#193443;border:1px solid #315464;border-radius:12px}#camera{grid-column:1/-1}img{display:block;width:100%;max-width:640px;border-radius:6px}
.eyes{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(280px,100%),1fr));gap:12px}.eyes figure{margin:0}.eyes figcaption{margin:6px 0;color:#bcd6e1}
dl{display:grid;grid-template-columns:116px 1fr;gap:7px;margin-bottom:0}dt{color:#a8c5d3}dd{margin:0;overflow-wrap:anywhere}small{color:#aac9d5}
svg{width:100%;max-width:520px;height:auto;margin-top:10px}svg text{fill:#aac9d5;font-size:12px}
canvas{width:100%;max-width:360px;image-rendering:pixelated;aspect-ratio:auto;margin-top:8px;border:1px solid #496574}
</style><h1>水下机器人 · 实时演示</h1><p id="clock">等待监视器数据</p><main>
<section><h2>传感器</h2><dl id="sensor"></dl><small>Hz 为 ROS 监视器收到消息的墙钟频率，源龄以仿真时钟为准。相机频率用 CameraInfo 核对。</small></section>
<section><h2>地图与规划</h2><dl id="mapping"></dl></section>
<section><h2>在线占据图 · 二维俯视投影</h2><p id="grid_state">待地图数据</p>
<canvas id="grid" hidden role="img" aria-label="当前 OctoMap 二维占据格投影"></canvas>
<small>灰色未知，浅色空闲，橙色占据。俯视投影仅用于展示，不是三维规划地图。</small></section>
<section id="query_chart" hidden><h2>在线三维查询 · 北向—深度</h2><p id="query_state"></p>
<svg viewBox="0 0 360 142" role="img" aria-label="只读三维查询得到的已认证路线">
<rect x="42" y="6" width="308" height="106" fill="#142c39" stroke="#496574"/>
<polyline id="query_path" fill="none" stroke="#f3cc63" stroke-width="2"/>
<text x="42" y="131">北向(m) →</text><text x="2" y="16">深度</text><text x="9" y="33">↓</text></svg>
<small>只显示当前地图查询中通过净空认证的路线，不向机器人发控制命令。</small></section>
<section><h2>锁点与抗流</h2><dl id="hold"></dl>
<svg id="hold_chart" viewBox="0 0 360 142" role="img" aria-label="当前同一锁点的水平反馈偏移曲线" hidden>
<rect x="44" y="6" width="306" height="106" fill="#142c39" stroke="#496574"/>
<polyline id="hold_error" fill="none" stroke="#65dff5" stroke-width="2"/>
<text id="hold_curve_max" x="4" y="17"></text><text x="21" y="112">0</text>
<text id="hold_curve_time" x="44" y="131"></text></svg>
<small id="hold_scope"></small></section>
<section><h2>已知地图绕管 · 真值控制对照</h2><dl id="pipe"></dl>
<svg id="pipe_chart" viewBox="0 0 360 142" role="img" aria-label="北向和深度的计划与实际轨迹" hidden>
<rect x="42" y="6" width="308" height="106" fill="#142c39" stroke="#496574"/>
<polyline id="pipe_plan" fill="none" stroke="#f3cc63" stroke-width="2"/><polyline id="pipe_actual" fill="none" stroke="#65dff5" stroke-width="2"/>
<text x="42" y="131">北向(m) →</text><text x="2" y="16">深度</text><text x="9" y="33">↓</text>
<text x="126" y="131" style="fill:#f3cc63">— 计划</text><text x="213" y="131" style="fill:#65dff5">— 实际</text></svg>
<small>已知场景跟踪独立于在线建图与未知地图规划。</small></section>
<section id="camera" hidden><h2>双目实时预览</h2><div class="eyes">
<figure><figcaption id="left_state">等待左目</figcaption><img id="left_view" alt="实时左目画面" hidden></figure>
<figure id="right_eye"><figcaption id="right_state">等待右目</figcaption><img id="right_view" alt="实时右目画面" hidden></figure>
</div><small>两目独立预览，不作同步验收。仅预览缩放与限帧，原始双目分辨率和录包不变。</small></section></main>
<p><small>只读显示，不向机器人发命令。控制反馈偏移不等于独立定位精度。</small></p>
<script>
'use strict';
const preview = __PREVIEW__;
const rightPreview = __RIGHT_PREVIEW__;
const text = (id,v) => document.getElementById(id).textContent=v;
const labels = {no_messages:'待数据',stale:'过期',receiving:'在线',ahead_of_last_clock:'超前待对齐'};
const num = (x,d=2) => typeof x==='number' ? x.toFixed(d) : '—';
const xyz = (a,d=2) => Array.isArray(a)&&a.length===3 ? a.map(n=>num(n,d)).join(' / ') : '—';
const hz = s => (labels[s?.state] || '待数据') + (s?.unique_receipt_hz==null ? '' : ` / ${num(s.unique_receipt_hz,1)} Hz`);
const age = s => Number.isFinite(s?.source_age_ms) ? `源龄 ${num(s.source_age_ms,0)} ms` :
  Number.isFinite(s?.receipt_age_ms) ? `收包龄 ${num(s.receipt_age_ms,0)} ms` : '';
const sensorRow = (s,detail) => [hz(s),age(s),detail].filter(Boolean).join(' / ');
const display = (id, rows) => {
  const n=document.getElementById(id);n.replaceChildren();
  for (const [k,v] of rows) { const a=document.createElement('dt'), b=document.createElement('dd');a.textContent=k;b.textContent=v;n.append(a,b); }
};
function showGrid(stream) {
  const v=stream?.values||{}, canvas=document.getElementById('grid');
  const valid=stream?.state==='receiving'&&v.valid===true&&Number.isInteger(v.width)&&Number.isInteger(v.height)&&v.width>0&&v.height>0&&
    v.width<=96&&v.height<=96&&Array.isArray(v.cells)&&v.cells.length===v.width*v.height;
  canvas.toggleAttribute('hidden',!valid);
  text('grid_state',sensorRow(stream,valid ? `${v.raw_width}×${v.raw_height} 格 · ${num(v.resolution_m)} m/格` : ''));
  if(!valid) return;
  canvas.width=v.width;canvas.height=v.height;
  const ctx=canvas.getContext('2d'), pixels=ctx.createImageData(v.width,v.height);
  const unknown=[92,104,116,255],free=[197,228,231,255],occupied=[248,141,61,255];
  for(let y=0;y<v.height;y++) for(let x=0;x<v.width;x++) {
    const value=v.cells[y*v.width+x];
    pixels.data.set(value===100?occupied:value===0?free:unknown,4*((v.height-1-y)*v.width+x));
  }
  ctx.putImageData(pixels,0,0);
}
function showQuery(query) {
  const v=query?.values||{}, list=v.certified_path_north_depth_m;
  const valid=query?.state==='receiving'&&Array.isArray(list)&&list.length>=2&&list.every(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite));
  document.getElementById('query_chart').toggleAttribute('hidden',!valid);
  if(!valid) return;
  const ns=list.map(p=>p[0]), ds=list.map(p=>p[1]);
  const n0=Math.min(...ns), d0=Math.min(...ds), nw=Math.max(.1,Math.max(...ns)-n0), dw=Math.max(.1,Math.max(...ds)-d0);
  document.getElementById('query_path').setAttribute('points',list.map(p=>`${46+(p[0]-n0)*300/nw},${10+(p[1]-d0)*98/dw}`).join(' '));
  text('query_state',`${hz(query)} · ${list.length} 个已认证航点 · 深度 ${num(d0)}–${num(Math.max(...ds))} m`);
}
function showPipe(info) {
  const p=info?.values||{}, pair=a=>Array.isArray(a)&&a.length===2&&a.every(Number.isFinite);
  const point=a=>Array.isArray(a)&&a.length===3 ? `N ${num(a[0])} / 深 ${num(a[2])} m` : '—';
  const state = {known_pipe_tracking:'跟踪中',known_pipe_goal_reached:'到点',run_failed:'退出 '+(p.reason||'')};
  display('pipe',[['运行',sensorRow(info,state[p.event])],['计划位置',point(p.target_ned_m)],
    ['实际位置',point(p.actual_ned_m)],['目标距离',num(p.final_error_m??p.goal_distance_m,3)+' m']]);
  const trace=(info?.north_depth_trace||[]).filter(t=>pair(t.target_north_depth_m)&&pair(t.actual_north_depth_m));
  const chart=document.getElementById('pipe_chart');chart.toggleAttribute('hidden',!trace.length);
  if (!trace.length) return;
  const all=trace.flatMap(t=>[t.target_north_depth_m,t.actual_north_depth_m]);
  const ns=all.map(p=>p[0]), ds=all.map(p=>p[1]);
  const n0=Math.min(...ns), d0=Math.min(...ds), nw=Math.max(.1,Math.max(...ns)-n0), dw=Math.max(.1,Math.max(...ds)-d0);
  const coords=key=>trace.map(t=>`${46+(t[key][0]-n0)*300/nw},${10+(t[key][1]-d0)*98/dw}`).join(' ');
  document.getElementById('pipe_plan').setAttribute('points',coords('target_north_depth_m'));
  document.getElementById('pipe_actual').setAttribute('points',coords('actual_north_depth_m'));
}
function showHold(hold) {
  const patch=hold?.values||{};
  const scope={truth:'真值反馈控制对照（不是定位精度）',svin2:'SVIn2 控制反馈偏移（不是独立真值误差）'};
  const kind=scope[patch.feedback_source];
  const trace=(Array.isArray(hold?.error_trace)?hold.error_trace:[]).filter(
    p=>Array.isArray(p)&&p.length===2&&p.every(v=>Number.isFinite(v)&&v>=0));
  const visible=!!kind&&trace.length>=2;
  document.getElementById('hold_chart').toggleAttribute('hidden',!visible);
  const holding=hold?.state==='receiving'&&patch.event==='hold_sample'&&patch.mode==='hold';
  text('hold_scope',kind ? `${holding?'同一锁点 · ': '最后记录（非实时） · '}${kind}` : '等待有效的锁点反馈来源');
  if (!visible) return;
  const t0=trace[0][0], t1=trace[trace.length-1][0], tspan=Math.max(.1,t1-t0);
  const maxHeight=Math.max(.01,...trace.map(p=>p[1]));
  document.getElementById('hold_error').setAttribute('points',trace.map(([t,e])=>`${44+(t-t0)*306/tspan},${112-e*106/maxHeight}`).join(' '));
  text('hold_curve_max',num(maxHeight,3)+' m');
  text('hold_curve_time',`保持时长 ${num(t0,1)}–${num(t1,1)} s`);
}
function show(x) {
  const s=x.streams||{}, h=x.hold||{}, v=h.values||{}, q=x.three_d_query||{}, f=s.feedback?.values||{}, c=s.current?.values||{};
  const cam=s=>s?.values?.width ? `${s.values.width}×${s.values.height}（CameraInfo）`:'';
  const clk=x.clock||{}, speed=clk.sim_s_per_wall_s;
  const pace=Number.isFinite(speed) ? `实测 ${num(speed,2)}×（${speed<.95?'低于原速':speed<=1.05?'约原速':'高于原速'}）` : '';
  text('clock', x.clock_ns ? [`仿真时钟 ${(x.clock_ns/1e9).toFixed(3)} s`,clk.state==='stale'?'停更':pace].filter(Boolean).join(' / ') : '仿真时钟待数据');
  display('sensor', [['双目左',sensorRow(s.left_camera,cam(s.left_camera))],['双目右',sensorRow(s.right_camera,cam(s.right_camera))],
    ['IMU',sensorRow(s.imu)], ['姿态 R/P/Y（°）',xyz(s.imu?.values?.orientation_rpy_deg,1)], ['角速度 rad/s',xyz(s.imu?.values?.gyro_rad_s,3)],
    ['加速度 m/s²',xyz(s.imu?.values?.acceleration_m_s2)],
    ['Bar30 深度',sensorRow(s.bar30,s.bar30?.values?.depth_m==null?'':num(s.bar30.values.depth_m,2)+' m')],
    ['Ping360 逐束',sensorRow(s.ping360,s.ping360?.values?.angle_rad==null?'':num(s.ping360.values.angle_rad,2)+' rad')],
    ['该束采样点',s.ping360?.values?.bin_count??'—'], ['DVL / USBL','当前面板未接入']]);
  const qv=q.values||{}, mv=s.octomap?.values||{}, pv=s.nav2_path?.values||{};
  const start={exact_admitted_svin2:'当前估计艇位',fixed:'固定起点'}[qv.start_source]||'';
  const decision={PATH:'PATH · 有路线',STOP:'STOP · 不放行',REJECTED:'查询未准入'}[qv.result]||'';
  const fixed={planned:'定深有路线',STOP:'STOP',not_comparable_native_layer:'起终点不在同一深度格'}[qv.fixed_depth_result]||'—';
  display('mapping', [['三维占据图',sensorRow(s.octomap,mv.bytes==null?'':`${mv.bytes} 字节`)],
    ['Nav2 路径',sensorRow(s.nav2_path,pv.poses==null?'':`${pv.poses} 个姿态`)],
    ['三维查询',sensorRow(q,decision ? `${decision}（只读，不驱动）`:'')], ['查询起点',start||'—'],
    ['定深对照',fixed], ['未准入原因',qv.reason||'—'], ['在线规划跟踪','此面板不作核验']]);
  showGrid(s.occupancy_grid);
  showQuery(q);
  showPipe(x.known_pipe_tracking);
  showHold(h);
  const modes={manual:'手柄',brake:'刹车',return:'回拉',hold:'保持'};
  display('hold', [['控制状态',sensorRow(h,v.event==='run_failed' ? '已退出 '+v.reason : modes[v.mode]||v.mode)],
    ['反馈来源',v.feedback_source||f.feedback_source||'待数据'],['反馈准入',sensorRow(s.feedback,f.reason)],
    ['控制所用位姿龄',v.control_pose_age_ms==null?'—':num(v.control_pose_age_ms,0)+' ms'],
    ['已应用海流',sensorRow(s.current,c.applied_ned_m_s ? `[${c.applied_ned_m_s.join(', ')}] m/s NED`:'')],
    ['当前反馈偏移',num(v.controller_horizontal_lock_offset_m,3)+' m'],['保持峰值',num(v.hold_peak_offset_m,3)+' m'],
    ['保持10秒偏移',num(v.first_sample_at_or_after_10s?.error_m,3)+' m']]);
}
async function update() { try {
  const r=await fetch('/status.json',{cache:'no-store'}), data=await r.json();
  if(!r.ok) throw new Error(data.state);
  show(data);
} catch (e) {show({});text('clock',e.message==='stale_snapshot'?'监视器已停更，实时状态已清空':'监视器尚未写入有效状态');} setTimeout(update,500); }
update();
function showPreview(eye, title) {
  const image=document.getElementById(eye+'_view');
  const next=()=>setTimeout(()=>image.src='/'+eye+'.jpg?t='+Date.now(),350);
  image.onload=()=>{image.hidden=false;text(eye+'_state','ROS '+title+'实况');next();};
  image.onerror=()=>{image.hidden=true;text(eye+'_state','未收到新鲜'+title+'画面');next();};
  next();
}
if(preview){
  document.getElementById('camera').hidden=false;
  document.getElementById('right_eye').hidden=!rightPreview;
  showPreview('left','左目');
  if(rightPreview) showPreview('right','右目');
}
</script></html>'''


class Preview:
    frame = None

    def current(self):
        latest = self.frame
        if latest is None or monotonic()-latest[0] > STALE_IMAGE_S:
            return None
        return latest[1]


def camera_worker(previews, stop, fps):
    import rclpy
    from PIL import Image
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image as RosImage

    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node = Node('stage4_demo_preview')

    def bind(topic, preview):
        next_frame, last_stamp = 0., None

        def on_image(msg):
            nonlocal next_frame, last_stamp
            now = monotonic()
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if now < next_frame or stamp <= 0 or stamp == last_stamp or msg.encoding != 'rgb8':
                return
            if (not 0 < msg.width <= 3840 or not 0 < msg.height <= 2160 or msg.step < 3*msg.width
                    or len(msg.data) != msg.step*msg.height):
                return
            image = Image.frombytes('RGB',(msg.width,msg.height),bytes(msg.data),'raw','RGB',msg.step,1)
            image.thumbnail((640,360),getattr(Image,'Resampling',Image).BILINEAR)
            out = BytesIO()
            image.save(out,format='JPEG',quality=72)
            preview.frame = (now,out.getvalue())
            next_frame, last_stamp = now+1/fps, stamp

        node.create_subscription(RosImage,topic,on_image,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))

    for topic, preview in previews.items():
        bind(topic,preview)
    try:
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.15)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def make_handler(status, preview, right_preview=None):
    images = {'/left.jpg':preview,'/right.jpg':right_preview}
    html = HTML.replace('__PREVIEW__','true' if preview is not None else 'false').replace(
        '__RIGHT_PREVIEW__','true' if right_preview is not None else 'false').encode()

    class Dashboard(BaseHTTPRequestHandler):
        def log_request(self, *args):
            pass

        def respond(self, status_code, kind, data):
            self.send_response(status_code)
            self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Security-Policy',"default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; img-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            uri = self.path.partition('?')[0]
            if uri == '/':
                self.respond(200,'text/html; charset=utf-8',html)
            elif uri == '/status.json':
                try:
                    with status.open('rb') as file:
                        stale = time()-os.fstat(file.fileno()).st_mtime > STALE_STATUS_S
                        body = b'' if stale else file.read(STATUS_LIMIT+1)
                    if not stale and (len(body)>STATUS_LIMIT or not isinstance(json.loads(body),dict)):
                        raise ValueError('invalid monitor status')
                except (OSError,ValueError,RecursionError):
                    self.respond(503,'application/json',b'{"state":"no_status"}')
                else:
                    if stale:
                        self.respond(503,'application/json',b'{"state":"stale_snapshot"}')
                    else:
                        self.respond(200,'application/json',body)
            elif (image := images.get(uri)) is not None:
                frame = image.current()
                if frame is None:
                    self.respond(503,'text/plain',b'no fresh image')
                else:
                    self.respond(200,'image/jpeg',frame)
            else:
                self.respond(404,'text/plain',b'not found')

    return Dashboard


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--status',type=Path,required=True,help='JSON produced by live_demo_monitor.py --json-out')
    cli.add_argument('--port',type=int,default=8765,help='IPv4 loopback port for SSH forwarding')
    cli.add_argument('--preview',action='store_true',help='enable downscaled stereo previews from local ROS graph (requires Pillow)')
    cli.add_argument('--preview-fps',type=float,default=2.,help='wall-clock maximum for each eye')
    args = cli.parse_args()
    if not (1 <= args.port <= 65535 and 0 < args.preview_fps <= 4):
        cli.error('expected a valid port and preview FPS in (0, 4]')
    if args.preview:
        try:
            import PIL  # noqa: F401
            import rclpy  # noqa: F401
        except ImportError as error:
            cli.error(f'preview requires sourced ROS and Pillow: {error}')
    previews = {topic:Preview() for topic in (LEFT,RIGHT)} if args.preview else {}
    stop, worker = Event(), None
    with ThreadingHTTPServer(('127.0.0.1',args.port),make_handler(args.status,previews.get(LEFT),previews.get(RIGHT))) as server:
        if previews:
            worker = Thread(target=camera_worker,args=(previews,stop,args.preview_fps),daemon=True)
            worker.start()
        print(f'Stage 4 dashboard: http://127.0.0.1:{args.port}/',flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            if worker is not None:
                worker.join(timeout=1)


if __name__ == '__main__':
    main()
