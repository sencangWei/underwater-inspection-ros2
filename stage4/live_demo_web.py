"""Serve a read-only Stage 4 monitor dashboard on IPv4 loopback."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
from pathlib import Path
from threading import Event, Thread
from time import monotonic


LEFT = '/bluerov2/stereo/left/image_color'
STATUS_LIMIT = 256 * 1024
STALE_IMAGE_S = 3.


HTML = '''<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>水下机器人 · 实时演示</title><style>
*{box-sizing:border-box}body{color:#e9f7ff;background:#102331;font:16px system-ui;margin:24px auto;max-width:1080px;padding:0 16px}
[hidden]{display:none!important}
h1{font-size:28px;margin-bottom:4px}h2{font-size:18px;margin-top:0}p{color:#bcd6e1}main{display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(260px,1fr))}
section{padding:16px;background:#193443;border:1px solid #315464;border-radius:12px}#camera{grid-column:1/-1}img{display:block;max-width:100%;width:640px;border-radius:6px}
dl{display:grid;grid-template-columns:116px 1fr;gap:7px;margin-bottom:0}dt{color:#a8c5d3}dd{margin:0;overflow-wrap:anywhere}small{color:#aac9d5}
svg{width:100%;max-width:520px;height:auto;margin-top:10px}svg text{fill:#aac9d5;font-size:12px}
canvas{width:100%;max-width:360px;image-rendering:pixelated;aspect-ratio:auto;margin-top:8px;border:1px solid #496574}
</style><h1>水下机器人 · 实时演示</h1><p id="clock">等待监视器数据</p><main>
<section><h2>传感器</h2><dl id="sensor"></dl><small>Hz 为页面收到消息的墙钟频率。</small></section>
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
<section><h2>锁点与抗流</h2><dl id="hold"></dl></section>
<section><h2>已知地图绕管 · 真值控制对照</h2><dl id="pipe"></dl>
<svg id="pipe_chart" viewBox="0 0 360 142" role="img" aria-label="北向和深度的计划与实际轨迹" hidden>
<rect x="42" y="6" width="308" height="106" fill="#142c39" stroke="#496574"/>
<polyline id="pipe_plan" fill="none" stroke="#f3cc63" stroke-width="2"/><polyline id="pipe_actual" fill="none" stroke="#65dff5" stroke-width="2"/>
<text x="42" y="131">北向(m) →</text><text x="2" y="16">深度</text><text x="9" y="33">↓</text>
<text x="126" y="131" style="fill:#f3cc63">— 计划</text><text x="213" y="131" style="fill:#65dff5">— 实际</text></svg>
<small>已知场景跟踪独立于在线建图与未知地图规划。</small></section>
<section id="camera" hidden><h2>左目实时预览</h2><img id="view" alt="等待实时左目画面">
<p id="preview_state">等待画面</p><small>仅预览缩放与限帧，原始双目分辨率和录包不变。</small></section></main>
<p><small>只读显示，不向机器人发命令。控制反馈偏移不等于独立定位精度。</small></p>
<script>
'use strict';
const preview = __PREVIEW__;
const text = (id,v) => document.getElementById(id).textContent=v;
const labels = {no_messages:'待数据',stale:'过期',receiving:'在线',ahead_of_last_clock:'超前待对齐'};
const num = (x,d=2) => typeof x==='number' ? x.toFixed(d) : '—';
const xyz = (a,d=2) => Array.isArray(a)&&a.length===3 ? a.map(n=>num(n,d)).join(' / ') : '—';
const hz = s => (labels[s?.state] || '待数据') + (s?.unique_receipt_hz==null ? '' : ` / ${num(s.unique_receipt_hz,1)} Hz`);
const sensorRow = (s,detail) => hz(s) + (detail ? ' / '+detail : '');
const display = (id, rows) => {
  const n=document.getElementById(id);n.replaceChildren();
  for (const [k,v] of rows) { const a=document.createElement('dt'), b=document.createElement('dd');a.textContent=k;b.textContent=v;n.append(a,b); }
};
function showGrid(stream) {
  const v=stream?.values||{}, canvas=document.getElementById('grid');
  const valid=v.valid===true&&Number.isInteger(v.width)&&Number.isInteger(v.height)&&v.width>0&&v.height>0&&
    v.width<=96&&v.height<=96&&Array.isArray(v.cells)&&v.cells.length===v.width*v.height;
  canvas.toggleAttribute('hidden',!valid);
  text('grid_state',valid ? `${hz(stream)} · ${v.raw_width}×${v.raw_height} 格 · ${num(v.resolution_m)} m/格` : hz(stream));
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
  const valid=Array.isArray(list)&&list.length>=2&&list.every(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite));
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
function show(x) {
  const s=x.streams||{}, h=x.hold||{}, v=h.values||{}, q=x.three_d_query||{}, f=s.feedback?.values||{}, c=s.current?.values||{};
  const cam=s=>s?.values?.width ? `${s.values.width}×${s.values.height}（CameraInfo）`:'';
  text('clock', x.clock_ns ? `仿真时钟 ${(x.clock_ns/1e9).toFixed(3)} s` : '仿真时钟待数据');
  display('sensor', [['双目左',sensorRow(s.left_camera,cam(s.left_camera))],['双目右',sensorRow(s.right_camera,cam(s.right_camera))],
    ['IMU',hz(s.imu)], ['角速度 rad/s',xyz(s.imu?.values?.gyro_rad_s,3)],
    ['加速度 m/s²',xyz(s.imu?.values?.acceleration_m_s2)],
    ['Bar30 深度',sensorRow(s.bar30,s.bar30?.values?.depth_m==null?'':num(s.bar30.values.depth_m,2)+' m')],
    ['Ping360 逐束',sensorRow(s.ping360,s.ping360?.values?.angle_rad==null?'':num(s.ping360.values.angle_rad,2)+' rad')],
    ['该束采样点',s.ping360?.values?.bin_count??'—']]);
  const qv=q.values||{}, mv=s.octomap?.values||{}, pv=s.nav2_path?.values||{};
  display('mapping', [['三维占据图',sensorRow(s.octomap,mv.bytes==null?'':`${mv.bytes} 字节`)],
    ['Nav2 路径',sensorRow(s.nav2_path,pv.poses==null?'':`${pv.poses} 个姿态`)],
    ['三维查询',sensorRow(q,qv.result ? `${qv.result}（只读，不驱动）`:'')],['在线规划跟踪','此面板不作核验']]);
  showGrid(s.occupancy_grid);
  showQuery(q);
  showPipe(x.known_pipe_tracking);
  const modes={manual:'手柄',brake:'刹车',return:'回拉',hold:'保持'};
  display('hold', [['控制状态',sensorRow(h,v.event==='run_failed' ? '已退出 '+v.reason : modes[v.mode]||v.mode)],
    ['反馈来源',v.feedback_source||f.feedback_source||'待数据'],['反馈准入',f.reason||'待数据'],
    ['已应用海流',sensorRow(s.current,c.applied_ned_m_s ? `[${c.applied_ned_m_s.join(', ')}] m/s NED`:'')],
    ['当前反馈偏移',num(v.controller_horizontal_lock_offset_m,3)+' m'],['保持峰值',num(v.hold_peak_offset_m,3)+' m'],
    ['保持10秒偏移',num(v.first_sample_at_or_after_10s?.error_m,3)+' m']]);
}
async function update() { try {
  const r=await fetch('/status.json',{cache:'no-store'}); if(!r.ok) throw new Error(); show(await r.json());
} catch {show({});text('clock','监视器尚未写入有效状态');} setTimeout(update,500); }
update();
if(preview){
  document.getElementById('camera').hidden=false;
  const image=document.getElementById('view');
  const next=()=>setTimeout(()=>image.src='/left.jpg?t='+Date.now(),350);
  image.onload=()=>{text('preview_state','ROS 左目实况'); next();};
  image.onerror=()=>{text('preview_state','未收到新鲜左目画面'); next();};
  next();
}
</script></html>'''


class Preview:
    frame = None

    def current(self):
        latest = self.frame
        if latest is None or monotonic()-latest[0] > STALE_IMAGE_S:
            return None
        return latest[1]


def camera_worker(preview, stop, fps):
    import rclpy
    from PIL import Image
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image as RosImage

    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node = Node('stage4_demo_preview')
    next_frame = 0.

    def on_image(msg):
        nonlocal next_frame
        now = monotonic()
        if now < next_frame or msg.encoding != 'rgb8':
            return
        next_frame = now+1/fps
        if (not 0 < msg.width <= 3840 or not 0 < msg.height <= 2160 or msg.step < 3*msg.width
                or len(msg.data) != msg.step*msg.height):
            return
        raw = bytes(msg.data)
        image = Image.frombytes('RGB',(msg.width,msg.height),raw,'raw','RGB',msg.step,1)
        image.thumbnail((640,360),getattr(Image,'Resampling',Image).BILINEAR)
        out = BytesIO()
        image.save(out,format='JPEG',quality=72)
        preview.frame = (now,out.getvalue())

    node.create_subscription(RosImage,LEFT,on_image,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    try:
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.15)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def make_handler(status, preview):
    html = HTML.replace('__PREVIEW__','true' if preview is not None else 'false').encode()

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
                        body = file.read(STATUS_LIMIT+1)
                    if len(body)>STATUS_LIMIT or not isinstance(json.loads(body),dict):
                        raise ValueError('invalid monitor status')
                except (OSError,ValueError,RecursionError):
                    self.respond(503,'application/json',b'{"state":"no_status"}')
                else:
                    self.respond(200,'application/json',body)
            elif uri == '/left.jpg' and preview is not None:
                frame = preview.current()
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
    cli.add_argument('--preview',action='store_true',help='enable downscaled left preview from local ROS graph (requires Pillow)')
    cli.add_argument('--preview-fps',type=float,default=2.)
    args = cli.parse_args()
    if not (1 <= args.port <= 65535 and 0 < args.preview_fps <= 4):
        cli.error('expected a valid port and preview FPS in (0, 4]')
    if args.preview:
        try:
            import PIL  # noqa: F401
            import rclpy  # noqa: F401
        except ImportError as error:
            cli.error(f'preview requires sourced ROS and Pillow: {error}')
    preview = Preview() if args.preview else None
    stop, worker = Event(), None
    with ThreadingHTTPServer(('127.0.0.1',args.port),make_handler(args.status,preview)) as server:
        if preview is not None:
            worker = Thread(target=camera_worker,args=(preview,stop,args.preview_fps),daemon=True)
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
