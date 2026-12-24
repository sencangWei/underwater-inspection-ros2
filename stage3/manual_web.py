"""Loopback-only bridge to the isolated manual simulator."""
import base64
import json
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
import numpy as np
from goal_preview import route

bus = Path('/manual')
folder = Path(sys.argv[1])
lock = Lock()
track = []
host = '127.0.0.1:18753'


def live_route(grid, parts):
    """Straight-line preview on the live stage3_map grid (manual web chain)."""
    x, y, d = (float(v) for v in parts)
    step = float(grid['resolution'])
    origin = np.asarray(grid['origin'], dtype=float)
    state = grid['state']
    body = np.asarray(grid['body'], dtype=float)
    shape = state.shape

    def free(px, py):
        ix = int((px - origin[0]) // step)
        iy = int((py - origin[1]) // step)
        return 0 <= ix < shape[0] and 0 <= iy < shape[1] and int(state[ix, iy, 0]) == 0

    inside = (origin[0] <= x < origin[0] + shape[0] * step
              and origin[1] <= y < origin[1] + shape[1] * step and d > 0)
    target = [x, y, -d]
    start = [float(body[0]), float(body[1]), -d]
    blocked = [False, not (inside and free(x, y))]
    path = []
    length = None
    if not blocked[1]:
        dist = float(np.hypot(x - body[0], y - body[1]))
        n = max(2, int(dist / step) + 1)
        pts = [[body[0] + (x - body[0]) * k / n, body[1] + (y - body[1]) * k / n, -d]
               for k in range(n + 1)]
        # The robot's own cell is often still unknown; ignore the 0.25 m around it.
        if all(free(p[0], p[1]) for p in pts
               if np.hypot(p[0] - body[0], p[1] - body[1]) >= 0.25):
            path = pts
            length = dist
    return dict(path=path, endpoints=[start, target], strict_path=bool(path),
                length_m=length, blocked_endpoints=blocked, stamp=int(grid['stamp']))


def fresh(name, age):
    return (bus/name).exists() and time.time()-(bus/name).stat().st_mtime < age


def snapshot():
    with np.load(folder/'detour.npz') as f:
        grid = f['state'].astype('i1')
        origin = f['origin']
        step = float(f['resolution'])
        body = f['body'].tolist()
        if not track or np.linalg.norm(np.subtract(track[-1],body))>.015:
            track.append(body)
        return dict(body=body,front=f['front'].tolist(),origin=origin.tolist(),
                    limit=(origin+step*np.array(grid.shape)).tolist(),step=step,
                    shape=grid.shape,track=track[-500:],stamp=str(f['stamp']),
                    data=base64.b64encode(grid.tobytes()).decode())


class Web(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def reply(self,data,mime='application/json'):
        if not isinstance(data,bytes):
            data=json.dumps(data).encode()
        self.send_response(200)
        self.send_header('Content-Type',mime)
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        if (self.headers.get('Host')!=host or self.headers.get('Origin')!='http://'+host):
            return self.send_error(403)
        if self.path=='/auto':
            # Manual -> auto handover: the pilot switches to the Nav2 path once
            # /manual/auto exists (live_opti_acoustic_manual).  An optional
            # {"goal":[x_map,y_map]} overrides the Nav2 target (replanner polls
            # /manual/goal).
            goal = None
            try:
                n = int(self.headers.get('Content-Length', 0) or 0)
                if 0 < n <= 400:
                    doc = json.loads(self.rfile.read(n) or b'{}')
                    g = doc.get('goal') if isinstance(doc, dict) else None
                    if (isinstance(g, list) and len(g) == 2
                            and all(type(v) in (int, float) for v in g)):
                        goal = [float(g[0]), float(g[1])]
            except (ValueError, OSError):
                goal = None
            with lock:
                if goal is not None:
                    (bus / 'goal').write_text(json.dumps(goal))
                (bus/'auto').write_text('{}')
            return self.reply({})
        if self.path!='/drive' or self.headers.get('Content-Type')!='application/json':
            return self.send_error(403)
        try:
            n=int(self.headers.get('Content-Length',0))
            if not 0<n<=160:
                raise ValueError
            axes=json.loads(self.rfile.read(n))
            if not isinstance(axes,list) or len(axes)!=4 or not all(
                    type(x) in (int,float) and -1<=x<=1 for x in axes):
                raise ValueError
        except ValueError:
            return self.send_error(400)
        with lock:
            if any(axes) and not (fresh('state',.7) and fresh('frame.jpg',1)):
                return self.send_error(409)
            (bus/'pending').write_text(json.dumps([time.monotonic(),*axes]))
            (bus/'pending').replace(bus/'command')
        self.reply({})

    def do_GET(self):
        if self.headers.get('Host')!=host:
            return self.send_error(403)
        path,_,query=self.path.partition('?')
        if path=='/':
            html=Path('goal_preview.html').read_text().replace('</script>', '</script><script src="/live.js"></script>')
            html=html.replace("init().catch(()=>$('source').textContent='归档加载失败')",'')
            return self.reply(html.encode(),'text/html;charset=utf-8')
        if path=='/live.js':
            return self.reply(Path('manual_live.js').read_bytes(),'application/javascript;charset=utf-8')
        if path=='/state':
            s=json.loads((bus/'state').read_bytes()) if fresh('state',.7) else {}
            s.update(video=fresh('frame.jpg',1),run=folder.name.split('_')[-1])
            return self.reply(s)
        if path=='/frame.jpg' and fresh('frame.jpg',1):
            return self.reply((bus/'frame.jpg').read_bytes(),'image/jpeg')
        if path=='/map' and (folder/'detour.npz').exists():
            return self.reply(snapshot())
        if path=='/route' and (folder/'detour.npz').exists():
            try:
                with np.load(folder/'detour.npz') as f:
                    grid = {k: f[k] for k in f.files}
                if 'frame' in grid:
                    return self.reply(route(grid, query.split(',')))
                return self.reply(live_route(grid, query.split(',')))
            except ValueError:
                return self.send_error(400)
        self.send_error(404)


ThreadingHTTPServer(('127.0.0.1',18753),Web).serve_forever()
