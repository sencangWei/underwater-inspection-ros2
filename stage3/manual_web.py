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
unknown_state = folder/'unknown_state.json'


GOAL_CLEARANCE_M = 0.60   # Nav2 lethal radius (robot_radius 0.55) plus margin


def live_route(grid, parts):
    """Straight-line preview on the live ProbabilityMap grid (stage3_map)."""
    x, y, d = (float(v) for v in parts)
    step = float(grid['resolution'])
    origin = np.asarray(grid['origin'], dtype=float)
    state = np.asarray(grid['state'])
    body = np.asarray(grid['body'], dtype=float)
    nx, ny, nz = state.shape
    k = int(np.floor((-d - origin[2]) / step))

    def slice_state(px, py):
        ix = int((px - origin[0]) // step)
        iy = int((py - origin[1]) // step)
        if not (0 <= ix < nx and 0 <= iy < ny):
            return None
        return int(state[ix, iy, k]) if 0 <= k < nz else -1

    nav = grid.get('nav')
    nav_origin = grid.get('nav_origin')
    nav_res = float(grid['nav_res']) if 'nav_res' in grid else 0.0

    def nav_blocked(px, py):
        if nav is None:
            return False
        ix = int((px - nav_origin[0]) // nav_res)
        iy = int((py - nav_origin[1]) // nav_res)
        if not (0 <= iy < nav.shape[0] and 0 <= ix < nav.shape[1]):
            return True
        return bool(nav[iy, ix])

    def nav_clear(px, py):
        if nav is None:
            return True
        rc = int(np.ceil(GOAL_CLEARANCE_M / nav_res))
        ix = int((px - nav_origin[0]) // nav_res)
        iy = int((py - nav_origin[1]) // nav_res)
        if not (rc <= ix < nav.shape[1] - rc and rc <= iy < nav.shape[0] - rc):
            return False
        yy, xx = np.mgrid[-rc:rc + 1, -rc:rc + 1]
        win = nav[iy - rc:iy + rc + 1, ix - rc:ix + rc + 1]
        return not bool(np.any(win[(xx * nav_res) ** 2 + (yy * nav_res) ** 2
                                   <= GOAL_CLEARANCE_M ** 2]))

    inside = (origin[0] <= x < origin[0] + nx * step
              and origin[1] <= y < origin[1] + ny * step
              and 0 <= k < nz and d > 0)
    target = [x, y, -d]
    start = [float(body[0]), float(body[1]), -d]
    cell = slice_state(x, y) if inside else None
    target_bad = (not inside or cell == 1 or nav_blocked(x, y) or not nav_clear(x, y))
    blocked = [False, target_bad]
    path = []
    length = None
    if not target_bad:
        dist = float(np.hypot(x - body[0], y - body[1]))
        n = max(2, int(dist / (step * 0.5)) + 1)
        pts = [[body[0] + (x - body[0]) * i / n, body[1] + (y - body[1]) * i / n, -d]
               for i in range(n + 1)]
        # The robot's own cell is often still unknown; ignore the 0.25 m around it.
        samples = [pt for pt in pts if np.hypot(pt[0] - body[0], pt[1] - body[1]) >= 0.25]
        cells = [slice_state(pt[0], pt[1]) for pt in samples]
        if not any(c == 1 or nav_blocked(pt[0], pt[1]) for c, pt in zip(cells, samples)):
            path = pts
            length = dist
            strict = all(c == 0 and nav_clear(pt[0], pt[1])
                         for c, pt in zip(cells, samples))
        else:
            strict = False
    else:
        strict = False
    return dict(path=path, endpoints=[start, target], strict_path=bool(path and strict),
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
        out = dict(body=body,front=f['front'].tolist(),origin=origin.tolist(),
                   limit=(origin+step*np.array(grid.shape)).tolist(),step=step,
                   shape=grid.shape,track=track[-500:],stamp=str(f['stamp']),
                   data=base64.b64encode(grid.tobytes()).decode())
        if 'plan' in f:
            out['plan'] = f['plan'].tolist()
        if 'goal' in f:
            out['goal'] = f['goal'].tolist()
        return out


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
            if unknown_state.exists():
                if goal is None or not np.hypot(*goal) <= 8.0:
                    return self.send_error(400)
                if time.time() - unknown_state.stat().st_mtime > 2.0:
                    return self.send_error(409)
                with lock:
                    pending = bus / 'pending'
                    pending.write_text(json.dumps(goal))
                    pending.replace(bus / 'goal')
                return self.reply({'goal': goal})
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
        if path=='/unknown' and unknown_state.exists():
            return self.reply(unknown_state.read_bytes())
        if path=='/' and unknown_state.exists():
            return self.reply(Path('unknown_goal.html').read_bytes(),'text/html;charset=utf-8')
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
