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
            # /manual/auto exists (live_opti_acoustic_manual).
            with lock:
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
                    return self.reply(route(dict(f),query.split(',')))
            except ValueError:
                return self.send_error(400)
        self.send_error(404)


ThreadingHTTPServer(('127.0.0.1',18753),Web).serve_forever()
