import json
import os
from pathlib import Path
import sys
from threading import Thread
from time import monotonic, time
from urllib.error import HTTPError
from urllib.request import urlopen

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from live_demo_web import Preview, ThreadingHTTPServer, make_handler


def test_loopback_routes_and_stale_preview(tmp_path):
    status = tmp_path/'status.json'
    preview, right = Preview(), Preview()
    with ThreadingHTTPServer(('127.0.0.1',0),make_handler(status,preview,right)) as server:
        base = f'http://127.0.0.1:{server.server_port}'
        worker = Thread(target=server.serve_forever)
        worker.start()
        try:
            with urlopen(base+'/',timeout=2) as page:
                html = page.read().decode()
                assert '水下机器人' in html and '已知地图绕管 · 真值控制对照' in html
                assert '在线规划跟踪' in html and 'pipe_actual' in html
                assert '二维俯视投影' in html and 'query_path' in html and '三维规划地图' in html
                assert '墙钟频率' in html and 'gyro_rad_s' in html and 'bin_count' in html
                assert '停更，实时状态已清空' in html and 'hold_error' in html and '查询起点' in html
                assert 'const rightPreview = true;' in html
                assert page.headers['X-Content-Type-Options']=='nosniff'
            with pytest.raises(HTTPError) as missing:
                urlopen(base+'/status.json',timeout=2)
            assert missing.value.code==503
            status.write_text('{"hold":{"state":"stale"}}')
            with urlopen(base+'/status.json',timeout=2) as response:
                assert json.load(response)['hold']['state']=='stale'
            os.utime(status,(time()-4,time()-4))
            with pytest.raises(HTTPError) as stale_status:
                urlopen(base+'/status.json',timeout=2)
            assert stale_status.value.code==503 and json.load(stale_status.value)['state']=='stale_snapshot'
            with pytest.raises(HTTPError) as forbidden:
                urlopen(base+'/../status.json',timeout=2)
            assert forbidden.value.code==404
            preview.frame = (monotonic(),b'test')
            right.frame = (monotonic(),b'right')
            with urlopen(base+'/left.jpg?t=1',timeout=2) as frame:
                assert frame.read()==b'test' and frame.headers['Content-Type']=='image/jpeg'
            with urlopen(base+'/right.jpg?t=1',timeout=2) as frame:
                assert frame.read()==b'right'
            preview.frame = (monotonic()-4,b'test')
            with pytest.raises(HTTPError) as stale:
                urlopen(base+'/left.jpg',timeout=2)
            assert stale.value.code==503
            with urlopen(base+'/right.jpg',timeout=2) as frame:
                assert frame.read()==b'right'
        finally:
            server.shutdown()
            worker.join(timeout=2)
