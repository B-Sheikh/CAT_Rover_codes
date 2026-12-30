"""Loopback-only operator dashboard. Open through an SSH local port forward."""
import json
import queue
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, parse_qs


class Dashboard:
    def __init__(self, port=8080, *, page_name='dashboard.html', input_handler=None, image_provider=None):
        self.commands=queue.Queue(maxsize=16)
        self.status={'state':'STARTING'}
        self.lock=threading.Lock()
        self.image_provider=image_provider
        self.lidar_wanted=None  # called when the page shows live LiDAR values with the camera
        token=secrets.token_urlsafe(32)
        server_id=secrets.token_hex(8)
        page=(Path(__file__).with_name(page_name).read_text(encoding='utf-8')
              .replace('__TOKEN__',token).replace('__SERVER_ID__',server_id))
        owner=self
        class Handler(BaseHTTPRequestHandler):
            def setup(self):
                super().setup();self.connection.settimeout(2)
            def host_ok(self):
                return self.headers.get('Host','').split(':')[0] in ('127.0.0.1','localhost')
            def log_message(self,*args): pass
            def reply(self,code,data,kind='application/json'):
                self.send_response(code);self.send_header('Content-Type',kind)
                self.send_header('Cache-Control','no-store')
                self.send_header('X-Frame-Options','DENY')
                self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
            def do_GET(self):
                if not self.host_ok():self.reply(403,b'{}');return
                if self.path=='/':self.reply(200,page.encode(),'text/html; charset=utf-8')
                elif urlsplit(self.path).path=='/status':
                    with owner.lock:
                        snapshot=dict(owner.status, server_time=time.monotonic(), server_id=server_id)
                    requested=parse_qs(urlsplit(self.path).query).get('map_version',[''])[0]
                    autonomy=snapshot.get('autonomy')
                    if requested and autonomy and requested==autonomy.get('map_version'):
                        snapshot['autonomy']=dict(autonomy)
                        snapshot['autonomy'].pop('map',None)
                    # Encoding a 240x240 display must not block control publication.
                    self.reply(200,json.dumps(snapshot).encode())
                elif urlsplit(self.path).path=='/camera.jpg' and owner.image_provider is not None:
                    if self.headers.get('X-Rover-Token')!=token:
                        self.reply(403,b'{}');return
                    if owner.lidar_wanted and 'lidar=1' in urlsplit(self.path).query:owner.lidar_wanted()
                    image=owner.image_provider()
                    if image is None:self.reply(503,b'{}')
                    else:self.reply(200,image,'image/jpeg')
                else:self.reply(404,b'{}')
            def do_POST(self):
                # Token is unavailable to cross-origin pages; never enable CORS.
                if not self.host_ok() or self.headers.get('X-Rover-Token')!=token:
                    self.reply(403,b'{}');return
                if self.path=='/input' and input_handler is not None:
                    try:
                        length=int(self.headers.get('Content-Length','0'))
                        if not 0 < length <= 4096:
                            raise ValueError('Invalid input size')
                        data = json.loads(self.rfile.read(length))
                        if length > 512 and (not isinstance(data, dict) or data.get('op') not in ('camera_start', 'camera_calibrate')):
                            raise ValueError('Invalid input size')
                        input_handler(data)
                    except (ValueError,TypeError,KeyError) as exc:
                        self.reply(400,json.dumps({'error':str(exc)}).encode());return
                    self.reply(200,b'{}');return
                if self.path!='/command' or input_handler is not None:self.reply(404,b'{}');return
                try:
                    length=int(self.headers.get('Content-Length','0'))
                    if not 0<length<=100:raise ValueError()
                    action=json.loads(self.rfile.read(length))['action']
                    if action not in ('stop','manual','auto','continue','reset'):raise ValueError()
                    owner.commands.put_nowait(action)
                except (ValueError,KeyError,TypeError,queue.Full):
                    self.reply(400,b'{}');return
                self.reply(202,b'{"queued":true}')
        self.server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
        self.server.daemon_threads=True
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
    def publish(self,status):
        with self.lock:self.status=status
    def poll(self):
        try:return self.commands.get_nowait()
        except queue.Empty:return None
    def close(self):
        self.server.shutdown();self.server.server_close();self.thread.join(timeout=1)
