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
    def __init__(self, port=8080, *, page_name='dashboard.html', input_handler=None,
                 allowed_commands=None, image_provider=None):
        self.commands=queue.Queue(maxsize=16)
        self.command_lock=threading.Lock()
        self.allowed_commands=frozenset(allowed_commands or ('stop','manual','auto','continue','reset'))
        self.status={'state':'STARTING'}
        self.image_provider=image_provider
        self.lock=threading.Lock()
        token=secrets.token_urlsafe(32)
        page=Path(__file__).with_name(page_name).read_text(encoding='utf-8').replace('__TOKEN__',token)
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
                if urlsplit(self.path).path=='/camera.jpg':
                    if self.headers.get('X-Rover-Token')!=token or owner.image_provider is None:
                        self.reply(403,b'{}');return
                    try:image=owner.image_provider()
                    except Exception:image=None
                    if not image:self.reply(503,b'{}');return
                    self.reply(200,image,'image/jpeg');return
                if self.path=='/':self.reply(200,page.encode(),'text/html; charset=utf-8')
                elif urlsplit(self.path).path=='/status':
                    with owner.lock:
                        snapshot=dict(owner.status, server_time=time.monotonic())
                    requested=parse_qs(urlsplit(self.path).query).get('map_version',[''])[0]
                    autonomy=snapshot.get('autonomy')
                    if requested and autonomy and requested==autonomy.get('map_version'):
                        snapshot['autonomy']=dict(autonomy)
                        snapshot['autonomy'].pop('map',None)
                    # Encoding a 240x240 display must not block control publication.
                    self.reply(200,json.dumps(snapshot).encode())
                else:self.reply(404,b'{}')
            def do_POST(self):
                # Token is unavailable to cross-origin pages; never enable CORS.
                if not self.host_ok() or self.headers.get('X-Rover-Token')!=token:
                    self.reply(403,b'{}');return
                if self.path=='/input' and input_handler is not None:
                    try:
                        length=int(self.headers.get('Content-Length','0'))
                        if not 0<length<=512:raise ValueError('Invalid input size')
                        input_handler(json.loads(self.rfile.read(length)))
                    except (ValueError,TypeError,KeyError) as exc:
                        self.reply(400,json.dumps({'error':str(exc)}).encode());return
                    self.reply(200,b'{}');return
                if self.path!='/command' or input_handler is not None:self.reply(404,b'{}');return
                try:
                    length=int(self.headers.get('Content-Length','0'))
                    if not 0<length<=100:raise ValueError()
                    action=json.loads(self.rfile.read(length))['action']
                    if not owner.enqueue_command(action):raise ValueError()
                except (ValueError,KeyError,TypeError):
                    self.reply(400,b'{}');return
                self.reply(202,b'{"queued":true}')
        self.server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
        self.server.daemon_threads=True
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
    def publish(self,status):
        with self.lock:self.status=status
    def enqueue_command(self,action):
        if not isinstance(action,str) or action not in self.allowed_commands:return False
        with self.command_lock:
            # Stop must remain available even if repeated Start clicks filled
            # the bounded queue. Discard pending actions atomically first.
            if action=='stop':
                while True:
                    try:self.commands.get_nowait()
                    except queue.Empty:break
            try:self.commands.put_nowait(action);return True
            except queue.Full:return False
    def poll(self):
        with self.command_lock:
            try:return self.commands.get_nowait()
            except queue.Empty:return None
    def close(self):
        self.server.shutdown();self.server.server_close();self.thread.join(timeout=1)
