#!/usr/bin/env python3
"""Camera preview and manual snapshots only. No serial, GPIO or actuators."""
import argparse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import secrets
import shutil
import signal
import threading
import time
from urllib.parse import urlsplit

PAGE = r'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>智能车手动存图</title><style>
*{box-sizing:border-box}body{margin:0;background:#101923;color:#ecf2f8;font:16px system-ui,"Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:20px}header,.controls,.stats{display:flex;gap:14px;align-items:center;flex-wrap:wrap}h1{font-size:25px;margin:0}p{color:#bac8d8;line-height:1.7}button,select{font:inherit;background:#24384e;color:white;border:1px solid #52677f;border-radius:8px;padding:10px 14px}button{cursor:pointer}button:disabled{opacity:.55;cursor:wait}#save{background:#246446;font-weight:700;padding:14px 25px;font-size:20px}#status{color:#99e5bc}.stats span{background:#1a293b;padding:10px 14px;border-radius:8px}.view{background:#04080d;border:1px solid #42526a;margin:16px 0;border-radius:10px;overflow:hidden}img{display:block;width:100%;height:auto;min-height:200px}img:focus{outline:2px solid #99e5bc;outline-offset:-3px}#message{min-height:30px;font-weight:600;color:#99e5bc}#error{color:#ffb1a5}#path,#filename{overflow-wrap:anywhere;font-size:14px}kbd{background:#24384e;padding:2px 8px;border-radius:4px}
</style><main><header><h1>智能车手动存图</h1><span id="status">摄像头连接中…</span></header>
<p>到位置后点击“保存一张”，或先点击画面再按 <kbd>空格</kbd>。每按一次保存一张；长按不会连续保存。预览不会自动存图，也不会录像。</p>
<div class="controls"><label>路线 <select id="route"><option value="route1">第1圈：施工支路</option><option value="route2">第2圈：中间停车场</option><option value="route3">第3圈：外环</option><option value="stationary">原地专项</option></select></label>
<label>场景 <select id="tag"><option value="baseline">道路与沿途目标</option><option value="construction">施工牌与锥桶</option><option value="parking">停车场与车位</option><option value="signals">停车/直行牌</option><option value="direction">蓝色左右牌</option><option value="speed">限速/解除牌</option><option value="pedestrian">塑料行人</option><option value="gate_closed">道闸落杆</option><option value="gate_partial">道闸半开</option><option value="gate_open">道闸全开</option><option value="background">背景素材</option></select></label>
<button id="save" type="button" disabled>保存一张（空格）</button></div>
<p id="message" role="status" aria-live="polite">等待你按键存图</p><div class="stats"><span id="images">已存 0 张</span><span id="detail">预览准备中</span><span id="disk">磁盘检查中</span></div>
<div class="view"><img id="feed" src="/stream.mjpg" tabindex="0" alt="车载摄像头实时预览，点击画面后可按空格保存一张"></div>
<div id="error" role="alert"></div><p id="filename"></p><p id="path"></p></main>
<script>
const $=id=>document.getElementById(id);const captureToken='__CAPTURE_TOKEN__';let busy=false,ready=false;
async function saveOne(){
 if(busy||!ready)return;busy=true;$('save').disabled=true;$('message').textContent='正在保存这一张…';
 try{
  const r=await fetch('/save',{method:'POST',headers:{'Content-Type':'application/json','X-Capture-Token':captureToken},body:JSON.stringify({route:$('route').value,tag:$('tag').value,request_id:crypto.randomUUID()})});
  const s=await r.json();if(!r.ok)throw Error(s.error||r.status);
  $('images').textContent='已存 '+s.images+' 张';$('message').textContent='已保存第 '+s.images+' 张';$('filename').textContent='刚刚保存：'+s.filename;
 }catch(e){$('message').textContent='保存未确认：'+e.message+'。请检查已存张数后再操作。'}
 finally{busy=false;$('save').disabled=!ready;}
}
$('save').addEventListener('click',saveOne);
document.addEventListener('keydown',e=>{
 if(e.code!=='Space'||e.ctrlKey||e.metaKey||e.altKey)return;
 if(e.target.isContentEditable||['INPUT','SELECT','TEXTAREA'].includes(e.target.tagName))return;
 e.preventDefault();if(!e.repeat)saveOne();
});
$('feed').addEventListener('click',()=>$('feed').focus());
let reconnecting=false;$('feed').onerror=()=>{if(reconnecting)return;reconnecting=true;setTimeout(()=>{$('feed').src='/stream.mjpg?t='+Date.now();reconnecting=false},1500)};
async function status(){
 try{
  const r=await fetch('/status',{cache:'no-store'});if(!r.ok)throw Error(r.status);const s=await r.json();
  ready=s.ready;$('status').textContent=ready?'仅预览 · 等待手动存图':'摄像头暂不可用';$('images').textContent='已存 '+s.images+' 张';
  $('detail').textContent=s.width+' × '+s.height+' · '+s.fps.toFixed(1)+' 帧/秒';$('disk').textContent='剩余 '+s.free_gb.toFixed(2)+' GB';
  $('path').textContent='按键后的保存位置：'+s.session_dir;$('error').textContent=s.error||'';
 }catch(e){ready=false;$('status').textContent='服务连接中断';$('error').textContent='请检查香橙派连接，恢复后再按键。';}
 $('save').disabled=busy||!ready;setTimeout(status,800);
}status();
</script></html>'''


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def safe_token(value):
    if not isinstance(value, str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,64}', value):
        raise ValueError('路线、场景或请求编号格式错误')
    return value


class ManualCapture:
    def __init__(self, args):
        self.args = args
        self.root = Path(args.output).expanduser().resolve(strict=True)
        self.session = self.root / safe_token(args.session)
        if self.session.exists():
            raise ValueError('请使用一个新的批次名称')
        self.lock = threading.RLock()
        self.condition = threading.Condition(self.lock)
        self.save_lock = threading.Lock()
        self.shutdown = threading.Event()
        self.token = secrets.token_hex(24)
        self.jpeg = None
        self.frame_time = None
        self.frame_utc = None
        self.saved_requests = {}
        self.state = dict(mode='manual', auto_save=False, recording=False,
                          images=0, videos=0, width=0, height=0, fps=0.0,
                          captured=0, error='', last_saved=None)

    def free_gb(self):
        return shutil.disk_usage(self.root).free / 1024 ** 3

    def snapshot(self):
        with self.lock:
            age = None if self.frame_time is None else time.monotonic() - self.frame_time
            return dict(self.state, ready=bool(self.jpeg and age is not None and age < 2
                                               and not self.state['error'] and not self.shutdown.is_set()),
                        frame_age_s=age, free_gb=self.free_gb(), session_dir=str(self.session))

    def save_one(self, route, tag, request_id):
        """The only entry point that writes a camera image to storage."""
        route, tag, request_id = map(safe_token, (route, tag, request_id))
        with self.save_lock:
            if request_id in self.saved_requests:
                return self.saved_requests[request_id]
            with self.lock:
                if (self.jpeg is None or self.frame_time is None or
                        time.monotonic() - self.frame_time >= 2 or
                        self.state['error'] or self.shutdown.is_set()):
                    raise ValueError('当前没有新鲜画面，请等待摄像头恢复后再按键')
                jpeg, frame_utc = self.jpeg, self.frame_utc
                source_frame = self.state['captured']
                width, height = self.state['width'], self.state['height']
                number = self.state['images'] + 1
            if self.free_gb() < self.args.min_free_gb:
                raise ValueError('磁盘空间不足，请先整理已有数据')
            folder = self.session / route / tag
            folder.mkdir(parents=True, exist_ok=True)
            filename = f'{number:06d}_{datetime.now(timezone.utc):%Y%m%dT%H%M%S_%fZ}.jpg'
            image_path = folder / filename
            metadata = dict(number=number, filename=str(image_path.relative_to(self.session)),
                            route=route, tag=tag, source_frame=source_frame,
                            captured_utc=frame_utc, saved_utc=utc_now(), width=width,
                            height=height, rotate180=self.args.rotate180,
                            request_id=request_id, mode='manual', label_status='unlabeled')
            try:
                with image_path.open('xb') as image_file:
                    image_file.write(jpeg)
                    image_file.flush()
                    os.fsync(image_file.fileno())
                with (self.session / 'captures.jsonl').open('a', encoding='utf-8') as log:
                    log.write(json.dumps(metadata, ensure_ascii=False) + '\n')
                    log.flush()
                    os.fsync(log.fileno())
            except OSError:
                image_path.unlink(missing_ok=True)
                raise
            with self.lock:
                self.state.update(images=number, last_saved=metadata)
            result = dict(images=number, filename=str(image_path), source_frame=source_frame)
            self.saved_requests[request_id] = result
            return result

    def capture_loop(self, camera):
        """Preview frames stay in memory. This loop never calls save_one."""
        import cv2
        started, count = time.monotonic(), 0
        try:
            while not self.shutdown.is_set():
                cycle = time.monotonic()
                ok, frame = camera.read()
                stamp = time.monotonic()
                if not ok or frame is None:
                    raise RuntimeError('摄像头读取失败，请检查连接')
                if self.args.rotate180:
                    frame = cv2.rotate(frame, cv2.ROTATE_180)
                ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if not ok:
                    raise RuntimeError('摄像头画面编码失败')
                count += 1
                with self.condition:
                    self.jpeg, self.frame_time, self.frame_utc = encoded.tobytes(), stamp, utc_now()
                    self.state.update(width=frame.shape[1], height=frame.shape[0], captured=count,
                                      fps=count / max(.001, stamp - started))
                    self.condition.notify_all()
                self.shutdown.wait(max(0, 1 / self.args.fps - (time.monotonic() - cycle)))
        except Exception as error:
            with self.condition:
                self.state['error'] = str(error)
                self.condition.notify_all()
        finally:
            camera.release()


def handler_for(capture):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, body, kind='application/json; charset=utf-8', code=200):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == '/':
                return self.send(PAGE.replace('__CAPTURE_TOKEN__', capture.token).encode(), 'text/html; charset=utf-8')
            if path == '/status':
                return self.send(json.dumps(capture.snapshot(), ensure_ascii=False).encode())
            if path != '/stream.mjpg':
                return self.send(b'Not found', 'text/plain', 404)
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            last = -1
            try:
                while not capture.shutdown.is_set():
                    with capture.condition:
                        capture.condition.wait_for(lambda: capture.state['captured'] != last or capture.shutdown.is_set(), timeout=2)
                        if capture.jpeg is None or capture.state['captured'] == last:
                            continue
                        jpeg, last = capture.jpeg, capture.state['captured']
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def do_POST(self):
            if urlsplit(self.path).path != '/save':
                return self.send(b'Not found', 'text/plain', 404)
            origin = self.headers.get('Origin', '')
            if ((origin and urlsplit(origin).netloc != self.headers.get('Host')) or
                    self.headers.get('X-Capture-Token') != capture.token):
                return self.send(b'{"error":"Forbidden request"}', code=403)
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 2048:
                    raise ValueError('请求长度错误')
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise ValueError('请求格式错误')
                result = capture.save_one(data.get('route', 'route1'), data.get('tag', 'baseline'), data.get('request_id'))
                self.send(json.dumps(result, ensure_ascii=False).encode())
            except (ValueError, TypeError) as error:
                self.send(json.dumps({'error': str(error)}, ensure_ascii=False).encode(), code=400)
            except OSError as error:
                self.send(json.dumps({'error': '写入失败：' + str(error)}, ensure_ascii=False).encode(), code=500)
    return Handler


def main():
    import cv2
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', default='auto')
    parser.add_argument('--output', default='/home/orangepi/dataset_capture')
    parser.add_argument('--session', required=True)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=15)
    parser.add_argument('--rotate180', action='store_true')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--min-free-gb', type=float, default=1)
    args = parser.parse_args()
    if not (1 <= args.fps <= 30 and args.width > 0 and args.height > 0 and args.min_free_gb >= .5):
        parser.error('Invalid frame rate, dimensions or free-space limit')
    if args.device == 'auto':
        devices = list(Path('/dev/v4l/by-id').glob('*video-index0'))
        if len(devices) != 1:
            parser.error('Need one USB camera or an explicit --device')
        args.device = str(devices[0])
    capture = ManualCapture(args)
    camera = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not camera.isOpened():
        raise RuntimeError('Camera could not open: ' + args.device)
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    camera.set(cv2.CAP_PROP_FPS, 30)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), handler_for(capture))
    except OSError:
        camera.release()
        raise
    server.daemon_threads = True
    server.timeout = .5
    producer = threading.Thread(target=capture.capture_loop, args=(camera,), daemon=True)
    producer.start()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: capture.shutdown.set())
    print(json.dumps({'url': f'http://127.0.0.1:{args.port}/', 'mode': 'manual',
                      'session_dir': str(capture.session), 'actuator_access': False}), flush=True)
    try:
        while not capture.shutdown.is_set():
            server.handle_request()
    finally:
        capture.shutdown.set()
        with capture.condition:
            capture.condition.notify_all()
        server.server_close()
        producer.join(timeout=3)


if __name__ == '__main__':
    main()
