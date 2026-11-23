#!/usr/bin/env python3
"""Local-only MJPEG viewer. No serial/actuator access or lens-control writes.

Run on Orange Pi, then forward its loopback port over SSH to the desktop.
"""
import argparse
import json
from pathlib import Path
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2

PAGE = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>香橙派 · 摄像头实时画面</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#101820;color:#eaf0f5;font-family:system-ui,sans-serif}
main{max-width:1200px;margin:auto;padding:24px}header{display:flex;justify-content:space-between;align-items:center;gap:16px}
h1{font-size:23px;margin:0 0 8px}p{color:#aebbc8;font-size:14px;line-height:1.6}button{background:#243747;color:#eaf0f5;border:1px solid #456177;border-radius:8px;padding:9px 14px;cursor:pointer}
.view{position:relative;overflow:hidden;background:#05090c;border:1px solid #304557;border-radius:12px;margin-top:18px;min-height:240px}
img{display:block;width:100%;height:auto}.guide{position:absolute;inset:0;pointer-events:none;display:none}
.guide:before{content:"";position:absolute;left:50%;top:0;bottom:0;border-left:1px dashed #ffc66d}
.guide:after{content:"";position:absolute;left:0;right:0;top:70%;border-top:1px dashed #ffc66d}
.note{position:absolute;left:12px;bottom:12px;background:#10202dbb;padding:8px 12px;border-radius:6px;font-size:13px}
#status{color:#88d5b1;font-size:14px}footer{display:flex;gap:18px;flex-wrap:wrap;margin-top:16px;font-size:13px;color:#aebbc8}
</style><main><header><div><h1>香橙派摄像头</h1><div id="status">正在连接实时画面…</div></div>
<button id="guideBtn">显示参考线</button></header>
<p>完整画面按比例显示，无软件裁剪。当前赛道为黑底白边，宽度45厘米。调整角度时，让画面下半部能看到两侧白色边线和中间黑色路面。</p>
<div class="view"><img id="feed" src="/stream.mjpg" alt="香橙派摄像头实时画面"><div class="guide" id="guide"></div>
<div class="note">仅摄像头预览 · 电机、舵机控制未启用</div></div>
<footer><span id="detail">等待相机数据</span><span>刷新或关闭窗口不会启动车辆</span></footer></main>
<script>
const feed=document.getElementById('feed'),status=document.getElementById('status'),guide=document.getElementById('guide');
document.getElementById('guideBtn').onclick=function(){let on=guide.style.display==='block';guide.style.display=on?'none':'block';this.textContent=on?'显示参考线':'隐藏参考线'};
let reconnecting=false;
feed.onerror=()=>{if(reconnecting)return;reconnecting=true;status.textContent='画面连接中断，正在重连…';setTimeout(()=>{feed.src='/stream.mjpg?t='+Date.now();reconnecting=false},1500)};
async function check(){try{const response=await fetch('/status',{cache:'no-store'});if(!response.ok)throw Error('status');const data=await response.json();
const fresh=data.frame_age_s!==null&&data.frame_age_s<2;
status.textContent=data.error?'相机异常：'+data.error:fresh?'实时画面已连接':'等待相机图像…';status.style.color=fresh?'#88d5b1':'#ffc66d';
document.getElementById('detail').textContent=data.width+' × '+data.height+' · '+data.fps.toFixed(1)+' 帧/秒 · 已采集 '+data.frames+' 帧';
}catch(e){status.textContent='无法连接香橙派，请检查 SSH 连接';status.style.color='#ffc66d'}setTimeout(check,1000)}check();
</script></html>"""

# Focus measurements are relative: compare the same scene/ROI under stable light.
PAGE = PAGE.replace('<button id="guideBtn">', '<button id="focusReset">重置清晰度峰值</button><button id="guideBtn">')
PAGE = PAGE.replace('<p>完整画面', '<p>调焦：缓慢旋转镜头调焦环，观察边线过渡是否锐利；读数只适合同一位置和光照下比较，不能单独判定合格。拖动画面可选择边线区域。<br>完整画面')
PAGE = PAGE.replace('<footer>', '<p>所选区域放大（包含插值，原图仍以主画面为准）：</p><img id="focusCrop" src="/focus.jpg" style="max-width:640px;border:1px solid #456177"><div id="focusDetail"></div><footer>')
PAGE = PAGE.replace("let reconnecting=false;", """
let selection=null;
feed.style.cursor='crosshair';feed.style.userSelect='none';feed.ondragstart=()=>false;
function imagePoint(e){const r=feed.getBoundingClientRect();return [(e.clientX-r.left)/r.width,(e.clientY-r.top)/r.height]}
feed.onmousedown=e=>{selection=imagePoint(e)};
feed.onmouseup=async e=>{if(!selection)return;const end=imagePoint(e);const roi=[Math.min(selection[0],end[0]),Math.min(selection[1],end[1]),Math.abs(end[0]-selection[0]),Math.abs(end[1]-selection[1])];selection=null;if(roi[2]<0.03||roi[3]<0.03)return;await fetch('/focus/roi',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({roi})})};
document.getElementById('focusReset').onclick=()=>fetch('/focus/reset',{method:'POST',body:'{}'});
setInterval(()=>{document.getElementById('focusCrop').src='/focus.jpg?t='+Date.now()},700);
let reconnecting=false;
""")
PAGE = PAGE.replace("const fresh=data.frame_age_s", """
document.getElementById('focusDetail').textContent='清晰度 '+data.focus.toFixed(2)+' · 同一区域峰值 '+data.focus_peak.toFixed(2)+' · 区域 '+data.roi.map(v=>v.toFixed(2)).join(', ');
const fresh=data.frame_age_s""")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="auto")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--rotate180", action="store_true", help="Rotate captured images 180 degrees")
    args = parser.parse_args()
    if args.device == "auto":
        devices = list(Path("/dev/v4l/by-id").glob("*video-index0"))
        if len(devices) != 1:
            parser.error("Set --device when there is not exactly one USB camera")
        args.device = str(devices[0])
    capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not capture.isOpened():
        raise RuntimeError("Cannot open camera: " + args.device)
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    capture.set(cv2.CAP_PROP_FPS, 30)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    # Preserve exposure, white balance, focus, pan, tilt and zoom controls.
    condition = threading.Condition()
    stop = threading.Event()
    state = {"jpeg": None, "frames": 0, "width": 0, "height": 0,
             "last_frame": None, "fps": 0.0, "error": "",
             "focus_jpeg": None, "raw": None,
             "roi": [0.08, 0.3, 0.84, 0.65], "focus": 0.0, "focus_peak": 0.0}

    def produce():
        start = time.monotonic()
        try:
            while not stop.is_set():
                cycle = time.monotonic()
                ok, frame = capture.read()
                if not ok or frame is None:
                    with condition:
                        state["error"] = "读图失败，请检查 USB 摄像头"
                        condition.notify_all()
                    break
                if args.rotate180:
                    frame = cv2.rotate(frame, cv2.ROTATE_180)
                with condition:
                    roi = list(state["roi"])
                height, width = frame.shape[:2]
                x, y, rw, rh = roi
                crop = frame[int(y*height):max(int((y+rh)*height), int(y*height)+1),
                             int(x*width):max(int((x+rw)*width), int(x*width)+1)]
                gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
                focus = float(cv2.Laplacian(gray, cv2.CV_64F).var())
                enlarged = cv2.resize(crop, (640, max(1, int(640*crop.shape[0]/crop.shape[1]))))
                _, focus_jpeg = cv2.imencode(".jpg", enlarged, [cv2.IMWRITE_JPEG_QUALITY, 92])
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
                if not ok:
                    raise RuntimeError("JPEG encoding failed")
                with condition:
                    state.update(jpeg=jpeg.tobytes(), frames=state["frames"] + 1,
                                 width=frame.shape[1], height=frame.shape[0],
                                 last_frame=time.monotonic(), error="")
                    state.update(raw=frame.copy(), focus=focus,
                                 focus_jpeg=focus_jpeg.tobytes())
                    if roi == state["roi"]:
                        state["focus_peak"] = max(focus, state["focus_peak"])
                    state["fps"] = state["frames"] / max(0.001, time.monotonic() - start)
                    condition.notify_all()
                stop.wait(max(0, 1 / 15 - (time.monotonic() - cycle)))
        except Exception as error:
            with condition:
                state["error"] = str(error)
                condition.notify_all()
        finally:
            capture.release()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_POST(self):
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length < 0 or length > 4096:
                    raise ValueError("Invalid request size")
                data = json.loads(self.rfile.read(length) or b"{}")
                with condition:
                    if self.path == "/focus/roi":
                        roi = [float(v) for v in data["roi"]]
                        if len(roi) != 4 or not all(0 <= v <= 1 for v in roi) or min(roi[2:]) < .03 or roi[0]+roi[2] > 1 or roi[1]+roi[3] > 1:
                            raise ValueError("ROI must fit inside the image")
                        state["roi"] = roi
                    elif self.path != "/focus/reset":
                        self.send_error(404)
                        return
                    state["focus_peak"] = 0.0
                self.send_response(200)
                self.send_header("Content-Length", "2")
                self.end_headers()
                self.wfile.write(b"{}")
            except (ValueError, KeyError, TypeError):
                self.send_error(400, "Invalid focus request")

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                try:
                    while not stop.is_set():
                        with condition:
                            condition.wait_for(lambda: state["frames"] != last or stop.is_set(), timeout=2)
                            if state["frames"] == last or state["jpeg"] is None:
                                continue
                            jpeg, last = state["jpeg"], state["frames"]
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                                         str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                return
            if path == "/status":
                with condition:
                    data = {key: value for key, value in state.items() if key not in ("jpeg", "last_frame", "focus_jpeg", "raw")}
                    data["frame_age_s"] = None if state["last_frame"] is None else time.monotonic() - state["last_frame"]
                content, kind = json.dumps(data, ensure_ascii=False).encode(), "application/json; charset=utf-8"
            elif path in ("/snapshot.jpg", "/focus.jpg"):
                with condition:
                    content = state["jpeg" if path == "/snapshot.jpg" else "focus_jpeg"]
                if content is None:
                    self.send_error(503, "Waiting for camera")
                    return
                kind = "image/jpeg"
            elif path == "/":
                content, kind = PAGE.encode(), "text/html; charset=utf-8"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.timeout = 0.5
    worker = threading.Thread(target=produce, daemon=True)
    worker.start()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    print(f"Camera viewer: http://127.0.0.1:{args.port} device={args.device}", flush=True)
    try:
        while not stop.is_set():
            server.handle_request()
    finally:
        stop.set()
        with condition:
            condition.notify_all()
        server.server_close()
        worker.join(timeout=2)


if __name__ == "__main__":
    main()
