#!/usr/bin/env python3
"""A browser viewer for checking HDZero reception with kp_live on this machine.

  python3 tools/viewer/viewer.py            then open http://127.0.0.1:8790/

It starts kp_live for the chosen channel, shows its picture (through ffmpeg as MJPEG), its once-a-second status,
and the spectrum of the watched samples (kp_live with KP_SPECTRUM=1). Standard library only.
"""
import json
import os
import re
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BIN = ROOT / "build" / "desktop"
HERE = Path(__file__).resolve().parent
PORT = 8790

FORMATS = {"540p60": (720, 540), "720p60": (960, 720), "540p90": (720, 540), "legacy": (960, 720)}


def find_adapter():
    """The 8812BU in the USB tree: bus, port path, and whether it is on SuperSpeed now.

    IOKit's "Device Speed" is 2 at high speed and 3 at SuperSpeed. ("USBSpeed" is one more: 3 and 4. Reading it as
    ">= 3 is SuperSpeed" took an adapter that had fallen back to USB 2 for one on USB 3.)"""
    out = subprocess.run(["ioreg", "-r", "-c", "IOUSBHostDevice", "-n", "802.11ac NIC", "-l", "-w0"],
                         capture_output=True, text=True).stdout
    loc = re.search(r'"locationID" = (\d+)', out)
    speed = re.search(r'"Device Speed" = (\d+)', out)
    if not loc or not speed:
        return None
    h = "%08x" % int(loc[1])
    return {"bus": int(h[0:2], 16), "port": ".".join(c for c in h[2:] if c != "0"), "usb3": int(speed[1]) >= 3, "loc": h}


class Session:
    def __init__(self):
        self.lock = threading.Lock()
        self.kp = None
        self.ff = None
        self.status = None
        self.spectrum = None
        self.spec_seq = 0
        self.logs = deque(maxlen=60)
        self.frame = None
        self.frame_seq = 0
        self.frame_cv = threading.Condition()
        self.phase = "idle"
        self.error = ""
        self.req = {}
        self.t_start = 0.0
        self.t_stream = 0.0
        self.centred = False
        self.no_band = 0.0
        self.gen = 0

    def log(self, line):
        with self.lock:
            self.logs.append(time.strftime("%H:%M:%S ") + line)

    def stop(self):
        with self.lock:
            self.gen += 1
            kp, ff = self.kp, self.ff
            self.kp = self.ff = None
            self.phase = "idle"
        for p in (kp, ff):
            if p and p.poll() is None:
                p.terminate()
        for p in (kp, ff):
            if p:
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()

    def start(self, mhz, fmt, antennas, gain):
        self.stop()
        with self.lock:
            self.status = self.spectrum = None
            self.error = ""
            self.logs.clear()
            self.req = {"mhz": mhz, "format": fmt, "antennas": antennas, "gain": gain}
            self.phase = "usb"
            self.t_start = time.time()
            self.t_stream = 0.0
            self.centred = False
            gen = self.gen
        threading.Thread(target=self._run, args=(gen, mhz, fmt, antennas, gain), daemon=True).start()

    def _fail(self, gen, msg):
        with self.lock:
            if gen == self.gen:
                self.phase, self.error = "error", msg
        self.log(msg)

    def _run(self, gen, mhz, fmt, antennas, gain):
        a = find_adapter()
        if not a:
            return self._fail(gen, "ドングルが USB の一覧に見つかりません")
        self.log(f"adapter at bus {a['bus']} port {a['port']}, {'USB 3' if a['usb3'] else 'USB 2'}")
        if not a["usb3"]:
            self.log("switching the adapter to USB 3")
            try:
                subprocess.run([str(BIN / "wsdr_usbmode"), "--bus", str(a["bus"]), "--port", a["port"], "--to", "3"],
                               capture_output=True, timeout=6)
            except subprocess.TimeoutExpired:
                pass  # seen with the two-antenna adapter: the switch happens, the tool does not return
            for _ in range(60):  # 15 s: 7 s seen on a port of the Mac itself
                time.sleep(0.25)
                b = find_adapter()
                if b and b["usb3"]:
                    break
            else:
                return self._fail(gen, "USB 3 への切り替え後、ドングルが USB 3 で現れませんでした。ドングルを抜き挿ししてください（ハブ経由ならハブの USB‑C も挿し直す）")
            self.log("adapter is on USB 3")
        with self.lock:
            if gen != self.gen:
                return
            self.phase = "opening"
        w, h = FORMATS[fmt]
        cmd = [str(BIN / "kp_live"), "--watch", str(mhz), "--kind", "hdz", "--format", fmt, "--antennas", str(antennas),
               "--frames", "-v"]
        if gain != "auto":
            cmd += ["--gain", str(gain)]
        env = dict(os.environ, KP_SPECTRUM="1")
        kp = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env, cwd=str(ROOT))
        ff = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-fflags", "nobuffer", "-flags", "low_delay", "-probesize", "32",
             "-analyzeduration", "0", "-f", "rawvideo", "-pixel_format", "rgb0", "-video_size", f"{w}x{h}",
             "-framerate", "60", "-i", "-", "-vf", "fps=30", "-q:v", "5", "-f", "mpjpeg", "-"],
            stdin=kp.stdout, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        kp.stdout.close()
        with self.lock:
            if gen != self.gen:
                kp.terminate(), ff.terminate()
                return
            self.kp, self.ff = kp, ff
        threading.Thread(target=self._frames, args=(gen, ff), daemon=True).start()
        self._stderr(gen, kp)

    def _stderr(self, gen, kp):
        for raw in kp.stderr:
            line = raw.decode("utf-8", "replace").rstrip()
            if gen != self.gen:
                break
            if line.startswith('{"spectrum"'):
                try:
                    s = json.loads(line)["spectrum"]
                except ValueError:
                    continue
                with self.lock:
                    self.spectrum, self.spec_seq = s, self.spec_seq + 1
            elif line.startswith("{"):
                try:
                    st = json.loads(line)
                except ValueError:
                    continue
                with self.lock:
                    self.status = st
                    if st.get("rx_state") == "streaming" and not self.t_stream:
                        self.t_stream = time.time()
                    self._phase()
            elif "status:" in line or line.startswith("devourer [I]"):
                continue
            else:
                if "centre:" in line:
                    with self.lock:
                        self.centred = True
                        self.no_band = time.time() if "no band" in line else 0.0
                self.log(line)
        code = kp.wait()
        with self.lock:
            if gen == self.gen:
                self.phase = "error" if code not in (0, -15) else "idle"
                if code not in (0, -15):
                    self.error = f"kp_live が終了しました（コード {code}）。ログの最後を見てください"

    def _phase(self):  # with self.lock
        st = self.status or {}
        v, link = st.get("video", {}), st.get("link", {})
        if st.get("rx_state") != "streaming":
            self.phase = "opening"
        elif not self.centred and time.time() - self.t_stream < 1.5:
            self.phase = "centring"
        elif v.get("locked") and (link.get("packets", 0) > 0 or v.get("evm_db", 0) < -12):
            self.phase = "live"
        else:
            self.phase = "locking"

    def _frames(self, gen, ff):
        f = ff.stdout
        while gen == self.gen:
            line = f.readline()
            if not line:
                break
            if not line.lower().startswith(b"content-length:"):
                continue
            n = int(line.split(b":")[1])
            f.readline()
            data = f.read(n)
            if len(data) < n:
                break
            with self.frame_cv:
                self.frame, self.frame_seq = data, self.frame_seq + 1
                self.frame_cv.notify_all()

    def state(self, spec_after):
        with self.lock:
            return {
                "phase": self.phase, "error": self.error, "req": self.req, "status": self.status,
                "logs": list(self.logs), "spec_seq": self.spec_seq,
                "spectrum": self.spectrum if self.spec_seq != spec_after else None,
                "no_band": bool(self.no_band and time.time() - self.no_band < 4),
                "elapsed": round(time.time() - self.t_start, 1) if self.t_start else 0,
            }


S = Session()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path, _, query = self.path.partition("?")
        if path == "/":
            body = (HERE / "index.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        elif path == "/state":
            m = re.search(r"spec=(\d+)", query)
            self._json(S.state(int(m[1]) if m else -1))
        elif path == "/video":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            seq = -1
            try:
                while True:
                    with S.frame_cv:
                        S.frame_cv.wait_for(lambda: S.frame_seq != seq, timeout=1.0)
                        if S.frame_seq == seq or S.frame is None:  # nothing new, or no picture yet
                            continue
                        seq, data = S.frame_seq, S.frame
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data))
                    self.wfile.write(data + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)

    def do_POST(self):
        if self.headers.get("Origin", "http://127.0.0.1:%d" % PORT) not in ("http://127.0.0.1:%d" % PORT, "http://localhost:%d" % PORT):
            return self.send_error(403)  # this page starts programs: only itself may ask
        n = int(self.headers.get("Content-Length", 0))
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self.send_error(400)
        if self.path == "/start":
            try:
                mhz = float(body["mhz"])
                fmt = body.get("format", "540p60")
                ant = body.get("antennas", "1")
                gain = body.get("gain", "auto")
                if not 5000 <= mhz <= 6000 or fmt not in FORMATS or ant not in ("1", "2", "best"):
                    raise ValueError
                if gain != "auto":
                    gain = int(gain)
            except (KeyError, ValueError, TypeError):
                return self.send_error(400)
            S.start(mhz, fmt, ant, gain)
            self._json({"ok": True})
        elif self.path == "/stop":
            S.stop()
            self._json({"ok": True})
        else:
            self.send_error(404)


def main():
    for tool in ("kp_live", "wsdr_usbmode"):
        if not (BIN / tool).exists():
            sys.exit(f"{BIN / tool} がありません。先にビルドしてください")
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    srv.daemon_threads = True
    print(f"viewer: http://127.0.0.1:{PORT}/", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        S.stop()


if __name__ == "__main__":
    main()
