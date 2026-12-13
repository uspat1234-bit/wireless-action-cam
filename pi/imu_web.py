#!/usr/bin/env python3
"""
カメラ映像（MediaMTX の WebRTC）とジャイロの値を、1つのブラウザ画面で見せるテスト用サーバー（Pi 側）

使い方:
  python3 imu_web.py
    → ブラウザで http://<PiのIP>:8080 を開く
  python3 imu_web.py --host <PCのIP>
    → PC への UDP 送信（imu_receiver.py 用）も同時に行う

  ※ imu_sender.py と同じフォルダに置いてください（部品を流用しています）
  ※ imu_sender.py が動いていたら先に止めてください（SPI の取り合いになります）
  ※ 起動直後の数秒はカメラを動かさない（ゼロ点補正）
"""
import argparse
import json
import math
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from imu_sender import (ACC_SCALE, GYRO_SCALE, HDR_FMT, SAMPLE_FMT,
                        SAMPLES_PER_UDP, ICM42688, calibrate)

ALPHA = 0.98          # 相補フィルタ（ジャイロ 98% + 加速度 2%）
SSE_HZ = 30           # ブラウザへの送信頻度


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.gyro = [0.0, 0.0, 0.0]
        self.acc = [0.0, 0.0, 1.0]
        self.angle = [0.0, 0.0, 0.0]
        self.roll = 0.0
        self.pitch = 0.0
        self.roll_ref = 0.0
        self.pitch_ref = 0.0
        self.rate = 0
        self.ready = False

    def snapshot(self):
        with self.lock:
            return {
                "ready": self.ready,
                "rate": self.rate,
                "g": [round(v, 2) for v in self.gyro],
                "a": [round(v, 3) for v in self.acc],
                "ang": [round(v, 1) for v in self.angle],
                "roll": round(wrap(self.roll - self.roll_ref), 1),
                "pitch": round(wrap(self.pitch - self.pitch_ref), 1),
            }

    def reset(self):
        with self.lock:
            self.angle = [0.0, 0.0, 0.0]
            self.roll_ref = self.roll
            self.pitch_ref = self.pitch


state = State()


def imu_loop(args):
    imu = ICM42688()
    imu.setup()
    bias = calibrate(imu, args.calib)

    sock = None
    dest = None
    if args.host:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        dest = (args.host, args.port)
    seq = 0
    pending = []

    imu.flush()
    last_t = time.monotonic_ns()
    prev_t = None
    first = True
    stat_t = time.monotonic()
    stat_n = 0

    with state.lock:
        state.ready = True
    print("計測開始")

    try:
        while True:
            raw = imu.read_fifo()
            now = time.monotonic_ns()
            if raw:
                span = now - last_t
                k = len(raw)
                gsum = [0.0, 0.0, 0.0]
                with state.lock:
                    for j, (gx, gy, gz, ax, ay, az) in enumerate(raw):
                        t = last_t + span * (j + 1) // k
                        g = (gx / GYRO_SCALE - bias[0],
                             gy / GYRO_SCALE - bias[1],
                             gz / GYRO_SCALE - bias[2])
                        a = (ax / ACC_SCALE, ay / ACC_SCALE, az / ACC_SCALE)

                        acc_roll = math.degrees(math.atan2(a[1], a[2]))
                        acc_pitch = math.degrees(math.atan2(-a[0], math.hypot(a[1], a[2])))
                        if first:
                            state.roll, state.pitch = acc_roll, acc_pitch
                            state.roll_ref, state.pitch_ref = acc_roll, acc_pitch
                            first = False
                        elif prev_t is not None:
                            dt = (t - prev_t) / 1e9
                            if 0 < dt < 0.1:
                                for i in range(3):
                                    state.angle[i] += g[i] * dt
                                r = state.roll + g[0] * dt
                                state.roll = wrap(r + (1 - ALPHA) * wrap(acc_roll - r))
                                p = state.pitch + g[1] * dt
                                state.pitch = p + (1 - ALPHA) * (acc_pitch - p)
                        prev_t = t
                        for i in range(3):
                            gsum[i] += g[i]
                        state.acc = list(a)
                        if sock:
                            pending.append((t, *g, *a))
                    state.gyro = [s / k for s in gsum]
                last_t = now
                stat_n += k

            while sock and len(pending) >= SAMPLES_PER_UDP:
                chunk = pending[:SAMPLES_PER_UDP]
                del pending[:SAMPLES_PER_UDP]
                payload = struct.pack(HDR_FMT, b"IMU1", seq, len(chunk))
                payload += b"".join(struct.pack(SAMPLE_FMT, *s) for s in chunk)
                sock.sendto(payload, dest)
                seq = (seq + 1) & 0xFFFFFFFF

            if time.monotonic() - stat_t >= 1.0:
                with state.lock:
                    state.rate = stat_n
                stat_t = time.monotonic()
                stat_n = 0

            time.sleep(0.005)
    finally:
        imu.stop()
        if sock:
            sock.close()


PAGE = r"""<!doctype html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ワイヤレスアクションカム</title>
<style>
:root {
  --bg: #0f1115; --card: #161a20; --line: #2a2e36; --panel: rgba(15,17,21,.72);
  --fg: #e8eaed; --muted: #9aa0a6;
  --x: #ff6b6b; --y: #51cf66; --z: #4dabf7;
  --sky: #2f6fb3; --ground: #8a5a2b;
}
* { box-sizing: border-box; }
body { margin: 0; background: var(--bg); color: var(--fg);
  font-family: system-ui, -apple-system, "Hiragino Sans", "Noto Sans JP", sans-serif; }
header { display: flex; align-items: center; justify-content: space-between;
  padding: 10px 16px; border-bottom: 1px solid var(--line); }
h1 { font-size: 16px; margin: 0; font-weight: 600; }
.status { font-size: 12px; color: var(--muted); display: flex; align-items: center; }
.dot { width: 8px; height: 8px; border-radius: 50%; background: #666; margin-right: 6px; }
.dot.on { background: var(--y); }
main { max-width: 1100px; margin: 0 auto; padding: 12px 16px; display: grid; gap: 12px; }
.stage { position: relative; width: 100%; aspect-ratio: 16 / 9; background: #000;
  border-radius: 10px; overflow: hidden; }
.stage iframe { position: absolute; inset: 0; width: 100%; height: 100%; border: 0; }
.hud { position: absolute; top: 10px; right: 10px; background: var(--panel);
  backdrop-filter: blur(6px); border-radius: 10px; padding: 8px 12px;
  font-variant-numeric: tabular-nums; pointer-events: none; }
.hud .row { display: grid; grid-template-columns: 22px 74px 64px; gap: 4px;
  font-size: 13px; line-height: 1.65; text-align: right; }
.hud .row span:first-child { text-align: left; font-weight: 600; }
.hud .head { color: var(--muted); font-size: 11px; }
.kx { color: var(--x); } .ky { color: var(--y); } .kz { color: var(--z); }
.horizon { position: absolute; left: 10px; bottom: 10px; width: 120px; height: 120px;
  border-radius: 50%; pointer-events: none; box-shadow: 0 0 0 2px rgba(255,255,255,.25); }
.card { background: var(--card); border: 1px solid var(--line); border-radius: 10px; padding: 12px; }
.legend { display: flex; flex-wrap: wrap; gap: 14px; font-size: 12px; color: var(--muted);
  margin-bottom: 6px; }
#chart { width: 100%; height: 180px; display: block; }
.actions { display: flex; gap: 8px; }
button { background: #232833; color: var(--fg); border: 1px solid var(--line);
  border-radius: 8px; padding: 8px 14px; font-size: 14px; cursor: pointer; }
button:active { transform: translateY(1px); }
@media (max-width: 600px) {
  .hud .row { grid-template-columns: 18px 62px 52px; font-size: 11px; }
  .horizon { width: 76px; height: 76px; }
}
</style>
</head>
<body>
<header>
  <h1>ワイヤレスアクションカム</h1>
  <div class="status"><span id="dot" class="dot"></span><span id="st">接続中…</span></div>
</header>
<main>
  <div class="stage">
    <iframe id="video" allow="autoplay; fullscreen" scrolling="no"></iframe>
    <div class="hud">
      <div class="row head"><span></span><span>角速度 dps</span><span>角度 °</span></div>
      <div class="row"><span class="kx">X</span><span id="gx">-</span><span id="ax">-</span></div>
      <div class="row"><span class="ky">Y</span><span id="gy">-</span><span id="ay">-</span></div>
      <div class="row"><span class="kz">Z</span><span id="gz">-</span><span id="az">-</span></div>
      <div class="row head" style="margin-top:2px"><span></span><span>ロール °</span><span>ピッチ °</span></div>
      <div class="row"><span></span><span id="roll">-</span><span id="pitch">-</span></div>
    </div>
    <canvas id="hz" class="horizon" width="240" height="240"></canvas>
  </div>

  <div class="card">
    <div class="legend">
      <span class="kx">■ X</span><span class="ky">■ Y</span><span class="kz">■ Z</span>
      <span>ジャイロ 直近5秒（dps）</span>
      <span id="rate" style="margin-left:auto"></span>
    </div>
    <canvas id="chart"></canvas>
  </div>

  <div class="actions"><button id="reset">角度をリセット</button></div>
</main>

<script>
const host = location.hostname;
document.getElementById('video').src =
  `http://${host}:8889/cam?controls=false&muted=true&autoplay=true&playsinline=true`;

const $ = id => document.getElementById(id);
const fmt = (v, d = 1) => (v >= 0 ? '+' : '') + v.toFixed(d);
const N = SSE_HZ * 5;
const hist = { x: [], y: [], z: [] };
let last = null;

const es = new EventSource('/events');
es.onopen = () => { $('dot').classList.add('on'); };
es.onerror = () => { $('dot').classList.remove('on'); $('st').textContent = '再接続中…'; };
es.onmessage = e => {
  const d = JSON.parse(e.data);
  last = d;
  if (!d.ready) {
    $('st').textContent = 'ゼロ点補正中…カメラを動かさないでください';
    return;
  }
  $('st').textContent = `IMU ${d.rate} Hz`;
  $('gx').textContent = fmt(d.g[0]); $('gy').textContent = fmt(d.g[1]); $('gz').textContent = fmt(d.g[2]);
  $('ax').textContent = fmt(d.ang[0]); $('ay').textContent = fmt(d.ang[1]); $('az').textContent = fmt(d.ang[2]);
  $('roll').textContent = fmt(d.roll); $('pitch').textContent = fmt(d.pitch);
  $('rate').textContent = `${d.rate} Hz`;
  for (const [k, i] of [['x', 0], ['y', 1], ['z', 2]]) {
    hist[k].push(d.g[i]);
    if (hist[k].length > N) hist[k].shift();
  }
};

$('reset').onclick = () => fetch('/reset');

const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

function drawChart() {
  const c = $('chart'), dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  if (c.width !== w * dpr) { c.width = w * dpr; c.height = h * dpr; }
  const g = c.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  let m = 20;
  for (const k of ['x', 'y', 'z']) for (const v of hist[k]) m = Math.max(m, Math.abs(v));
  m *= 1.1;
  g.strokeStyle = css('--line'); g.lineWidth = 1;
  g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke();
  g.fillStyle = css('--muted'); g.font = '11px system-ui';
  g.fillText(`+${m.toFixed(0)}`, 4, 12); g.fillText(`-${m.toFixed(0)}`, 4, h - 4);
  for (const [k, col] of [['x', '--x'], ['y', '--y'], ['z', '--z']]) {
    const a = hist[k]; if (a.length < 2) continue;
    g.strokeStyle = css(col); g.lineWidth = 1.5; g.beginPath();
    a.forEach((v, i) => {
      const px = (i + N - a.length) / (N - 1) * w, py = h / 2 - v / m * (h / 2);
      i ? g.lineTo(px, py) : g.moveTo(px, py);
    });
    g.stroke();
  }
}

function drawHorizon() {
  const c = $('hz'), g = c.getContext('2d'), s = c.width, r = s / 2;
  const roll = last && last.ready ? last.roll : 0;
  const pitch = last && last.ready ? last.pitch : 0;
  g.save();
  g.clearRect(0, 0, s, s);
  g.beginPath(); g.arc(r, r, r, 0, Math.PI * 2); g.clip();
  g.translate(r, r);
  g.rotate(-roll * Math.PI / 180);
  const off = Math.max(-r, Math.min(r, pitch * (r / 45)));
  g.fillStyle = css('--sky'); g.fillRect(-s, -s * 2 + off, s * 2, s * 2);
  g.fillStyle = css('--ground'); g.fillRect(-s, off, s * 2, s * 2);
  g.strokeStyle = '#fff'; g.lineWidth = 2;
  g.beginPath(); g.moveTo(-s, off); g.lineTo(s, off); g.stroke();
  g.restore();
  g.strokeStyle = '#ffd43b'; g.lineWidth = 5;
  g.beginPath(); g.moveTo(r - 60, r); g.lineTo(r - 18, r); g.moveTo(r + 18, r); g.lineTo(r + 60, r); g.stroke();
  g.fillStyle = '#ffd43b'; g.beginPath(); g.arc(r, r, 5, 0, Math.PI * 2); g.fill();
}

(function loop() { drawChart(); drawHorizon(); requestAnimationFrame(loop); })();
</script>
</body>
</html>
""".replace("SSE_HZ", str(SSE_HZ))


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                while True:
                    msg = "data: " + json.dumps(state.snapshot()) + "\n\n"
                    self.wfile.write(msg.encode("utf-8"))
                    self.wfile.flush()
                    time.sleep(1 / SSE_HZ)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif self.path == "/reset":
            state.reset()
            self.send_response(204)
            self.end_headers()
        else:
            self.send_error(404)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--http", type=int, default=8080, help="ブラウザ用のポート")
    ap.add_argument("--host", help="UDP送信先のPCのIP（省略すると送信しない）")
    ap.add_argument("--port", type=int, default=9000, help="UDP送信先のポート")
    ap.add_argument("--calib", type=float, default=3.0, help="ゼロ点補正の秒数")
    args = ap.parse_args()

    threading.Thread(target=imu_loop, args=(args,), daemon=True).start()

    server = ThreadingHTTPServer(("0.0.0.0", args.http), Handler)
    server.daemon_threads = True
    print(f"ブラウザで http://<PiのIP>:{args.http} を開いてください（Ctrl+Cで終了）")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
