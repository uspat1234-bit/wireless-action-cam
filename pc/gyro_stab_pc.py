#!/usr/bin/env python3
"""
gyro_stab_pc.py — PC側で、映像（RTSP）とジャイロ（UDP）を受信し、ジャイロで揺れを打ち消すテスト

準備（PC）:
  pip install opencv-python numpy
準備（Pi）:
  imu_web.py を --host <PCのIP> 付きで動かし、UDP 9000 に IMU を送る

使い方:
  python gyro_stab_pc.py --rtsp rtsp://<PiのIP>:8554/cam

画面:
  左 = 元の映像 / 右 = ジャイロ補正後の映像

トラックバー:
  offset ms : 映像の遅れ（ジャイロを映像に合わせるずらし量）
  smooth ms : 補正後のカメラの動きのなめらかさ（大きいほど揺れを強く消す）
  zoom %    : 補正でできる黒い縁を隠すための拡大率
  focal px  : 焦点距離（1280幅の映像での値。Camera Module 3 Wide は約424）
  stab on   : 補正のON/OFF

キー:
  m       : 軸の割り当てを切り替え（6通り）
  x/y/z   : カメラの各軸の符号を反転
  i       : 補正の向きを反転
  r       : 姿勢をリセット
  c       : 記録の開始/停止（生映像mp4 + フレーム時刻csv + IMU csv）
  q / Esc : 終了
"""
import argparse
import collections
import csv
import itertools
import os
import socket
import struct
import threading
import time

os.environ.setdefault(
    "OPENCV_FFMPEG_CAPTURE_OPTIONS",
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0",
)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

HDR_FMT = "<4sIH"
HDR_SIZE = struct.calcsize(HDR_FMT)
SAMPLE_FMT = "<q6f"
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)
PERMS = list(itertools.permutations(range(3)))
WIN = "gyro stab (left: raw / right: stabilized)"


# ---------------- クォータニオン（w, x, y, z） ----------------
def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ])


def q_norm(q):
    return q / np.linalg.norm(q)


def q_exp(omega, dt):
    """角速度 omega[rad/s]（カメラ座標）で dt 秒回る回転"""
    n = np.linalg.norm(omega)
    th = n * dt
    if th < 1e-12:
        return np.array([1.0, *(omega * dt / 2)])
    axis = omega / n
    return np.array([np.cos(th / 2), *(axis * np.sin(th / 2))])


def q_slerp(a, b, t):
    d = float(np.dot(a, b))
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        return q_norm(a + t * (b - a))
    th = np.arccos(d)
    s = np.sin(th)
    return (np.sin((1 - t) * th) * a + np.sin(t * th) * b) / s


def q_to_R(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# ---------------- IMU 受信 ----------------
class ImuState:
    def __init__(self):
        self.lock = threading.Lock()
        self.hist = collections.deque(maxlen=5000)   # (t_pc_ns, q, qs)
        self.q = np.array([1.0, 0, 0, 0])
        self.qs = self.q.copy()
        self.prev_t = None
        self.clock_off = None
        self.perm = 0
        self.signs = [1, 1, 1]
        self.tau_ms = 300
        self.rate = 0
        self.lost = 0
        self.imu_writer = None

    def reset(self):
        with self.lock:
            self.q = np.array([1.0, 0, 0, 0])
            self.qs = self.q.copy()
            self.hist.clear()

    def axes_label(self):
        p = PERMS[self.perm]
        return ",".join(("+" if self.signs[i] > 0 else "-") + "xyz"[p[i]] for i in range(3))

    def lookup(self, tc):
        with self.lock:
            h = self.hist
            if not h:
                return None
            if tc >= h[-1][0]:
                return h[-1][1].copy(), h[-1][2].copy()
            for i in range(len(h) - 1, -1, -1):
                if h[i][0] <= tc:
                    return h[i][1].copy(), h[i][2].copy()
            return h[0][1].copy(), h[0][2].copy()


def imu_loop(port, st, stop):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.5)
    last_seq = None
    n_count = 0
    stat_t = time.monotonic()
    while not stop.is_set():
        try:
            data, _ = sock.recvfrom(8192)
        except socket.timeout:
            continue
        now_pc = time.monotonic_ns()
        magic, seq, n = struct.unpack_from(HDR_FMT, data, 0)
        if magic != b"IMU1" or n == 0:
            continue
        samples = [struct.unpack_from(SAMPLE_FMT, data, HDR_SIZE + i * SAMPLE_SIZE) for i in range(n)]

        with st.lock:
            if last_seq is not None:
                gap = (seq - last_seq - 1) & 0xFFFFFFFF
                if 0 < gap < 1000:
                    st.lost += gap
            last_seq = seq

            # Pi の時計 → PC の時計（届くまでの時間が最短のものを基準に、少しずつ追従）
            cand = now_pc - samples[-1][0]
            st.clock_off = cand if st.clock_off is None else min(st.clock_off + 1000, cand)

            perm = PERMS[st.perm]
            signs = st.signs
            tau = max(st.tau_ms, 1) / 1000.0
            for t, gx, gy, gz, ax, ay, az in samples:
                if st.imu_writer is not None:
                    st.imu_writer.writerow([t + st.clock_off, t, gx, gy, gz, ax, ay, az])
                g = np.radians([gx, gy, gz])
                omega = np.array([signs[i] * g[perm[i]] for i in range(3)])
                if st.prev_t is not None:
                    dt = (t - st.prev_t) / 1e9
                    if 0 < dt < 0.1:
                        st.q = q_norm(q_mul(st.q, q_exp(omega, dt)))
                        alpha = 1.0 - np.exp(-dt / tau)
                        st.qs = q_norm(q_slerp(st.qs, st.q, alpha))
                st.prev_t = t
                st.hist.append((t + st.clock_off, st.q.copy(), st.qs.copy()))
            n_count += n

        if time.monotonic() - stat_t >= 1.0:
            with st.lock:
                st.rate = n_count
            n_count = 0
            stat_t = time.monotonic()
    sock.close()


# ---------------- 映像受信 ----------------
class VideoState:
    def __init__(self):
        self.lock = threading.Lock()
        self.frame = None
        self.t_arrival = 0
        self.seq = 0


def video_loop(url, vs, stop):
    while not stop.is_set():
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
        if not cap.isOpened():
            print("映像に接続できません。再試行します…")
            time.sleep(2)
            continue
        print("映像を受信中")
        while not stop.is_set():
            ok, frame = cap.read()
            t = time.monotonic_ns()
            if not ok:
                print("映像が途切れました。再接続します…")
                break
            with vs.lock:
                vs.frame = frame
                vs.t_arrival = t
                vs.seq += 1
        cap.release()
        time.sleep(1)


# ---------------- 補正 ----------------
def stabilize(frame, q, qs, focal_1280, zoom, invert):
    h, w = frame.shape[:2]
    f = focal_1280 * (w / 1280.0)
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    Rc = q_to_R(qs).T @ q_to_R(q)          # 実際の向き → なめらかな仮想カメラの向き
    if invert:
        Rc = Rc.T
    H = K @ Rc @ np.linalg.inv(K)
    S = np.array([[zoom, 0, w / 2 * (1 - zoom)], [0, zoom, h / 2 * (1 - zoom)], [0, 0, 1.0]])
    return cv2.warpPerspective(frame, S @ H, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)


def put_lines(img, lines):
    y = 22
    for s in lines:
        cv2.putText(img, s, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, s, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        y += 22


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rtsp", required=True, help="PiのRTSPのURL（例 rtsp://<PiのIP>:8554/cam）")
    ap.add_argument("--port", type=int, default=9000, help="IMUのUDPポート")
    ap.add_argument("--view", type=int, default=640, help="表示する映像1枚あたりの幅")
    args = ap.parse_args()

    stop = threading.Event()
    st = ImuState()
    vs = VideoState()
    threading.Thread(target=imu_loop, args=(args.port, st, stop), daemon=True).start()
    threading.Thread(target=video_loop, args=(args.rtsp, vs, stop), daemon=True).start()

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    noop = lambda v: None  # noqa: E731
    cv2.createTrackbar("offset ms", WIN, 150, 1000, noop)
    cv2.createTrackbar("smooth ms", WIN, 300, 3000, noop)
    cv2.createTrackbar("zoom %", WIN, 115, 160, noop)
    cv2.createTrackbar("focal px", WIN, 424, 1500, noop)
    cv2.createTrackbar("stab on", WIN, 1, 1, noop)

    invert = False
    last_seq = -1
    canvas = None
    rec = None   # (dir, VideoWriter, frames_file, frames_writer, imu_file)
    frame_idx = 0

    try:
        while True:
            offset_ms = cv2.getTrackbarPos("offset ms", WIN)
            tau_ms = cv2.getTrackbarPos("smooth ms", WIN)
            zoom = max(cv2.getTrackbarPos("zoom %", WIN), 100) / 100.0
            focal = max(cv2.getTrackbarPos("focal px", WIN), 50)
            stab_on = cv2.getTrackbarPos("stab on", WIN) == 1
            with st.lock:
                st.tau_ms = tau_ms

            with vs.lock:
                frame, t_arr, seq = vs.frame, vs.t_arrival, vs.seq

            if frame is not None and seq != last_seq:
                last_seq = seq
                h, w = frame.shape[:2]

                if rec is not None:
                    rec[1].write(frame)
                    rec[3].writerow([frame_idx, t_arr])
                    frame_idx += 1

                tc = t_arr - offset_ms * 1_000_000
                found = st.lookup(tc)
                if stab_on and found is not None:
                    out = stabilize(frame, found[0], found[1], focal, zoom, invert)
                else:
                    out = frame

                vh = int(args.view * h / w)
                left = cv2.resize(frame, (args.view, vh))
                right = cv2.resize(out, (args.view, vh))
                canvas = cv2.hconcat([left, right])
                with st.lock:
                    rate, lost, axes = st.rate, st.lost, st.axes_label()
                put_lines(canvas, [
                    f"IMU {rate} Hz  lost {lost}  axes cam(X,Y,Z)=[{axes}]  invert={'on' if invert else 'off'}",
                    f"offset {offset_ms} ms  smooth {tau_ms} ms  zoom {zoom:.2f}  focal {focal}px  stab {'on' if stab_on else 'off'}"
                    + ("  REC" if rec is not None else ""),
                    "keys: m axes  x/y/z sign  i invert  r reset  c rec  q quit",
                ])

            if canvas is None:
                canvas = np.zeros((360, args.view * 2, 3), np.uint8)
                put_lines(canvas, ["waiting for video ... (check RTSP URL)"])
            cv2.imshow(WIN, canvas)

            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
                break
            if k == ord("m"):
                with st.lock:
                    st.perm = (st.perm + 1) % len(PERMS)
                st.reset()
            elif k in (ord("x"), ord("y"), ord("z")):
                i = "xyz".index(chr(k))
                with st.lock:
                    st.signs[i] *= -1
                st.reset()
            elif k == ord("i"):
                invert = not invert
            elif k == ord("r"):
                st.reset()
            elif k == ord("c"):
                if rec is None and frame is not None:
                    d = time.strftime("rec_%Y%m%d_%H%M%S")
                    os.makedirs(d, exist_ok=True)
                    hh, ww = frame.shape[:2]
                    vw = cv2.VideoWriter(os.path.join(d, "raw.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (ww, hh))
                    ff = open(os.path.join(d, "frames.csv"), "w", newline="")
                    fw = csv.writer(ff)
                    fw.writerow(["frame", "t_arrival_pc_ns"])
                    imf = open(os.path.join(d, "imu.csv"), "w", newline="")
                    iw = csv.writer(imf)
                    iw.writerow(["t_pc_ns", "t_pi_ns", "gx_dps", "gy_dps", "gz_dps", "ax_g", "ay_g", "az_g"])
                    with st.lock:
                        st.imu_writer = iw
                    rec = (d, vw, ff, fw, imf)
                    frame_idx = 0
                    print(f"記録開始: {d}")
                elif rec is not None:
                    with st.lock:
                        st.imu_writer = None
                    rec[1].release()
                    rec[2].close()
                    rec[4].close()
                    print(f"記録終了: {rec[0]}")
                    rec = None
    finally:
        stop.set()
        if rec is not None:
            with st.lock:
                st.imu_writer = None
            rec[1].release()
            rec[2].close()
            rec[4].close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
