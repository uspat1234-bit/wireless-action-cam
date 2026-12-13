#!/usr/bin/env python3
"""
imu_sender.py から送られてくるジャイロ・加速度を受信して確認する（PC側）

使い方:
  python imu_receiver.py
  ※ Windows で初回実行時にファイアウォールの確認が出たら「許可」してください

表示内容（1秒ごと）:
  受信レート / パケットの欠け / 最新のジャイロ値 / ジャイロを積分した角度
  角度はカメラを回すと変化し、置いておくとほぼ止まっていれば OK
"""
import argparse
import socket
import struct
import time

HDR_FMT = "<4sIH"
HDR_SIZE = struct.calcsize(HDR_FMT)
SAMPLE_FMT = "<q6f"
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=9000)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(1.0)
    print(f"UDP {args.port} で待ち受け中…（Ctrl+Cで終了）")

    last_seq = None
    lost = 0
    n_samples = 0
    angle = [0.0, 0.0, 0.0]
    prev_t = None
    latest = None
    stat_t = time.monotonic()

    try:
        while True:
            try:
                data, addr = sock.recvfrom(8192)
            except socket.timeout:
                print("受信なし…送信側が動いているか、IPアドレスとファイアウォールを確認してください")
                continue

            magic, seq, n = struct.unpack_from(HDR_FMT, data, 0)
            if magic != b"IMU1":
                continue
            if last_seq is not None:
                gap = (seq - last_seq - 1) & 0xFFFFFFFF
                if 0 < gap < 1000:
                    lost += gap
            last_seq = seq

            for i in range(n):
                t, gx, gy, gz, ax, ay, az = struct.unpack_from(
                    SAMPLE_FMT, data, HDR_SIZE + i * SAMPLE_SIZE)
                if prev_t is not None:
                    dt = (t - prev_t) / 1e9
                    if 0 < dt < 0.1:
                        angle[0] += gx * dt
                        angle[1] += gy * dt
                        angle[2] += gz * dt
                prev_t = t
                latest = (gx, gy, gz, ax, ay, az)
                n_samples += 1

            if time.monotonic() - stat_t >= 1.0 and latest:
                gx, gy, gz, ax, ay, az = latest
                print(f"{n_samples:5d} Hz  欠け {lost:3d}パケット | "
                      f"ジャイロ[dps] {gx:+7.2f} {gy:+7.2f} {gz:+7.2f} | "
                      f"角度[deg] {angle[0]:+7.1f} {angle[1]:+7.1f} {angle[2]:+7.1f}")
                n_samples = 0
                stat_t = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()


if __name__ == "__main__":
    main()
