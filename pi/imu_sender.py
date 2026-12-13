#!/usr/bin/env python3
"""
ICM-42688-P (SPI) のジャイロ・加速度を FIFO で 1kHz 取得し、
ゼロ点補正 + タイムスタンプ付きで UDP 送信する（Raspberry Pi 側）

使い方:
  python3 imu_sender.py --host <PCのIP>
  起動直後の数秒はカメラを動かさずに置いておく（ゼロ点補正）

パケット形式（リトルエンディアン）:
  ヘッダ  : magic(4s) = b'IMU1', seq(uint32), n(uint16)
  サンプル: t_ns(int64, CLOCK_MONOTONIC), gx, gy, gz [dps], ax, ay, az [g] (float32 x6)
"""
import argparse
import socket
import struct
import time

import spidev

# ---- レジスタ（Bank 0）----
REG_BANK_SEL = 0x76
DEVICE_CONFIG = 0x11
WHO_AM_I = 0x75
SIGNAL_PATH_RESET = 0x4B
PWR_MGMT0 = 0x4E
GYRO_CONFIG0 = 0x4F
ACCEL_CONFIG0 = 0x50
FIFO_CONFIG = 0x16
FIFO_CONFIG1 = 0x5F
FIFO_COUNTH = 0x2E
FIFO_DATA = 0x30

# ---- 設定 ----
ODR_HZ = 1000
GYRO_SCALE = 32.8      # LSB/dps  (±1000dps)
ACC_SCALE = 4096.0     # LSB/g    (±8g)
FIFO_PKT = 16          # Packet 3: header + accel(6) + gyro(6) + temp(1) + timestamp(2)
MAX_READ_PKTS = 250    # 1回のSPI転送で読むパケット数の上限（spidevのバッファ4096B未満）

HDR_FMT = "<4sIH"
SAMPLE_FMT = "<q6f"
SAMPLES_PER_UDP = 20   # 20サンプル（20ms分）ごとに1パケット送信


class ICM42688:
    def __init__(self, bus=0, dev=0, speed_hz=8_000_000):
        self.spi = spidev.SpiDev()
        self.spi.open(bus, dev)
        self.spi.max_speed_hz = speed_hz
        self.spi.mode = 0

    def write(self, reg, val):
        self.spi.xfer2([reg & 0x7F, val])

    def read(self, reg, n):
        return bytes(self.spi.xfer2([reg | 0x80] + [0] * n)[1:])

    def setup(self):
        self.write(REG_BANK_SEL, 0x00)
        self.write(DEVICE_CONFIG, 0x01)          # ソフトリセット
        time.sleep(0.01)
        who = self.read(WHO_AM_I, 1)[0]
        if who != 0x47:
            raise RuntimeError(f"WHO_AM_I が 0x{who:02X}（期待値 0x47）。配線を確認してください")
        self.write(GYRO_CONFIG0, 0x26)           # ±1000dps, 1kHz
        self.write(ACCEL_CONFIG0, 0x26)          # ±8g, 1kHz
        self.write(FIFO_CONFIG1, 0x0F)           # accel + gyro + temp + timestamp を FIFO へ
        self.write(FIFO_CONFIG, 0x40)            # Stream-to-FIFO モード
        self.write(PWR_MGMT0, 0x0F)              # ジャイロ・加速度 ローノイズモード
        time.sleep(0.05)                         # ジャイロの起動待ち
        self.flush()

    def flush(self):
        self.write(SIGNAL_PATH_RESET, 0x02)      # FIFO フラッシュ
        time.sleep(0.002)

    def read_fifo(self):
        """FIFOに溜まっているサンプルを [(gx,gy,gz,ax,ay,az) 生値, ...] で返す"""
        count = struct.unpack(">H", self.read(FIFO_COUNTH, 2))[0]
        n = min(count // FIFO_PKT, MAX_READ_PKTS)
        if n == 0:
            return []
        data = self.read(FIFO_DATA, n * FIFO_PKT)
        out = []
        for i in range(0, n * FIFO_PKT, FIFO_PKT):
            header = data[i]
            if header & 0x80:                    # FIFO空のマーカー
                continue
            if (header & 0x60) != 0x60:          # accel と gyro の両方が入っていない
                continue
            ax, ay, az = struct.unpack_from(">3h", data, i + 1)
            gx, gy, gz = struct.unpack_from(">3h", data, i + 7)
            if -32768 in (ax, ay, az, gx, gy, gz):   # 起動直後の無効データ
                continue
            out.append((gx, gy, gz, ax, ay, az))
        return out

    def stop(self):
        self.write(PWR_MGMT0, 0x00)
        self.spi.close()


def calibrate(imu, seconds):
    print(f"ゼロ点補正中… {seconds}秒間カメラを動かさないでください")
    sums = [0.0, 0.0, 0.0]
    n = 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for gx, gy, gz, *_ in imu.read_fifo():
            sums[0] += gx
            sums[1] += gy
            sums[2] += gz
            n += 1
        time.sleep(0.005)
    if n == 0:
        raise RuntimeError("補正用のデータが取れませんでした")
    bias = [s / n / GYRO_SCALE for s in sums]
    print(f"ジャイロのゼロ点 [dps]: X {bias[0]:+.3f}  Y {bias[1]:+.3f}  Z {bias[2]:+.3f}  ({n}サンプル)")
    return bias


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", required=True, help="受信側PCのIPアドレス")
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--calib", type=float, default=3.0, help="ゼロ点補正の秒数")
    args = ap.parse_args()

    imu = ICM42688()
    imu.setup()
    bias = calibrate(imu, args.calib)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.host, args.port)
    seq = 0
    pending = []
    imu.flush()
    last_t = time.monotonic_ns()
    stat_t = time.monotonic()
    stat_n = 0

    print(f"送信開始 → {dest[0]}:{dest[1]}  （Ctrl+Cで終了）")
    try:
        while True:
            raw = imu.read_fifo()
            now = time.monotonic_ns()
            if raw:
                # 前回の読み出し時刻〜今回の読み出し時刻の間に、サンプルを等間隔で割り当てる
                # （IMU内部クロックのズレを毎回Piの時計で補正できる）
                span = now - last_t
                k = len(raw)
                for j, (gx, gy, gz, ax, ay, az) in enumerate(raw):
                    t = last_t + span * (j + 1) // k
                    pending.append((
                        t,
                        gx / GYRO_SCALE - bias[0],
                        gy / GYRO_SCALE - bias[1],
                        gz / GYRO_SCALE - bias[2],
                        ax / ACC_SCALE,
                        ay / ACC_SCALE,
                        az / ACC_SCALE,
                    ))
                last_t = now
                stat_n += k

            while len(pending) >= SAMPLES_PER_UDP:
                chunk = pending[:SAMPLES_PER_UDP]
                del pending[:SAMPLES_PER_UDP]
                payload = struct.pack(HDR_FMT, b"IMU1", seq, len(chunk))
                payload += b"".join(struct.pack(SAMPLE_FMT, *s) for s in chunk)
                sock.sendto(payload, dest)
                seq = (seq + 1) & 0xFFFFFFFF

            if time.monotonic() - stat_t >= 1.0:
                print(f"取得レート {stat_n:5d} Hz  送信パケット #{seq}")
                stat_t = time.monotonic()
                stat_n = 0

            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        imu.stop()
        sock.close()


if __name__ == "__main__":
    main()
