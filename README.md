# Wireless Action Cam

Raspberry Pi Zero 2 W ＋ Camera Module 3 Wide ＋ ICM-42688-P で作る、軽量（約60〜80g）のワイヤレスアクションカムの試作機です。映像を Wi-Fi で低遅延配信し、6軸 IMU のデータを同時に送ることで、受信側でジャイロによる揺れ補正を行います。

## できること

- H.264（720p・30fps・5Mbps）の映像を MediaMTX で WebRTC / RTSP 配信
- ICM-42688-P（SPI）のジャイロ・加速度を 1kHz で取得し、UDP で送信
- 映像と IMU の値（角速度・角度・水平儀・波形）を1つのブラウザ画面で表示
- 電源投入で自動起動し、接続先の URL を ntfy でスマホに通知
- PC で映像と IMU を受信し、ジャイロ補正の比較表示と同期記録（調整中）

## 構成

```
カメラユニット                          受信側
 Camera Module 3 Wide ─CSI─┐
 ICM-42688-P ─────SPI──────┤ Pi Zero 2 W ─Wi-Fi─ AP ─┬─ ブラウザ :8080（映像＋IMU）
 PiSugar 3 ──────5V────────┘  MediaMTX                ├─ gyro_stab_pc.py（RTSP＋UDP 9000）
                              imu_web.py              └─ ntfy（URL 通知）
```

| ディレクトリ | 内容 |
| --- | --- |
| `pi/` | Pi 側のスクリプト（`imu_sender.py`, `imu_web.py`）と設定ファイル |
| `pi/systemd/` | 自動起動用のサービス |
| `pi/network/` | Wi-Fi 登録、省電力オフ、URL 通知 |
| `pi/mediamtx/` | MediaMTX のカメラ設定 |
| `pc/` | PC 側の補正ツール（`gyro_stab_pc.py`）と受信確認（`imu_receiver.py`） |
| `docs/` | 仕様書 |

## ハードウェア

| 部品 | 備考 |
| --- | --- |
| Raspberry Pi Zero 2 W | Wi-Fi は 2.4GHz のみ |
| Raspberry Pi Camera Module 3 Wide | Zero 用カメラケーブルが必要 |
| ICM-42688-P 6軸モジュール | 3.3V 専用（5V 不可） |
| PiSugar 3 | 1200mAh、USB-C 充電 |

### IMU の配線（SPI0）

| IMU | Pi Zero 2 W | 物理ピン |
| --- | --- | --- |
| VDD（VDDIO） | 3.3V | 1 |
| GND | GND | 6 |
| SCL | GPIO11 (SCLK) | 23 |
| SDA | GPIO10 (MOSI) | 19 |
| AD0 | GPIO9 (MISO) | 21 |
| CS | GPIO8 (CE0) | 24 |
| INT1 | GPIO25 | 22 |

IMU はカメラ基板の裏に薄い両面テープ（またはエポキシ）で固定し、カメラと一体で動くようにします。

## セットアップ（Pi）

1. Raspberry Pi Imager で **Raspberry Pi OS Lite (64-bit)** を書き込む（ホスト名、ユーザー、Wi-Fi、SSH、国 JP を設定）
2. SPI を有効化してパッケージを入れる
   ```sh
   sudo raspi-config nonint do_spi 0
   sudo apt install -y python3-spidev
   ```
3. MediaMTX（linux arm64）を `/home/user/` に展開し、`mediamtx.yml` の末尾を `pi/mediamtx/mediamtx-paths.yml` の内容に置き換える。上のほうの `writeQueueSize` は `4096` にする
4. スクリプトを配置
   ```sh
   cp pi/imu_sender.py pi/imu_web.py /home/user/
   ```
5. 個人設定（秘密情報）を作る — **リポジトリには入れない**
   ```sh
   sudo cp pi/config.env.example /etc/wireless-action-cam.env
   sudo chmod 600 /etc/wireless-action-cam.env
   sudo nano /etc/wireless-action-cam.env   # IMU_HOST, NTFY_TOPIC を記入
   ```
6. サービス・ネットワーク設定を配置
   ```sh
   sudo cp pi/systemd/*.service /etc/systemd/system/
   sudo cp pi/network/90-notify-ip /etc/NetworkManager/dispatcher.d/
   sudo cp pi/network/wifi-powersave-off.conf /etc/NetworkManager/conf.d/
   sudo cp pi/sysctl/90-udp-buffer.conf /etc/sysctl.d/ && sudo sysctl --system
   sudo systemctl daemon-reload
   sudo systemctl enable --now mediamtx imu-web
   ```
   ※ サービスはユーザー名 `user` 前提です。違う場合は書き換えてください。
7. 出先用の Wi-Fi（テザリング等）を追加登録（パスワードは対話入力）
   ```sh
   sudo pi/network/add-wifi.sh tethering "<SSID>" 0
   ```

## 使い方

- ブラウザ：`http://<PiのIP>:8080`（起動後3秒はカメラを動かさない＝ゼロ点補正）
- ntfy アプリで `NTFY_TOPIC` を購読しておくと、接続時に URL が通知される
- PC の補正ツール
  ```sh
  pip install -r pc/requirements.txt
  python pc/gyro_stab_pc.py --rtsp rtsp://<PiのIP>:8554/cam
  ```
  受信 PC のファイアウォールで UDP 9000 の受信を許可してください。

## 秘密情報の扱い

Wi-Fi の SSID・パスワード、ntfy のトピック、IP アドレスはリポジトリに含めません。

- Wi-Fi：Imager の設定と `add-wifi.sh`（対話入力）で Pi 内にのみ保存
- IMU 送信先・ntfy トピック：`/etc/wireless-action-cam.env`（`.gitignore` 対象）

## 状態

試作段階です。ケース、揺れ補正の確定、遅延・稼働時間の実測は未完了。詳細は `docs/specification.md` を参照してください。
