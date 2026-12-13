#!/bin/sh
# Wi-Fi 接続先を「追加」登録する（既存の接続は消さない・その場で切り替えない）
# 使い方: sudo ./add-wifi.sh <接続名> <SSID> [優先度]
#   パスワードは対話で入力（履歴に残さない）
set -e
NAME="$1"; SSID="$2"; PRIO="${3:-0}"
[ -n "$NAME" ] && [ -n "$SSID" ] || { echo "usage: $0 <name> <ssid> [priority]"; exit 1; }
printf "Password for %s: " "$SSID"; stty -echo; read PSK; stty echo; echo
nmcli con add type wifi ifname wlan0 con-name "$NAME" ssid "$SSID" \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PSK" \
  connection.autoconnect yes connection.autoconnect-priority "$PRIO"
