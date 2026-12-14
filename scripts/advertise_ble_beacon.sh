#!/usr/bin/env bash
# Make a Linux computer with BlueZ advertise as a BLE beacon until stopped (Ctrl+C) or for SECONDS.
#   scripts/advertise_ble_beacon.sh [NAME] [SECONDS]
# The advertisement uses the adapter's public address, which does not change, so map the
# beacon by address in ble_beacons.json (`bluetoothctl show` prints it). The name is not in
# every received packet. Advertising stops when bluetoothctl exits.
set -euo pipefail
NAME="${1:-beacon-01}"; SECONDS_TO_RUN="${2:-3600}"
command -v bluetoothctl >/dev/null || { echo 'bluetoothctl not found (install BlueZ)' >&2; exit 2; }
bluetoothctl show | grep -q 'Powered: yes' || { echo 'Bluetooth is off: run bluetoothctl power on' >&2; exit 2; }
echo "Advertising as $NAME every 100 ms from $(bluetoothctl show | awk '/^Controller/{print $2; exit}') for up to $SECONDS_TO_RUN s. Ctrl+C stops."
{ printf 'menu advertise\nname %s\ninterval 100 100\nback\nadvertise peripheral\n' "$NAME"; sleep "$SECONDS_TO_RUN"; } | bluetoothctl >/dev/null
