#!/usr/bin/env bash
# One-time Ubuntu setup for fr5_ft_drag.py / fr5_latency.py / alrobot_ft.py
#   run from the folder that holds the scripts:   sudo bash setup_ubuntu.sh
# Does: serial-port permission, FTDI 1 ms latency (udev), real-time priority limits,
#       Python venv with numpy + pyserial. Does NOT touch the network (see notes at the end).
set -e
if [ "$(id -u)" -ne 0 ]; then echo "run with sudo:  sudo bash setup_ubuntu.sh"; exit 1; fi
U=${SUDO_USER:-$USER}
DIR=$(cd "$(dirname "$0")" && pwd)

echo "[1/5] serial port access: $U -> group dialout"
usermod -aG dialout "$U"

echo "[2/5] FTDI USB-serial latency 1 ms (default 16 ms would cap the sensor at ~60 Hz)"
cat > /etc/udev/rules.d/99-ftdi-low-latency.rules <<'EOF'
# AL.Robot FTR-300 USB box (FTDI): hand short replies on after 1 ms instead of 16 ms
ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"
EOF
udevadm control --reload-rules
for f in /sys/bus/usb-serial/devices/*/latency_timer; do [ -e "$f" ] && echo 1 > "$f" && echo "  $f = 1"; done

echo "[3/5] real-time priority allowed for group realtime (rtprio 95, memlock unlimited)"
groupadd -f realtime
usermod -aG realtime "$U"
cat > /etc/security/limits.d/99-realtime.conf <<'EOF'
@realtime   -   rtprio    95
@realtime   -   memlock   unlimited
EOF

echo "[4/5] Python venv in $DIR/.venv (numpy, pyserial)"
apt-get install -y python3-venv >/dev/null
sudo -u "$U" python3 -m venv "$DIR/.venv"
sudo -u "$U" "$DIR/.venv/bin/pip" install -q --upgrade pip numpy pyserial

echo "[5/5] kernel"
if [ "$(cat /sys/kernel/realtime 2>/dev/null)" = "1" ] || uname -v | grep -q PREEMPT_RT; then
  echo "  $(uname -r): PREEMPT_RT real-time kernel OK"
else
  echo "  $(uname -r): not the real-time kernel. Scripts still run, with more timing jitter."
  echo "  To get it (22.04/24.04 LTS, free for personal use):"
  echo "    sudo pro attach <token from ubuntu.com/pro>"
  echo "    sudo pro enable realtime-kernel   # then reboot"
fi

cat <<EOF

Done. LOG OUT AND BACK IN (or reboot) so the new groups apply, then check:
  groups        -> contains dialout realtime
  ulimit -r     -> 95

Network to the FR5 (once): wired port with a fixed address, no gateway
  nmcli device                                        # find the wired port, e.g. enp3s0
  sudo nmcli con add type ethernet ifname enp3s0 con-name fr5 \\
       ipv4.method manual ipv4.addresses 192.168.58.10/24 ipv6.method disabled
  sudo nmcli con up fr5
  ping 192.168.58.2

Run (from $DIR):
  .venv/bin/python alrobot_ft.py --stats 3     # sensor ~500 Hz?
  .venv/bin/python fr5_check.py                # robot connection
  .venv/bin/python fr5_latency.py              # compare with Windows (~65 ms)
  .venv/bin/python fr5_ft_drag.py
EOF
