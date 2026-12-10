#!/bin/bash
# deploy_pdp11_hostd.sh - deploy a freshly built pdp11-hostd binary to the
# running board and restart it via the normal init script, so it comes back
# up exactly the way a real boot would: reading /srv/pdp11/diskd.conf for
# which disk images are loaded on which unit (RL0..RL3, RH0), falling back
# to the init script's seed images only if that config doesn't exist yet.
# See README "Swapping disks without a reboot" for what diskd.conf is.
#
# Requires: build_pdp11_hostd.sh already run (deploy/pdp11-hostd present).

set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
REPO="$(cd "$HERE/.." && pwd)"
BIN="$REPO/deploy/pdp11-hostd"
LOG=/var/log/pdp11-hostd.log

# Board address moves with DHCP; override without editing:
#   BOARD=petalinux@<ip> ./scripts/deploy_pdp11_hostd.sh
BOARD=${BOARD:-petalinux@192.168.10.185}
PW=123456
SSHOPT="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=10"

[ -f "$BIN" ] || { echo "ERROR: missing $BIN - run build_pdp11_hostd.sh first"; exit 1; }

echo "### copying $BIN to board (scp -O; plain scp/sftp is broken on the board)"
sshpass -p "$PW" scp -O $SSHOPT "$BIN" "$BOARD:/tmp/pdp11-hostd.new"

# NORESET=1: restart the daemon WITHOUT -r, so the PDP-11 keeps running.
# The init script's -r pulses the PDP-11 reset, which is right at boot but
# destroys a live guest session - and that makes iterating on the network port
# painful, because every deploy throws away the state you were trying to watch.
# The daemon detects a restart under a live guest on its own (it sees the port
# still RUNNING in the PL and raises USCI so the driver re-initialises), so
# skipping the reset is safe.
START_CMD="/etc/init.d/pdp11-hostd start"
if [ -n "${NORESET:-}" ]; then
  echo "### NORESET set - starting without -r (PDP-11 keeps running)"
  START_CMD="nohup /usr/bin/pdp11-hostd -l $LOG -c /srv/pdp11/diskd.conf >/dev/null 2>&1 &"
fi

echo "### install binary, restart the daemon"
sshpass -p "$PW" ssh $SSHOPT "$BOARD" "echo $PW | sudo -S bash -c '
  cp -f /tmp/pdp11-hostd.new /usr/bin/pdp11-hostd
  chmod 755 /usr/bin/pdp11-hostd
  # flush to the SD card now: a power cycle before writeback once left the
  # binary 0 bytes long and the board looking dead
  sync; sync
  md5sum /tmp/pdp11-hostd.new /usr/bin/pdp11-hostd
  rm -f $LOG

  # stop any running daemon. SIGTERM first, then SIGKILL - a daemon blocked in
  # the UIO read() ignores SIGTERM until an interrupt arrives, so -9 is needed
  # to guarantee it is gone before the init script starts a second one (double
  # -r = double reset + dueling daemons corrupt the image).
  kill \$(pidof pdp11-hostd) 2>/dev/null || true
  sleep 1
  kill -9 \$(pidof pdp11-hostd) 2>/dev/null || true
  sleep 1

  $START_CMD
  sleep 2
  echo --- running: ---
  ps w | grep [p]dp11-hostd | grep -v grep
  echo --- initial log: ---
  head -20 $LOG
  echo --- done ---
'" 2>&1 | grep -v 'Warning: Permanently'

echo
echo "Tail the log with:  tail -f /var/log/pdp11-hostd.log  (sudo)"
echo "PDP-11 console:     /dev/ttyUSB1 at 9600"
