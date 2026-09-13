#!/bin/bash
# deploy_petalinux_net.sh - live deploy of the customized PetaLinux build to the
# running board over the network (no card removal):
#   * FAT partition: back up & replace image.ub + boot.scr  (BOOT.BIN left as-is
#     - the working bootgen-repackaged one is already on the card)
#   * running rootfs: install pdp11_reset.sh to /usr/bin, IF it still exists
#     in scripts/ - it was superseded by pdp11-hostd's own reset (the REST
#     /reset route, the panel's RESET key, and the init script's -r), so a
#     tree without it is the normal case now, not an error.
# The rootfs PARTITION is not re-extracted (can't, it's the live root).
set -e
D=/home/richard/Xilinx/Projects/PDP2011_Zync7010/deploy
RESET=/home/richard/Xilinx/Projects/PDP2011_Zync7010/scripts/pdp11_reset.sh
# Board address. The board has moved before (was 192.168.10.192); override
# without editing:  BOARD=petalinux@<ip> ./scripts/<script>
BOARD=${BOARD:-petalinux@192.168.10.185}
PW=123456
B=/run/media/BOOT-mmcblk0p1
SSHOPT="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=10"

for f in "$D/image.ub" "$D/boot.scr"; do
  [ -f "$f" ] || { echo "ERROR: missing $f"; exit 1; }
done
COPY="$D/image.ub $D/boot.scr"
if [ -f "$RESET" ]; then
  COPY="$COPY $RESET"
else
  echo "note: $RESET not present - skipping the reset helper (superseded by pdp11-hostd)"
fi
UB_MD5=$(md5sum "$D/image.ub" | awk '{print $1}')
echo "local image.ub md5=$UB_MD5 size=$(stat -c%s "$D/image.ub")"

echo "### copying files to board /tmp ..."
sshpass -p "$PW" scp $SSHOPT $COPY "$BOARD:/tmp/"

echo "### backup + replace on FAT, install reset script (sudo) ..."
sshpass -p "$PW" ssh $SSHOPT "$BOARD" "echo $PW | sudo -S sh -c '
  cp -f $B/image.ub  $B/image.ub.bak  2>/dev/null || true
  cp -f $B/boot.scr  $B/boot.scr.bak  2>/dev/null || true
  cp -f /tmp/image.ub $B/image.ub
  cp -f /tmp/boot.scr $B/boot.scr
  [ -f /tmp/pdp11_reset.sh ] && { cp -f /tmp/pdp11_reset.sh /usr/bin/pdp11_reset.sh; chmod 755 /usr/bin/pdp11_reset.sh; }
  sync
  echo ---- FAT after ----; ls -la $B
  echo ---- on-card image.ub md5 ----; md5sum $B/image.ub
'" 2>&1 | grep -v "Warning: Permanently"

echo "### expected image.ub md5 = $UB_MD5"
echo "Done. Reboot the board to boot the customized image (reserved-memory + EXT4 SD rootfs)."
