#!/bin/bash
# Garden side: stage a deploy bundle on the VENTUNO Q and (optionally) install it into the two
# paths the Zephyr entries use. Every board command goes through vq_lock.sh.
#   zap_board_install.sh check   <bundle>   # read-only: RAM-log region facts, current install, grubenv
#   zap_board_install.sh install <bundle>   # copy, verify SHA256SUMS, replace /boot/zap/*.efi and
#                                           # /boot/grub/custom.cfg (nothing else), print the result
# Never reboots, never runs grub-reboot / update-grub, never touches grub.cfg, grubenv or the ESP.
set -euo pipefail
MODE=${1:?check|install}; B=$(readlink -f "${2:?bundle dir}")
LOCK=${VQ_LOCK:?set VQ_LOCK to the board lock script}
STAGE=/home/arduino/vq/zap_stage_$(date +%Y%m%d_%H%M%S)
case $MODE in
check)
  $LOCK zap_check 'bash -s' <<'EOF'
echo == config; grep -E "CONFIG_(STRICT_DEVMEM|IO_STRICT_DEVMEM|PROC_KCORE|PROC_PAGE_MONITOR|INIT_ON_ALLOC_DEFAULT_ON|INIT_ON_FREE_DEFAULT_ON|PAGE_POISONING|PSTORE|PSTORE_RAM|PSTORE_EFI)=" /boot/config-$(uname -r)
echo == pstore; ls -la /sys/fs/pstore; ls /sys/module | grep -E "ramoops|pstore|efi_pstore"; cat /sys/module/ramoops/parameters/mem_address 2>/dev/null
echo == ramoops-dt; ls /proc/device-tree/reserved-memory | grep -i -E "ramoops|pstore|log"
echo == iomem; sudo grep -E "^ *(a00000000|c0000000|9c600000)" /proc/iomem
echo == install; ls -la /boot/zap /boot/grub/custom.cfg 2>&1; sudo sha256sum /boot/zap/*.efi /boot/grub/custom.cfg 2>&1
echo == grubenv; sudo grub-editenv list; grep -nE "set default|timeout" /boot/grub/grub.cfg | head
echo == boots; journalctl --list-boots --no-pager | tail -4; uptime
echo == ramlog; for a in 0xa04000000 0xc4000000; do sudo python3 - "$a" <<'PY'
import struct,sys
a=int(sys.argv[1],0)
f=open("/proc/kcore","rb"); eh=f.read(64); off,=struct.unpack_from("<Q",eh,32); es,n=struct.unpack_from("<HH",eh,54)
f.seek(off); ph=f.read(es*n)
for i in range(n):
    t,_,o,v,p,fs,ms,_=struct.unpack_from("<IIQQQQQQ",ph,i*es)
    if t==1 and p!=2**64-1 and p<=a<p+fs:
        f.seek(o+a-p); d=f.read(64); print(hex(a),"kcore ok, header:",d[:8],struct.unpack_from("<IIIII",d,8)); break
else: print(hex(a),"not in a kcore RAM segment")
k=open("/proc/kpageflags","rb"); k.seek((a//4096)*8); r=k.read(512*8)
fl=[struct.unpack_from("<Q",r,8*i)[0] for i in range(512)]
print(hex(a),"pages with flags (in use) %d/512, buddy-free heads %d"%(sum(1 for x in fl if x and not x&1024),sum(1 for x in fl if x&1024)))
PY
done
EOF
  cat "${VQ_LOG_DIR:?set VQ_LOG_DIR}/zap_check.log"
  ;;
install)
  (cd "$B" && sha256sum -c --quiet SHA256SUMS)
  # copy through the lock too (tar over the locked ssh session's stdin)
  tar -C "$B" -cf - zap tools custom.cfg SHA256SUMS | $LOCK zap_stage "mkdir -p $STAGE && tar -C $STAGE -xf - && ls -la $STAGE"
  $LOCK zap_install "cd $STAGE && sha256sum -c SHA256SUMS && sudo install -d -m 755 /boot/zap && sudo install -m 644 zap/*.efi /boot/zap/ && sudo install -m 644 custom.cfg /boot/grub/custom.cfg && sudo grub-script-check /boot/grub/custom.cfg && echo custom.cfg syntax ok && sudo sha256sum /boot/zap/*.efi /boot/grub/custom.cfg && sudo grub-editenv list && echo STAGE=$STAGE"
  cat "${VQ_LOG_DIR:?set VQ_LOG_DIR}/zap_install.log"
  ;;
esac
