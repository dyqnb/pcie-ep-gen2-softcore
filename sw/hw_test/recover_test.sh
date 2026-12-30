#!/bin/sh
# recover_test.sh - 反复「拆链 -> 重新训练 -> 重新枚举 -> 重载驱动 -> 回环」
# 用于验证掉链自恢复能力（v1.6 起无需重烧 FPGA）。
#
# 用法：sudo sh recover_test.sh [轮数] [每轮回环次数]
set -u
ROUNDS=${1:-3}
NPER=${2:-50}
RP_BDF=${RP_BDF:-00:01.0}
EP_BDF=${EP_BDF:-01:00.0}

if [ "$(id -u)" -ne 0 ]; then
  echo "请用 root 运行（sudo sh $0）" >&2
  exit 1
fi

ALLP=0; ALLF=0; BAD=0
for r in $(seq 1 "$ROUNDS"); do
  echo "===== ROUND $r ====="
  rmmod pcie_ep_dma 2>/dev/null
  [ -e "/sys/bus/pci/devices/0000:$EP_BDF/remove" ] && \
    echo 1 > "/sys/bus/pci/devices/0000:$EP_BDF/remove" 2>/dev/null
  setpci -s "$RP_BDF" 0xb0.w=0x0010
  sleep 2
  setpci -s "$RP_BDF" 0xb0.w=0x0000
  sleep 3
  echo 1 > /sys/bus/pci/rescan
  sleep 3

  if ! lspci -s "$EP_BDF" >/dev/null 2>&1; then
    echo "  EP NOT FOUND"
    BAD=$((BAD+1))
    continue
  fi

  lspci -vv -s "$EP_BDF" 2>/dev/null | grep -E 'LnkSta:' | sed 's/^/  /'
  insmod ./pcie_ep_dma.ko 2>/dev/null
  sleep 1
  dmesg | grep -oE 'rtl_ver=[0-9a-f]+|selftest OK|MSI self-test OK' | tr '\n' ' ' | sed 's/^/  driver: /'
  echo

  P=0; F=0
  for i in $(seq 1 "$NPER"); do
    R=$(sh ./test.sh 4096 2>&1 | grep -E '^PASS|^FAIL' | head -1)
    case "$R" in PASS*) P=$((P+1));; *) F=$((F+1));; esac
  done
  echo "  passes: $P/$NPER"
  ALLP=$((ALLP+P)); ALLF=$((ALLF+F))
done

echo "===== TOTAL: pass=$ALLP fail=$ALLF bad_rounds=$BAD ====="
[ "$BAD" -eq 0 ] && [ "$ALLF" -eq 0 ] && exit 0 || exit 2
