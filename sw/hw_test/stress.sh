#!/bin/sh
# stress.sh - 连续 4KB DMA+MSI 回环压测，统计失败与中断
#
# 用法：sudo sh stress.sh [次数] [速率 2.5|5]
#   默认 400 次、保持当前速率。
#
# 依赖：sw/test.sh、pcie_ep_dma.ko 已加载、/proc/interrupts 可读。
set -u
N=${1:-400}
SPEED=${2:-}
RP_BDF=${RP_BDF:-00:01.0}
EP_BDF=${EP_BDF:-01:00.0}

if [ "$(id -u)" -ne 0 ]; then
  echo "请用 root 运行（sudo sh $0）" >&2
  exit 1
fi

if [ "$SPEED" = "2.5" ]; then
  setpci -s "$RP_BDF" 0xd0.w=0x0001
  setpci -s "$RP_BDF" 0xb0.w=0x0020
  sleep 3
elif [ "$SPEED" = "5" ]; then
  setpci -s "$RP_BDF" 0xd0.w=0x0002
  setpci -s "$RP_BDF" 0xb0.w=0x0020
  sleep 3
fi

echo "== 链路 =="
lspci -vv -s "$EP_BDF" 2>/dev/null | grep -E 'LnkSta:'

IRQ=$(dmesg | grep -o 'irq=[0-9]*' | tail -1 | cut -d= -f2)
if [ -n "${IRQ:-}" ] && [ -r /proc/interrupts ]; then
  BEFORE=$(grep -w "$IRQ" /proc/interrupts | awk '{s=0; for(i=2;i<=NF-2;i++) s+=$i; print s}')
else
  BEFORE=0
fi

P=0; F=0; FF=""
T0=$(date +%s)
for i in $(seq 1 "$N"); do
  R=$(sh ./test.sh 4096 2>&1 | grep -E '^PASS|^FAIL' | head -1)
  case "$R" in
    PASS*) P=$((P+1));;
    *)     F=$((F+1)); [ -z "$FF" ] && FF="i=$i $R";;
  esac
  [ $((i % 100)) -eq 0 ] && echo "  i=$i pass=$P fail=$F t=$(( $(date +%s) - T0 ))s"
done

if [ -n "${IRQ:-}" ] && [ -r /proc/interrupts ]; then
  AFTER=$(grep -w "$IRQ" /proc/interrupts | awk '{s=0; for(i=2;i<=NF-2;i++) s+=$i; print s}')
  DELTA=$((AFTER-BEFORE))
else
  DELTA="?"
fi

echo "STRESS: pass=$P fail=$F elapsed=$(( $(date +%s) - T0 ))s irq_delta=$DELTA firstfail=[$FF]"
lspci -vv -s "$EP_BDF" 2>/dev/null | grep -E 'LnkSta:|DevSta:'
[ "$F" -eq 0 ] && exit 0 || exit 2
