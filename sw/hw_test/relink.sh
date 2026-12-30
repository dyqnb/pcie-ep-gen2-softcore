#!/bin/sh
# relink.sh - 根端口重新训练 + 重新枚举 EP（Linux / setpci）
#
# 用途：v1.6 掉链后软件自恢复；或 JTAG 烧写后让主机重新枚举。
# 需 root 权限执行。
#
# 可通过环境变量覆盖：
#   RP_BDF   根端口 BDF（默认 00:01.0）
#   EP_BDF   EP BDF（默认 01:00.0）
#   BAR0/BAR1 重新分配的非预取内存基址（默认取当前值，若为 0 则不改）
#
set -u
RP_BDF=${RP_BDF:-00:01.0}
EP_BDF=${EP_BDF:-01:00.0}

if [ "$(id -u)" -ne 0 ]; then
  echo "请用 root 运行（sudo sh $0）" >&2
  exit 1
fi

echo "== 1. 卸驱动/摘设备 =="
rmmod pcie_ep_dma 2>/dev/null
if [ -e "/sys/bus/pci/devices/0000:$EP_BDF/remove" ]; then
  echo 1 > "/sys/bus/pci/devices/0000:$EP_BDF/remove" 2>/dev/null
fi

echo "== 2. 根端口 Link Disable -> Enable =="
setpci -s "$RP_BDF" 0xb0.w=0x0010
sleep 2
setpci -s "$RP_BDF" 0xb0.w=0x0000
sleep 3

echo "== 3. 重新扫描 =="
echo 1 > /sys/bus/pci/rescan
sleep 3

echo "== 4. 结果 =="
lspci -s "$EP_BDF" || { echo "EP 不可见"; exit 2; }
lspci -vv -s "$EP_BDF" 2>/dev/null | grep -E 'LnkSta:|LnkCtl2:'
lspci -vv -s "$RP_BDF" 2>/dev/null | grep -E 'LnkSta:'

# 可选：重新分配 BAR（当 BIOS/内核没有自动分配时）
if [ "${BAR0:-}" != "" ]; then
  setpci -s "$EP_BDF" 0x10.l="$BAR0"
fi
if [ "${BAR1:-}" != "" ]; then
  setpci -s "$EP_BDF" 0x14.l="$BAR1"
fi

echo "== 5. 加载驱动（当前目录需有 .ko） =="
if [ -f ./pcie_ep_dma.ko ]; then
  insmod ./pcie_ep_dma.ko && echo "insmod OK"
  dmesg | tail -5
else
  echo "未找到 ./pcie_ep_dma.ko，请手动 insmod"
fi
