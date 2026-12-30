#!/bin/sh
# test.sh -- pcie_ep_dma 上板验证 (内存->设备->内存 回环)
#
# 设备侧: m_axis 直连 4KB 回环缓冲, s_axis 从该缓冲读出
#   write(fd) = 主机内存 -> 设备缓冲 (DMA 读)
#   read(fd)  = 设备缓冲 -> 主机内存 (DMA 写)
# 所以 "先 write 再 read" 就是一次内存-设备-内存 搬运, 数据应完全一致。
#
# 用法: sudo sh test.sh [字节数]     默认 4096; 需 4 字节对齐且 <= 4096
set -e

DEV=/dev/pcie_ep_dma
N=${1:-4096}

[ -e "$DEV" ] || { echo "缺少 $DEV (驱动没加载?)"; exit 1; }
case "$N" in
    ''|*[!0-9]*) echo "长度必须是十进制数字: $N"; exit 1 ;;
esac
if [ "$N" -lt 4 ] || [ "$N" -gt 4096 ] || [ $((N % 4)) -ne 0 ]; then
    echo "长度需为 4..4096 且 4 字节对齐: $N"; exit 1
fi

# 临时目录: 部分系统的 /tmp 不可写(只读挂载/受限), 依次回退
WORK=
for d in "${TMPDIR:-}" /tmp /var/tmp "$PWD"; do
    [ -n "$d" ] && [ -d "$d" ] || continue
    if W=$(mktemp -d "$d/ep_dma.XXXXXX" 2>/dev/null); then WORK=$W; break; fi
done
[ -n "$WORK" ] || { echo "没有可写的临时目录, 请用 TMPDIR=<可写目录> 指定"; exit 1; }
trap 'rm -rf "$WORK"' EXIT INT TERM

SRC="$WORK/src.bin"
DST="$WORK/dst.bin"

echo "=== 1) 驱动自检日志 (probe 时自动跑的 1KB 回环比对) ==="
dmesg 2>/dev/null | grep -E "pcie_ep_dma|selftest" | tail -6 || true

echo "=== 2) 用户态: 生成 $N 字节递增数据 -> 写入设备 (临时目录 $WORK) ==="
python3 - "$N" > "$SRC" <<'PY'
import sys, struct
n = int(sys.argv[1])
sys.stdout.buffer.write(b''.join(struct.pack('<I', 0x20000000 + i) for i in range(0, n, 4)))
PY
dd if="$SRC" of="$DEV" bs="$N" count=1 || {
    echo "写入失败 (host->device, dir=0)"; dmesg 2>/dev/null | tail -20; exit 1;
}
echo "写入完成 ($N 字节)"

echo "=== 3) 从设备读回 $N 字节 ==="
dd if="$DEV" of="$DST" bs="$N" count=1 || {
    echo "读取失败 (device->host, dir=1)"; dmesg 2>/dev/null | tail -20; exit 1;
}
echo "读取完成 ($N 字节)"

echo "=== 4) 比对 ==="
if cmp -s "$SRC" "$DST"; then
    echo "PASS: $N 字节 内存->设备->内存 数据一致"
    if command -v hexdump >/dev/null 2>&1; then hexdump -C "$DST" | head -3; fi
else
    echo "FAIL: 数据不一致"
    cmp -l "$SRC" "$DST" | head -10 || true
    exit 1
fi
