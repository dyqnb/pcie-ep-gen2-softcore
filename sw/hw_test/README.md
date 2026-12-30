# _host 侧上板脚本（Linux）

本目录的脚本用于复现 v1.6 的上板验证。**不是驱动本身**，驱动在 `../`。

| 脚本 | 作用 |
|---|---|
| `relink.sh` | 根端口 Link Disable/Enable + rescan + 重新加载驱动；用于烧写后重新枚举或掉链自恢复 |
| `stress.sh [N] [2.5\|5]` | 连续 N 次 4KB DMA+MSI 回环，统计 PASS/FAIL 与中断增量 |
| `recover_test.sh [轮数] [每轮回环]` | 反复拆链/重训/重枚举/重载，验证自恢复 |

## 前置

1. 已加载 `pcie_ep_dma.ko`，`/dev/pcie_ep_dma` 存在；
2. `test.sh`（在上一级目录）可用；
3. 已安装 `pciutils`（`lspci`/`setpci`）；
4. 以 root 运行。

```sh
cd sw
make
sudo insmod pcie_ep_dma.ko
sudo sh hw_test/stress.sh 400 5      # 5G，400 次
sudo sh hw_test/recover_test.sh 3 50 # 3 轮自恢复
```

## 需要按本机修改的变量

脚本支持环境变量覆盖（默认值来自本次验证主机）：

| 变量 | 默认 | 说明 |
|---|---|---|
| `RP_BDF` | `00:01.0` | PCIe 根端口 BDF（`lspci` 里 EP 的上一级桥） |
| `EP_BDF` | `01:00.0` | EP 的 BDF（`lspci -nn | grep 10ee`） |
| `BAR0` / `BAR1` | 空 | 需要手动分配 BAR 时传入，如 `BAR0=0xdfb00000` |

> 根端口 Link 控制寄存器偏移（本机为 `0xb0`）随芯片组不同而变化，
> 请先用 `lspci -vv` 确认 `LnkCtl` 所在 capability 偏移。
> 找不到对应寄存器时，直接重启主机重新枚举也能恢复（但 FPGA 需重新配置）。

## 实测结果（v1.6）

- `stress.sh 400 2.5`：400/400 PASS；
- `stress.sh 400 5`：400/400 PASS；`stress.sh 5000 5`：5000/5000 PASS（359s）；
- `recover_test.sh 3 50`：3/3 轮恢复，150/150 PASS；
- 压测后 `DevSta: CorrErr- NonFatalErr- FatalErr-`。
