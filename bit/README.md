# 已验证比特流

| 文件 | 说明 |
|---|---|
| `pcie_ep_top.bit` | XC7A35T-FGG484-2，v1.6（work_v25i，RTL_VERSION=0x28） |
| `pcie_ep_top.ltx` | ILA 探针定义（Vivado 2019.1，8 探针） |
| `SHA256SUMS.txt` | 上述文件的 SHA256 |

- 构建：Vivado 2019.1，`PCIE_WORK=work_v25i`，`run.bat bit`
- 时序：WNS +0.016ns / WHS +0.048ns / WPWS +0.970ns
- 资源：LUT 10215 (49.11%)、FF 11960 (28.75%)、BRAM 23.5/50、DSP 0（含 ILA）
- 已验证：
  - `rtl_ver=00000028`、`selftest OK`、`MSI self-test OK`；
  - 2.5G 400 次、5G 400 + 2000 + 5000 次 4KB DMA+MSI 全 PASS；
  - 5G↔2.5G 双向切速各 100 次 PASS；
  - 拆链/重训/重枚举 3 轮全部自恢复，无需重烧。

## 烧写（Vivado Hardware Manager）

1. 打开 Vivado 2019.1 → Open Hardware Manager。
2. Open Target → Auto Connect（`localhost:3121`）。
3. 选 `xc7a35t_0` → Program Device → 选 `pcie_ep_top.bit`。
4. 烧完后 `led_link` 常亮表示进 L0；主机 `lspci` 应能看到 `10ee:8010`（当前 VID/DID）。

## 烧写（Tcl）

```tcl
open_hw
connect_hw_server -url localhost:3121
open_hw_target
current_hw_device [lindex [get_hw_devices] 0]
set_property PROGRAM.FILE {<本目录>/pcie_ep_top.bit} [current_hw_device]
program_hw_devices [current_hw_device]
```

> 注意：Vivado 2019.1 的批处理/attach 环境可能只有 `open_hw`，没有
> `open_hw_manager`；用 `open_hw` 即可。

## 注意

- `.bit` **掉电即丢**；上电自启动需烧 SPI Flash（见 `../docs/08_软核使用文档.md` 第 8 节）。
- **上电顺序**：建议主机先启动，再 JTAG 配置 FPGA，然后做一次链路重训 + rescan；
  FPGA 空卡冷启动时个别 BIOS 可能枚举不到设备（见 `../docs/08_软核使用文档.md` 8.3）。
- 主机若因掉链路看不到设备（v1.6 起可软件恢复）：
  ```sh
  sudo rmmod pcie_ep_dma
  sudo sh -c 'echo 1 > /sys/bus/pci/devices/0000:01:00.0/remove'
  sudo setpci -s 00:01.0 0xb0.w=0x0010; sleep 2; sudo setpci -s 00:01.0 0xb0.w=0x0000
  sudo sh -c 'echo 1 > /sys/bus/pci/rescan'
  ```
  完整步骤见 `../docs/08_软核使用文档.md` 8.3。
- ILA 使用：`pcie_ep_top.ltx` 与 `.bit` 必须同一构建；打开 Hardware Manager 后
  会自动匹配 `hw_ila_1`，探针说明见 `../docs/07_测试文档.md` 第 7 节。
