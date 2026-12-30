#!/usr/bin/env python3
"""gen_lfsr_par.py -- 生成 mac_lfsr_par.vh: PCIe 解扰 LFSR 的并行 (前瞻) 线性函数。

frame_dec 原始单步 (Galois 推进, 每 8b/10b 符号 8 步):
    lfsr = {lfsr[14:5], lfsr[4]^lfsr[15], lfsr[3]^lfsr[15],
            lfsr[2]^lfsr[15], lfsr[1], lfsr[0], lfsr[15]};
每步都是 GF(2) 线性映射, 故 "推进 N 步" 是 16x16 常量矩阵, 每个输出位是输入位的
异或树。这里按基向量逐位数值计算 (不依赖符号化简), 输出显式异或表达式。

输出:
  lfsr_x0..x3(s)   : 推进 0/8/16/24 步后用于解扰的字节 {s[8],s[9],...,s[15]}
  lfsr_adv1..4(s)  : 推进 8/16/24/32 步后的 16 位状态
  LFSR_KX0..3      : COM 复位态 FFFF 推进 0/8/16/24 步的解扰字节 (常量)
  LFSR_K16_0..3    : COM 复位态 FFFF 推进 0/8/16/24 步的 16 位状态 (常量)
用法: python gen_lfsr_par.py <输出路径>
"""
import sys

def step(v):
    o = 0
    for i in range(6, 16):                 # new[15:6] = old[14:5]
        if (v >> (i - 1)) & 1:
            o |= 1 << i
    if ((v >> 4) ^ (v >> 15)) & 1: o |= 1 << 5
    if ((v >> 3) ^ (v >> 15)) & 1: o |= 1 << 4
    if ((v >> 2) ^ (v >> 15)) & 1: o |= 1 << 3
    if (v >> 1) & 1: o |= 1 << 2
    if (v >> 0) & 1: o |= 1 << 1
    if (v >> 15) & 1: o |= 1
    return o

def adv(v, n):
    for _ in range(n):
        v = step(v)
    return v

def masks(nsteps):
    """masks[b] = 16 位掩码: 输入位 i 置位 <=> 输出位 b 依赖输入位 i (推进 nsteps 步)"""
    m = [0] * 16
    for i in range(16):
        r = adv(1 << i, nsteps)
        for b in range(16):
            if (r >> b) & 1:
                m[b] |= 1 << i
    return m

def xor_expr(mask, name):
    bits = [f"{name}[{i}]" for i in range(16) if (mask >> i) & 1]
    return " ^ ".join(bits) if bits else "1'b0"

def main(out):
    L = []
    L.append("//-----------------------------------------------------------------------------")
    L.append("// mac_lfsr_par.vh -- PCIe 解扰 LFSR 的并行前瞻函数 (脚本生成的 GF(2) 线性展开)")
    L.append("//   由 tools/gen_lfsr_par.py 生成, 勿手改。与 frame_dec 旧串行实现逐拍对拍验证。")
    L.append("//   lfsr_xN(s): 状态 s 再推进 8N 步后的解扰字节 {s[8],s[9],...,s[15]}")
    L.append("//   lfsr_advN(s): 状态 s 再推进 8N 步后的 16 位状态")
    L.append("//-----------------------------------------------------------------------------")
    for a in range(4):
        L.append(f"function [7:0] lfsr_x{a};")
        L.append("    input [15:0] s;   reg [7:0] o;")
        L.append("    begin")
        for b in range(8):
            L.append(f"        o[{b}] = {xor_expr(masks(8*a)[15-b], 's')};")
        L.append("        lfsr_x%d = o;" % a)
        L.append("    end")
        L.append("endfunction")
    for a in range(1, 5):
        L.append(f"function [15:0] lfsr_adv{a};")
        L.append("    input [15:0] s;   reg [15:0] o;")
        L.append("    begin")
        m = masks(8 * a)
        for b in range(16):
            L.append(f"        o[{b}] = {xor_expr(m[b], 's')};")
        L.append("        lfsr_adv%d = o;" % a)
        L.append("    end")
        L.append("endfunction")
    # COM 复位态常量
    for a in range(4):
        s = adv(0xFFFF, 8 * a)
        xb = 0
        for b in range(8):
            if (s >> (15 - b)) & 1:
                xb |= 1 << b
        L.append(f"localparam [7:0]  LFSR_KX{a}  = 8'h{xb:02X};   // FFFF 推进 {8*a} 步后的解扰字节")
    for a in range(4):
        s = adv(0xFFFF, 8 * a)
        L.append(f"localparam [15:0] LFSR_K16_{a} = 16'h{s:04X};   // FFFF 推进 {8*a} 步后的状态")
    open(out, "w", newline="\n").write("\n".join(L) + "\n")
    print("wrote", out, "lines", len(L))

if __name__ == "__main__":
    main(sys.argv[1])
