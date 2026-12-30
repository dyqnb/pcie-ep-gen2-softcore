//-----------------------------------------------------------------------------
// ila_link_stub.v -- ILA IP 仿真替身 (端口宽度与 make_proj.tcl 生成的一致:
// 8 探针 6/16/18/18/10/16/40/32 bit, 深度无关)
// 仿真 pcie_ep_top 时顶替 ila_link, 免去为仿真生成 ILA IP 输出产物。
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module ila_link (
    input wire        clk,
    input wire [5:0]  probe0,
    input wire [15:0] probe1,
    input wire [17:0] probe2,
    input wire [17:0] probe3,
    input wire [9:0]  probe4,
    input wire [15:0] probe5,
    input wire [39:0] probe6,
    input wire [31:0] probe7
);

endmodule
