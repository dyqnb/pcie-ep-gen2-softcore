//-----------------------------------------------------------------------------
// tb_sym_mon.v -- PIPE 符号流解码监视器 (仅仿真)
//
// 把 PIPE 接口上的原始扰码符号流解码成可读事件：TS1/TS2(含字段)、EIOS、
// FTS、SKP 有序集、TLP/DLLP 帧、电气空闲进/出。
//
// 解扰使用独立的串行 Galois 单步实现 (不引用 RTL 的 pcie_scr_func.vh)，
// 因此本模块能从对端流中解出合法帧，本身即对 RTL 扰码函数的交叉验证。
//
// 规则依据 Spec 2.0: 4.2.2 (成帧) / 4.2.3 (扰码) / 4.2.4 (有序集) / 4.2.7 (SKP)
//
// 打印格式说明：
//   TS  : Link/Lane 列为 F7 表示 PAD(K23.7)；TC 为 Training Control 位图
//         {compliance_rx, dis_scramble, loopback, disable_link, hot_reset}
//   帧  : Kxx 为 K 码，其余为解扰后的数据字节
//   统计: stat_* 可由 TB 顶层读取用于判定
//-----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_sym_mon #(
    parameter         TAG         = "EP_RX",
    parameter integer MAX_FRAME_B = 32      // 每帧最多打印的字节数
) (
    input wire        clk,
    input wire        valid,
    input wire [31:0] data,               // Gen2: 每拍 4 符号
    input wire [3:0]  isk,
    input wire        elec_idle
);

    localparam [7:0] K_COM = 8'hBC, K_STP = 8'hFB, K_SDP = 8'h5C, K_END = 8'hFD,
                     K_EDB = 8'hFE, K_PAD = 8'hF7, K_SKP = 8'h1C, K_FTS = 8'h3C,
                     K_IDL = 8'h7C;
    localparam [7:0] TS1_ID = 8'h4A, TS1_ID_INV = 8'hB5, TS2_ID = 8'h45, TS2_ID_INV = 8'hBA;

    // 有序集跟踪状态
    localparam [2:0] OS_NONE = 3'd0,   // 数据/空闲
                     OS_PEND = 3'd1,   // 刚见到 COM，类型待定
                     OS_TS   = 3'd2,
                     OS_SKP  = 3'd3,
                     OS_EIOS = 3'd4,
                     OS_FTS  = 3'd5;

    // TS 类型码
    localparam [7:0] K_TS1 = 8'h11, K_TS1_INV = 8'h91, K_TS2 = 8'h22, K_TS2_INV = 8'h92;

    reg [15:0] lfsr;
    reg [2:0]  os;
    reg [4:0]  os_idx;
    reg [8:0]  ts_buf [0:15];

    // TS 汇总：内容不变只累计个数
    reg        ts_run;
    reg [7:0]  ts_kind_q, ts_link_q, ts_lane_q, ts_nfts_q, ts_rate_q, ts_tc_q;
    reg [39:0] ts_cnt_q;

    // 帧跟踪
    reg        in_frame;
    reg [8:0]  frame_buf [0:511];
    reg [9:0]  frame_len;

    // 统计 (供 TB 判定)
    integer stat_ts1, stat_ts2, stat_skp, stat_eios, stat_frame, stat_err;
    reg         sym_idle;
    reg         sym_err;
    integer err_printed;

    reg ei_q;

    // ------------------------------------------------------------------
    // LFSR 串行推进 8 步 (Galois 单步: b0<-b15, b3..b5 ^= b15, 其余左移)
    // ------------------------------------------------------------------
    task scr_advance;
        integer n;
        reg fb;
        begin
            for (n = 0; n < 8; n = n + 1) begin
                fb   = lfsr[15];
                lfsr = {lfsr[14:5], lfsr[4] ^ fb, lfsr[3] ^ fb, lfsr[2] ^ fb,
                        lfsr[1], lfsr[0], fb};
            end
        end
    endtask

    function [8*9:1] ts_name;      // 返回定宽字符串
        input [7:0] k;
        begin
            case (k)
                K_TS1     : ts_name = "TS1      ";
                K_TS1_INV : ts_name = "TS1(inv) ";
                K_TS2     : ts_name = "TS2      ";
                K_TS2_INV : ts_name = "TS2(inv) ";
                default   : ts_name = "TS?      ";
            endcase
        end
    endfunction

    function [7:0] ts_kind_of;     // 按符号 15 的标识判定 TS 类型
        input [8:0] s15;
        begin
            if      (s15[7:0] == TS1_ID)      ts_kind_of = K_TS1;
            else if (s15[7:0] == TS1_ID_INV)  ts_kind_of = K_TS1_INV;
            else if (s15[7:0] == TS2_ID)      ts_kind_of = K_TS2;
            else if (s15[7:0] == TS2_ID_INV)  ts_kind_of = K_TS2_INV;
            else                              ts_kind_of = 8'hEE;
        end
    endfunction

    task ts_flush;                  // 打印并结束当前累计中的 TS run
        begin
            if (ts_run) begin
                $display("[%t] %s TS : %s x%0d Link=%02X Lane=%02X NFTS=%02X RateId=%02X TC=%05b",
                         $time, TAG, ts_name(ts_kind_q), ts_cnt_q,
                         ts_link_q, ts_lane_q, ts_nfts_q, ts_rate_q, ts_tc_q);
            end
            ts_run   = 1'b0;
            ts_cnt_q = 40'd0;
        end
    endtask

    task report_ts;
        reg [7:0] kind;
        begin
            kind = ts_kind_of(ts_buf[15]);
            if (kind == K_TS1 || kind == K_TS1_INV) stat_ts1 = stat_ts1 + 1;
            else                                    stat_ts2 = stat_ts2 + 1;
            if (ts_run && kind == ts_kind_q && ts_buf[1][7:0] == ts_link_q &&
                ts_buf[2][7:0] == ts_lane_q && ts_buf[3][7:0] == ts_nfts_q &&
                ts_buf[4][7:0] == ts_rate_q && ts_buf[5][7:0] == ts_tc_q) begin
                ts_cnt_q = ts_cnt_q + 1;
            end else begin
                ts_flush;
                ts_run    = 1'b1;
                ts_kind_q = kind;
                ts_link_q = ts_buf[1][7:0];
                ts_lane_q = ts_buf[2][7:0];
                ts_nfts_q = ts_buf[3][7:0];
                ts_rate_q = ts_buf[4][7:0];
                ts_tc_q   = ts_buf[5][7:0];
                ts_cnt_q  = 40'd1;
            end
        end
    endtask

    task print_frame;
        integer n;
        begin
            if (frame_buf[0][7:0] == K_SDP) $write("[%t] %s DLLP (len=%0d):", $time, TAG, frame_len);
            else                            $write("[%t] %s TLP  (len=%0d):", $time, TAG, frame_len);
            n = 0;
            while (n < frame_len && n < MAX_FRAME_B) begin
                if (frame_buf[n][8]) $write(" K%02X", frame_buf[n][7:0]);
                else                 $write(" %02X",  frame_buf[n][7:0]);
                n = n + 1;
            end
            if (frame_len > MAX_FRAME_B) $write(" ...(+%0d)", frame_len - MAX_FRAME_B);
            $write("\n");
        end
    endtask

    task note_err;
        input [8*60:1] msg;
        begin
            stat_err = stat_err + 1;
            if (err_printed < 20) begin
                $display("[%t] %s ERR : %0s", $time, TAG, msg);
                err_printed = err_printed + 1;
            end
        end
    endtask

    // ------------------------------------------------------------------
    // 处理一个"非有序集"符号 (帧定界 / 空闲检查)
    // ------------------------------------------------------------------
    task handle_data;
        input [7:0] sym;
        input        k;
        input [7:0] d;
        begin
            if (k && (sym == K_STP || sym == K_SDP)) begin
                if (in_frame)
                    note_err("STP/SDP inside a frame - previous frame dropped");
                in_frame   = 1'b1;
                frame_len  = 10'd1;
                frame_buf[0] = {1'b1, sym};
            end else if (k && (sym == K_END || sym == K_EDB)) begin
                if (in_frame) begin
                    frame_buf[frame_len] = {1'b1, sym};
                    frame_len  = frame_len + 10'd1;
                    print_frame;
                    stat_frame = stat_frame + 1;
                end else begin
                    note_err("END/EDB without a frame");
                end
                in_frame = 1'b0;
            end else if (in_frame) begin
                if (frame_len < 10'd512) begin
                    frame_buf[frame_len] = {k, d};
                    frame_len  = frame_len + 10'd1;
                end
            end else begin
                // 逻辑空闲：解扰后必须为数据 00h (Spec 4.2.2)
                if (!k && (d == 8'h00)) sym_idle = 1'b1;
                else begin
                    sym_err = 1'b1;
                    if (err_printed < 60)
                        $display("[%t] %s BADSYM raw=%02x k=%b desc=%02x", $time, TAG, sym, k, d);
                end
            end
        end
    endtask

    // ------------------------------------------------------------------
    // 处理一个原始符号：解扰 + 有序集识别
    // ------------------------------------------------------------------
    task do_sym;
        input [7:0] sym;
        input        k;
        reg   [7:0] d;
        reg         is_com, is_skp;
        begin
            is_com = k && (sym == K_COM);
            is_skp = k && (sym == K_SKP);

            // ---- 解扰 (Spec 4.2.3) ----
            if (is_com) begin
                d    = sym;
                lfsr = 16'hFFFF;               // COM 初始化 LFSR
            end else if (is_skp) begin
                d = sym;                       // SKP：不推进
            end else begin
                // K 码、以及 COM 之后属于 TS 的符号不扰码
                if (k || (os == OS_TS) || (os == OS_PEND)) d = sym;
                else d = sym ^ {lfsr[8], lfsr[9], lfsr[10], lfsr[11],
                                lfsr[12], lfsr[13], lfsr[14], lfsr[15]};
                scr_advance;
            end

            if ($test$plusargs("QDBG"))
                $display("[%t] MONDEC: lfsr=%04h sym=%02x k=%b", $time, lfsr, sym, k);

            // ---- 有序集识别 (Spec 4.2.4) ----
            if (is_com) begin
                os     = OS_PEND;
                os_idx = 5'd0;
            end else if (os == OS_PEND) begin
                if (is_skp) begin
                    os = OS_SKP;
                    stat_skp = stat_skp + 1;
                end else if (k && (sym == K_IDL)) begin
                    os = OS_EIOS;
                    stat_eios = stat_eios + 1;
                    $display("[%t] %s EIOS", $time, TAG);
                end else if (k && (sym == K_FTS)) begin
                    os = OS_FTS;
                    $display("[%t] %s FTS", $time, TAG);
                end else if (k && (sym == K_STP || sym == K_SDP)) begin
                    os = OS_NONE;                       // TLP/DLLP 帧起始: 交帧定界
                    handle_data(sym, k, d);
                end else begin
                    os       = OS_TS;
                    os_idx   = 5'd2;
                    ts_buf[0] = {1'b1, K_COM};
                    ts_buf[1] = {k, sym};
                end
            end else if (os == OS_TS) begin
                ts_buf[os_idx] = {k, sym};
                os_idx = os_idx + 5'd1;
                if (os_idx == 5'd16) begin
                    report_ts;
                    os = OS_NONE;
                end
            end else if (os == OS_SKP) begin
                if (is_com) begin             // SKP 有序集后紧跟下一个有序集
                    os = OS_PEND; os_idx = 5'd0;
                end else if (!is_skp) begin   // SKP 有序集结束 (COM + 1..5 SKP)
                    os = OS_NONE;
                    handle_data(sym, k, d);
                end
            end else if (os == OS_EIOS) begin
                if (is_com) begin
                    os = OS_PEND; os_idx = 5'd0;
                end else if (!k) begin
                    os = OS_NONE;
                    handle_data(sym, k, d);
                end else if (sym != K_IDL) begin
                    os = OS_NONE;
                end
            end else if (os == OS_FTS) begin
                if (is_com) begin
                    os = OS_PEND; os_idx = 5'd0;
                end else if (!k) begin
                    os = OS_NONE;
                    handle_data(sym, k, d);
                end else if (sym != K_FTS) begin
                    os = OS_NONE;
                end
            end else begin
                handle_data(sym, k, d);
            end
        end
    endtask

    // ------------------------------------------------------------------
    // 主进程
    // ------------------------------------------------------------------
    initial begin
        lfsr = 16'hFFFF; os = OS_NONE; os_idx = 5'd0;
        ts_run = 1'b0; ts_cnt_q = 40'd0;
        ts_kind_q = 8'h00; ts_link_q = 8'h00; ts_lane_q = 8'h00; ts_nfts_q = 8'h00; ts_rate_q = 8'h00; ts_tc_q = 8'h00;
        in_frame = 1'b0; frame_len = 10'd0;
        stat_ts1 = 0; stat_ts2 = 0; stat_skp = 0; stat_eios = 0; stat_frame = 0; stat_err = 0;
        err_printed = 0;
        ei_q = 1'b1;
    end

    always @(posedge clk) begin
        if ($test$plusargs("QDBG") && $test$plusargs("RAWTX"))
            $display("[%t] MON%s: lfsr=%04h valid=%b ei=%b", $time, TAG, lfsr, valid, elec_idle);
        if (elec_idle && !ei_q) $display("[%t] %s ELECTRICAL IDLE enter", $time, TAG);
        if (!elec_idle && ei_q) $display("[%t] %s ELECTRICAL IDLE exit",  $time, TAG);
        ei_q = elec_idle;

        if (valid !== 1'b1) begin
            // 无有效数据：丢弃未完成的有序集 / 帧
            if (in_frame)
                $display("[%t] %s NOTE: frame truncated by link idle (len %0d)", $time, TAG, frame_len);
            ts_flush;
            os       = OS_NONE;
            in_frame = 1'b0;
        end else begin
            do_sym(data[ 7: 0], isk[0]);     // 低字节为先发符号
            do_sym(data[15: 8], isk[1]);
            do_sym(data[23:16], isk[2]);
            do_sym(data[31:24], isk[3]);
        end
    end

    // 供 TB 顶层在仿真结束前调用
    task summary;
        begin
            ts_flush;
            $display("[%t] %s SUMMARY: TS1x=%0d TS2x=%0d SKP_OS=%0d EIOS=%0d frames=%0d errors=%0d",
                     $time, TAG, stat_ts1, stat_ts2, stat_skp, stat_eios, stat_frame, stat_err);
        end
    endtask

endmodule
