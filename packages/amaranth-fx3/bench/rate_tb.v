`timescale 1ns/1ps
// rate_tb: throughput bench for FlatSlaveFifo32 on the data IN thread (FPGA -> FX3), against fx3_model.v with its USB
// drain model (USB_LAT / USB_CPW256: docs/PROTOCOL.md "DMA buffer count"). SPDX-License-Identifier: MIT
// The source plays a streaming design's IN traffic: back-to-back stream frames of S words (saturating, as a stream
// emitter with a full data FIFO) and, every TP clocks, one small control frame of T words that goes before the next
// stream frame (whole packets, control first). T = 0: no control frames. Run by bench/sim-rate.sh.
// Plusargs: +S=<words> (4008 = 4000 sc16 samples + 8), +T=<words> (6), +TP=<clocks> (5000 = a 50 us flush timeout),
// +SP=<clocks> (pace the stream: one frame per SP clocks, e.g. 6667 = 60 MS/s in 4000-sample chunks; 0 = saturating),
// +warm=<clocks>, +win=<clocks>. Paced: "S/s" below the pace means chunks the FPGA would drop (the owed count grows).
// Prints one line "RATE ..." with words/clock on the bus, stream frames per second (100 MHz bus), the FX3 buffers
// committed, the USB side's busy fraction and the bus master's state histogram (debug[3:0]).
module rate_tb;
    parameter DRX = 14, DTX = 14;
    parameter USB_LAT = 353, USB_CPW256 = 282, NBUF = 2;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst = 1;
    wire [31:0] gpif_d; wire [3:0] ctl;
    wire sloe, slrd, slwr, slcs, pktend; wire [1:0] fifoadr;
    reg [63:0] rx_tdata = 0; reg rx_tlast = 0, rx_tvalid = 0; wire rx_tready;
    wire [31:0] debug;
    fx3_slave_fifo32 #(.DATA_RX_FIFO_SIZE(DRX), .DATA_TX_FIFO_SIZE(DTX), .CTRL_RX_FIFO_SIZE(5), .CTRL_TX_FIFO_SIZE(5)) dut (
        .gpif_clk(clk), .gpif_rst(rst), .gpif_enb(1'b1), .gpif_d(gpif_d), .gpif_ctl(ctl),
        .sloe(sloe), .slrd(slrd), .slwr(slwr), .slcs(slcs), .pktend(pktend), .fifoadr(fifoadr),
        .fifo_clk(clk), .fifo_rst(rst),
        .tx_tdata(), .tx_tlast(), .tx_tvalid(), .tx_tready(1'b1),
        .rx_tdata(rx_tdata), .rx_tlast(rx_tlast), .rx_tvalid(rx_tvalid), .rx_tready(rx_tready),
        .ctrl_tdata(), .ctrl_tlast(), .ctrl_tvalid(), .ctrl_tready(1'b1),
        .resp_tdata(64'd0), .resp_tlast(1'b0), .resp_tvalid(1'b0), .resp_tready(),
        .debug(debug), .bus_error());
    fx3_model #(.SEED(3), .NBUF(NBUF), .USB_LAT(USB_LAT), .USB_CPW256(USB_CPW256), .QWORDS(1 << 16), .QBUFS(1 << 8)) fx3
        (.clk(clk), .fifoadr(fifoadr), .sloe(sloe), .slrd(slrd), .slwr(slwr), .slcs(slcs), .pktend(pktend), .d(gpif_d), .ctl(ctl));

    integer S = 4008, T = 6, TP = 5000, SP = 0, warm = 200000, win = 2000000;
    integer s_due = 0;                        // stream frames owed by the paced source (+SP)
    initial begin
        if (!$value$plusargs("SP=%d", SP)) SP = 0;
        if (!$value$plusargs("S=%d", S)) S = 4008;
        if (!$value$plusargs("T=%d", T)) T = 6;
        if (!$value$plusargs("TP=%d", TP)) TP = 5000;
        if (!$value$plusargs("warm=%d", warm)) warm = 200000;
        if (!$value$plusargs("win=%d", win)) win = 2000000;
    end
    // ---- source: packets of n words, two words per beat, first in [63:32]
    integer c = 0;
    integer n = 0, k = 0, tt = 0, seq = 0;
    reg kind = 0, t_due = 0;                  // kind 1 = control frame
    integer s_frames = 0, t_frames = 0;
    // Control word latency: from a small frame becoming due to (bus) its SID word on the bus and (host) the USB side
    // finishing the FX3 buffer that holds it (fx3_model's drain model). One frame tracked at a time.
    reg lat_wait = 0, usb_wait = 0; integer lat_t0 = 0, usb_target = 0, lat_n = 0, usb_n = 0;
    real lat_sum = 0, usb_sum = 0; integer lat_max = 0, usb_max = 0;
    function [31:0] wordv(input integer idx, input integer len, input integer sq, input knd);
        if (idx == 0) wordv = {4'd0, sq[11:0], len[13:0], 2'b00};
        else if (idx == 1) wordv = knd ? 32'hC0 : 32'hD0;
        else wordv = 32'hA5000000 | idx;
    endfunction
    always @(posedge clk) begin
        if (rst) begin n <= 0; tt <= 0; end
        else begin
            tt = tt + 1;
            if (SP > 0 && c % SP == 0) s_due = s_due + 1;
            if (T > 0 && tt >= TP) begin t_due = 1; tt = 0; if (!lat_wait && !usb_wait) begin lat_wait = 1; lat_t0 = c; end end
            if (rx_tvalid && rx_tready) begin
                k = k + 2;
                if (rx_tlast) begin
                    if (kind) t_frames = t_frames + 1; else s_frames = s_frames + 1;
                    n = 0;
                end
            end
            if (n == 0) begin                 // start the next packet
                if (t_due) begin kind = 1; n = T; t_due = 0; end
                else if (SP == 0 || s_due > 0) begin kind = 0; n = S; if (SP > 0) s_due = s_due - 1; end
                k = 0; seq = seq + 1;
            end
            rx_tvalid <= (n != 0);
            rx_tdata <= {wordv(k, n, seq, kind), wordv(k + 1, n, seq, kind)};
            rx_tlast <= (k + 2 >= n);
        end
    end
    // ---- measurement window
    integer wr_words = 0, commits0 = 0, s0 = 0, t0 = 0, busy0 = 0, i;
    integer st [0:15];
    initial for (i = 0; i < 16; i = i + 1) st[i] = 0;
    always @(posedge clk) begin
        c = c + 1;
        if (c == warm) begin
            commits0 = fx3.pktend_commits[0] + fx3.full_commits[0]; s0 = s_frames; t0 = t_frames;
            busy0 = fx3.usb_busy_clks[0];
        end
        if (lat_wait && !usb_wait && !slwr && fifoadr == 2'd1 && gpif_d == 32'hC0) begin
            lat_wait = 0; usb_wait = 1; usb_target = fx3.p_tail[0];
            if (c > warm) begin lat_n = lat_n + 1; lat_sum = lat_sum + (c - lat_t0); if (c - lat_t0 > lat_max) lat_max = c - lat_t0; end
        end
        if (usb_wait && fx3.p_head[0] > usb_target) begin
            usb_wait = 0;
            if (c > warm) begin usb_n = usb_n + 1; usb_sum = usb_sum + (c - lat_t0); if (c - lat_t0 > usb_max) usb_max = c - lat_t0; end
        end
        if (c > warm && c <= warm + win) begin
            if (!slwr && fifoadr == 2'd1) wr_words = wr_words + 1;
            st[debug[3:0]] = st[debug[3:0]] + 1;
        end
        if (c == warm + win) begin
            $display("RATE S=%0d T=%0d TP=%0d NBUF=%0d USB_LAT=%0d USB_CPW256=%0d words/clk %.4f MB/s %.1f S/s %.0f T/s %.0f buffers/s %.0f usb_busy %.3f owed %0d fx3_errors %0d",
                     S, T, TP, NBUF, USB_LAT, USB_CPW256, 1.0 * wr_words / win, 400.0 * wr_words / win,
                     (s_frames - s0) * 1.0e8 / win, (t_frames - t0) * 1.0e8 / win,
                     (fx3.pktend_commits[0] + fx3.full_commits[0] - commits0) * 1.0e8 / win,
                     1.0 * (fx3.usb_busy_clks[0] - busy0) / win, s_due, fx3.errors);
            $display("LATENCY us: bus mean %.1f max %.1f (n %0d), host mean %.1f max %.1f (n %0d)",
                     lat_n ? lat_sum / lat_n / 100.0 : 0.0, lat_max / 100.0, lat_n,
                     usb_n ? usb_sum / usb_n / 100.0 : 0.0, usb_max / 100.0, usb_n);
            $display("STATES ARB %0d SETTLE %0d DECIDE %0d RD_OE %0d RD %0d DRAIN %0d WR %0d PAD %0d POST %0d NEXT %0d",
                     st[0], st[1], st[2], st[3], st[4], st[5], st[6], st[7], st[8], st[9]);
            $finish;
        end
    end
    initial begin repeat (20) @(posedge clk); rst = 0; end
endmodule
