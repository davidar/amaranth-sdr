// gpif_tb: acceptance bench for fx3_slave_fifo32 (amaranth_fx3.FlatSlaveFifo32) against fx3_model.v.
// Written from docs/PROTOCOL.md. SPDX-License-Identifier: MIT. Run by bench/sim-slavefifo.sh.
//
// All four threads at once: two in_agent instances feed CHDR-shaped packets into rx_* / resp_* (random tvalid
// gaps) and check, at the end, the IN buffers the FX3 model committed (content, order, PKTEND placement, the
// 1 KiB pad word); two out_agent instances inject host transfers into the model's OUT threads (single packets,
// one transfer of three packets, one with a bad header, transfers that end on 1 KiB multiples so the next one
// shares the buffer and packets straddle buffers) and check the tx_* / ctrl_* streams under random tready
// (content, order, tlast on the right beat, nothing lost or duplicated). bus_error must pulse exactly once
// per OUT path. gpif_enb toggles at random. The model's protocol assertions must stay silent.
// Tolerated without +strict (docs/PROTOCOL.md, what the FX3 and a length-reading host accept): an extra
// word right before PKTEND at any packet length ("pad, unneeded"), a missing pad on a 1 KiB multiple ("held",
// a host-visible merge), PKTEND on the word that fills a buffer, any address-change distance; the idle bus value
// is never checked (printed only). +strict (this block's own bar, set by sim-slavefifo.sh) fails on any of
// those and requires address changes >= 4 edges after a read, >= 3 after a write, >= 4 after PKTEND.
// Plusargs: +fhalf=<ns> fifo clock half period (default 5.0), +sameclk (fifo_clk = gpif_clk), +seed=<n>,
// +enbheavy (gpif_enb drops every few tens of clocks instead of every few thousand), +enb1 (gpif_enb held high, as
// most boards run it), +strict, +stopat=<clocks>.
// Every IN packet must end its FX3 buffer (by PKTEND or by filling it). The words after a packet's last real word are
// classified by position only, never by value (a pad may equal the next header): none; one =
// the pad if the real count is a 1 KiB multiple, else the junk odd half if the length is odd ("odd half emitted": the
// low half of the last 64-bit beat from a block without a byte count), else an unneeded pad; two = junk half + pad on
// the emitted count (odd length only). +strict requires 0 junk halves and 0 unneeded pads.
`timescale 1ns/1ps

module gpif_tb;
    parameter DRX = 12, DTX = 12, CRX = 5, CTX = 5;
    parameter NP = 40;                       // packets per thread and direction
    reg gclk = 0, fclk_gen = 0;
    real fhalf;
    reg sameclk = 0, enbheavy = 0, strict = 0, enb1 = 0;
    integer seed = 1;
    always #5 gclk = ~gclk;
    initial begin
        if (!$value$plusargs("fhalf=%f", fhalf)) fhalf = 5.0;
        if ($test$plusargs("sameclk")) sameclk = 1;
        if ($test$plusargs("enbheavy")) enbheavy = 1;
        if ($test$plusargs("enb1")) enb1 = 1;
        if ($test$plusargs("strict")) strict = 1;
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        #3.3;
        forever #(fhalf) fclk_gen = ~fclk_gen;
    end
    wire fclk = sameclk ? gclk : fclk_gen;

    reg grst = 1, frst = 1, enb = 0;
    wire [31:0] gpif_d;
    wire [3:0] ctl;
    wire sloe, slrd, slwr, slcs, pktend;
    wire [1:0] fifoadr;
    wire [63:0] tx_tdata, ctrl_tdata, rx_tdata, resp_tdata;
    wire tx_tlast, tx_tvalid, tx_tready, ctrl_tlast, ctrl_tvalid, ctrl_tready;
    wire rx_tlast, rx_tvalid, rx_tready, resp_tlast, resp_tvalid, resp_tready;
    wire [31:0] debug;
    wire [1:0] bus_error;

    fx3_slave_fifo32 #(.DATA_RX_FIFO_SIZE(DRX), .DATA_TX_FIFO_SIZE(DTX), .CTRL_RX_FIFO_SIZE(CRX),
                         .CTRL_TX_FIFO_SIZE(CTX)) dut (
        .gpif_clk(gclk), .gpif_rst(grst), .gpif_enb(enb), .gpif_d(gpif_d), .gpif_ctl(ctl),
        .sloe(sloe), .slrd(slrd), .slwr(slwr), .slcs(slcs), .pktend(pktend), .fifoadr(fifoadr),
        .fifo_clk(fclk), .fifo_rst(frst),
        .tx_tdata(tx_tdata), .tx_tlast(tx_tlast), .tx_tvalid(tx_tvalid), .tx_tready(tx_tready),
        .rx_tdata(rx_tdata), .rx_tlast(rx_tlast), .rx_tvalid(rx_tvalid), .rx_tready(rx_tready),
        .ctrl_tdata(ctrl_tdata), .ctrl_tlast(ctrl_tlast), .ctrl_tvalid(ctrl_tvalid), .ctrl_tready(ctrl_tready),
        .resp_tdata(resp_tdata), .resp_tlast(resp_tlast), .resp_tvalid(resp_tvalid), .resp_tready(resp_tready),
        .debug(debug), .bus_error(bus_error));

    fx3_model #(.SEED(7)) fx3 (.clk(gclk), .fifoadr(fifoadr), .sloe(sloe), .slrd(slrd), .slwr(slwr), .slcs(slcs),
                    .pktend(pktend), .d(gpif_d), .ctl(ctl));

    wire in0_done, in1_done, out0_done, out1_done;
    wire [31:0] in0_err, in1_err, out0_err, out1_err;
    in_agent  #(.I(0), .TAG(1), .NP(NP)) in0  (.clk(fclk), .rst(frst), .tdata(rx_tdata), .tlast(rx_tlast), .tvalid(rx_tvalid),
                                      .tready(rx_tready), .sent(in0_done), .errs(in0_err));
    in_agent  #(.I(1), .TAG(3), .NP(NP)) in1  (.clk(fclk), .rst(frst), .tdata(resp_tdata), .tlast(resp_tlast),
                                      .tvalid(resp_tvalid), .tready(resp_tready), .sent(in1_done), .errs(in1_err));
    out_agent #(.O(0), .TAG(0), .NP(NP)) out0 (.clk(fclk), .rst(frst), .tdata(tx_tdata), .tlast(tx_tlast), .tvalid(tx_tvalid),
                                      .tready(tx_tready), .done(out0_done), .errs(out0_err));
    out_agent #(.O(1), .TAG(2), .NP(NP)) out1 (.clk(fclk), .rst(frst), .tdata(ctrl_tdata), .tlast(ctrl_tlast),
                                      .tvalid(ctrl_tvalid), .tready(ctrl_tready), .done(out1_done), .errs(out1_err));

    // error pulses (fifo clock), idle bus value, enb toggling
    integer berr0 = 0, berr1 = 0, idle_bad = 0, enb_low = 0, cyc = 0;
    always @(posedge fclk) begin
        if (bus_error[0]) berr0 = berr0 + 1;
        if (bus_error[1]) berr1 = berr1 + 1;
    end
    always @(posedge gclk) begin
        cyc = cyc + 1;
        if (!grst && sloe && slwr && gpif_d !== 32'd0) idle_bad = idle_bad + 1;
        if (!enb && !grst) enb_low = enb_low + 1;
    end
    integer k;
    initial begin
        repeat (20) @(posedge gclk);
        grst = 0; frst = 0; enb = 1;
        if (!enb1) forever begin
            if (enbheavy) repeat (2 + {$random(seed)} % 60) @(posedge gclk);
            else repeat (200 + {$random(seed)} % 3000) @(posedge gclk);
            enb = 0;
            repeat (1 + {$random(seed)} % (enbheavy ? 20 : 40)) @(posedge gclk);
            enb = 1;
        end
    end

    // progress
    always @(posedge gclk)
        if (cyc % 250000 == 0 && cyc > 0)
            $display("progress: %0d clocks, out got %0d/%0d, in sent %0d/%0d, model in_wp %0d/%0d, errors %0d, adr %0d st %0d",
                     cyc, out0.got, out1.got, in0_done, in1_done, fx3.in_wp[0], fx3.in_wp[1], fx3.errors, fifoadr, debug[3:0]);

    // finish
    integer fails;
    initial begin
        wait (in0_done && in1_done && out0_done && out1_done);
        wait (in0.complete && in1.complete);
        repeat (2000) @(posedge gclk);
        in0.check; in1.check;
        fails = fx3.errors + in0_err + in1_err + out0_err + out1_err;
        $display("bench: %0d gpif clocks, enb low %0d clocks, fifo half period %0.2f ns%s, DATA %0d/%0d CTRL %0d/%0d",
                 cyc, enb_low, fhalf, sameclk ? " (same clock)" : "", DRX, DTX, CRX, CTX);
        $display("OUT data: %0d packets, %0d words, error pulses %0d; OUT ctrl: %0d packets, %0d words, error pulses %0d",
                 out0.got, out0.words, berr0, out1.got, out1.words, berr1);
        $display("OUT held (1 KiB) transfers: data %0d ctrl %0d; FX3 reads data %0d ctrl %0d",
                 fx3.held_transfers[0], fx3.held_transfers[1], fx3.out_reads[0], fx3.out_reads[1]);
        $display("IN data: %0d packets, %0d buffers (%0d by PKTEND, %0d full), pads %0d of %0d expected",
                 in0.pkts_ok, fx3.in_nbuf[0], fx3.pktend_commits[0], fx3.full_commits[0], in0.pads, in0.pads_exp);
        $display("IN resp: %0d packets, %0d buffers (%0d by PKTEND, %0d full), pads %0d of %0d expected",
                 in1.pkts_ok, fx3.in_nbuf[1], fx3.pktend_commits[1], fx3.full_commits[1], in1.pads, in1.pads_exp);
        $display("IN tolerated: unneeded pads %0d/%0d, held (no pad on 1 KiB) %0d/%0d, PKTEND on filling word %0d/%0d, odd half emitted %0d/%0d",
                 in0.pads_x, in1.pads_x, in0.held, in1.held, fx3.in_pe_full[0], fx3.in_pe_full[1], in0.junk, in1.junk);
        fx3.report;
        $display("errors: model %0d, in %0d/%0d, out %0d/%0d, idle bus nonzero %0d clocks (not checked), debug %h",
                 fx3.errors, in0_err, in1_err, out0_err, out1_err, idle_bad, debug);
        if (strict) begin
            if (in0.pads_x + in1.pads_x + in0.held + in1.held + fx3.in_pe_full[0] + fx3.in_pe_full[1] + in0.junk + in1.junk != 0) begin
                fails = fails + 1; $display("strict: tolerated IN imperfections present");
            end
            if (in0.pads != in0.pads_exp || in1.pads != in1.pads_exp) begin
                fails = fails + 1; $display("strict: pads %0d/%0d of %0d/%0d", in0.pads, in1.pads, in0.pads_exp, in1.pads_exp);
            end
            if (fx3.min_adr_rd < 4 || fx3.min_adr_wr < 3 || fx3.min_adr_pe < 4) begin
                fails = fails + 1; $display("strict: address change too soon after a strobe");
            end
        end
        if (berr0 != 1 || berr1 != 1) fails = fails + 1;
        if (debug[11:9] != 0) fails = fails + 1;         // collision / local overflow flags
        if (fails == 0) $display("gpif_tb: PASS"); else $display("gpif_tb: FAIL (%0d)", fails);
        $finish;
    end
    // stall watchdog: nothing moved on any path for 400k gpif clocks
    integer last_prog = 0, prog_at = 0;
    always @(posedge gclk) begin
        if (out0.words + out1.words + fx3.in_wp[0] + fx3.in_wp[1] != last_prog) begin
            last_prog = out0.words + out1.words + fx3.in_wp[0] + fx3.in_wp[1]; prog_at = cyc;
        end else if (cyc - prog_at > 400000 && !(in0.complete && in1.complete && out0_done && out1_done)) begin
            $display("gpif_tb: FAIL (stall) at %0d clocks: out got %0d/%0d, model in_wp %0d/%0d, errors %0d, debug %h",
                     cyc, out0.got, out1.got, fx3.in_wp[0], fx3.in_wp[1], fx3.errors, debug);
            $finish;
        end
    end

    integer stopat;
    initial if ($value$plusargs("stopat=%d", stopat)) begin
        repeat (stopat) @(posedge gclk);
        $display("stopat %0d: debug %h rx v/r %b%b resp v/r %b%b in p %0d/%0d", stopat, debug, rx_tvalid, rx_tready, resp_tvalid, resp_tready, in0.p, in1.p);
        $display("stopat %0d: out got %0d/%0d, model in_wp %0d/%0d, reads %0d/%0d, errors %0d", stopat, out0.got, out1.got,
                 fx3.in_wp[0], fx3.in_wp[1], fx3.out_reads[0], fx3.out_reads[1], fx3.errors);
        $finish;
    end
    initial begin
        #(80_000_000);
        $display("gpif_tb: FAIL (timeout) in %0d/%0d out %0d/%0d got %0d %0d, model in_wp %0d %0d", in0_done, in1_done,
                 out0_done, out1_done, out0.got, out1.got, fx3.in_wp[0], fx3.in_wp[1]);
        $finish;
    end
endmodule


// packet tables shared by both agents (the same function in each: Verilog has no packages without SV)
`define PKT_FUNCS \
    function integer psize(input integer p); \
        reg [31:0] h; \
        begin \
            case (p) \
                0: psize = 1;    1: psize = 2;    2: psize = 3;    3: psize = 255; \
                4: psize = 256;  5: psize = 257;  6: psize = 4095; 7: psize = 4096; \
                8: psize = 256;  9: psize = 4096; 10: psize = 512; 11: psize = 1; \
                12: psize = 1024; 13: psize = 3840; 14: psize = 7; 15: psize = 2; \
                20: psize = 7;   21: psize = 1;   22: psize = 300; \
                default: begin \
                    h = p * 32'd1103515245 + 32'd12345 + TAG * 32'd977; \
                    psize = 1 + (h[30:8] % 700); \
                    if (psize % 256 == 0) psize = psize + 1; \
                end \
            endcase \
        end \
    endfunction \
    function [15:0] pbytes(input integer p); \
        begin \
            pbytes = 4 * psize(p); \
            if (p % 3 == 1) pbytes = pbytes - (p % 4); \
        end \
    endfunction \
    function [31:0] pword(input integer p, input integer idx); \
        begin \
            if (idx == 0) pword = {TAG[3:0], p[11:0], pbytes(p)}; \
            else pword = {TAG[3:0] ^ 4'hA, p[11:0], idx[15:0]} ^ {idx[7:0], 24'h0}; \
        end \
    endfunction


// FPGA -> FX3: drives one 64-bit stream; check() reads the model's committed IN buffers.
module in_agent #(parameter I = 0, parameter TAG = 1, parameter NP = 40) (
    input clk, input rst,
    output reg [63:0] tdata = 0, output reg tlast = 0, output reg tvalid = 0, input tready,
    output reg sent = 0, output reg [31:0] errs = 0);
    `PKT_FUNCS
    integer seed = 100 + I;
    integer p, b, nb, n, total = 0, pads_exp = 0, pkts_ok = 0, pads = 0, pads_x = 0, held = 0, junk = 0;
    localparam [31:0] JUNK = 32'hBAD0BAD0;  // what this agent puts in the unused low half of an odd packet's last beat
    reg complete = 0;
    initial begin
        for (p = 0; p < NP; p = p + 1) begin
            total = total + psize(p);
            if (psize(p) % 256 == 0 && psize(p) < 4096) pads_exp = pads_exp + 1;
        end
        @(negedge rst);
        seed = 100 + I + 1000 * gpif_tb.seed;
        repeat (50 + 300 * I) @(posedge clk);
        for (p = 0; p < NP; p = p + 1) begin
            n = psize(p);
            nb = (n + 1) / 2;
            for (b = 0; b < nb; b = b + 1) begin
                while ({$random(seed)} % 5 == 0) @(posedge clk);       // gaps
                tdata <= {pword(p, 2 * b), (2 * b + 1 < n) ? pword(p, 2 * b + 1) : JUNK};
                tlast <= (b == nb - 1);
                tvalid <= 1;
                @(posedge clk);
                while (!tready) @(posedge clk);
                tvalid <= 0;
            end
            if ({$random(seed)} % 4 == 0) repeat ({$random(seed)} % 3000) @(posedge clk);
        end
        sent = 1;
    end
    // done when the model holds every word (plus pads) and nothing is in its current buffer
    always @(posedge gpif_tb.gclk)
        if (sent && gpif_tb.fx3.in_wp[I] >= total && gpif_tb.fx3.fill[I] == 0) complete <= 1;

    task check;
        integer bi, o, len, st, rem, widx, pidx, x;
        reg pe, odd;
        reg [31:0] w;
        begin
            pidx = 0; rem = 0; widx = 0;
            for (bi = 0; bi < gpif_tb.fx3.in_nbuf[I]; bi = bi + 1) begin
                len = gpif_tb.fx3.in_len[I * gpif_tb.fx3.QBUFS + bi];
                st = gpif_tb.fx3.in_start[I * gpif_tb.fx3.QBUFS + bi];
                o = 0;
                while (o < len) begin
                    w = gpif_tb.fx3.in_mem[I * gpif_tb.fx3.QWORDS + st + o];
                    if (rem == 0) begin
                        if (pidx >= NP) begin
                            errs = errs + 1;
                            if (errs < 10) $display("in%0d: extra word %h in buffer %0d", I, w, bi);
                            o = len;
                        end else begin
                            rem = psize(pidx); widx = 0;
                        end
                    end
                    if (o < len) begin
                        if (w !== pword(pidx, widx)) begin
                            errs = errs + 1;
                            if (errs < 10) $display("in%0d: packet %0d word %0d: got %h want %h (buffer %0d off %0d)",
                                                     I, pidx, widx, w, pword(pidx, widx), bi, o);
                        end
                        widx = widx + 1; rem = rem - 1; o = o + 1;
                        if (rem == 0) begin
                            pidx = pidx + 1; pkts_ok = pkts_ok + 1;
                            // the rest of the buffer, classified by POSITION only (pad and
                            // junk-half contents are don't-care): x = words after the packet's last real word
                            x = len - o; pe = gpif_tb.fx3.in_pkend[I * gpif_tb.fx3.QBUFS + bi];
                            odd = psize(pidx - 1) % 2;
                            if (x == 0) begin
                                if (o % 256 == 0 && o < 4096) begin
                                    if (pe) held = held + 1;    // PKTEND without the pad: the FX3 would hold it
                                    else begin
                                        errs = errs + 1;
                                        $display("in%0d: packet %0d ends at %0d of buffer %0d: no pad", I, pidx - 1, o, bi);
                                    end
                                end else if (len != 4096 && !pe) begin
                                    errs = errs + 1;
                                    $display("in%0d: short buffer %0d not committed by PKTEND", I, bi);
                                end
                            end else if (x == 1 && pe && o % 256 == 0 && o < 4096) pads = pads + 1;
                            else if (x == 1 && odd && (pe || len == 4096)) junk = junk + 1;
                            else if (x == 1 && pe) pads_x = pads_x + 1;
                            else if (x == 2 && odd && pe) begin
                                junk = junk + 1;    // odd half emitted, then the pad rule on the emitted count
                                if ((o + 1) % 256 == 0 && o + 1 < 4096) pads = pads + 1; else pads_x = pads_x + 1;
                            end else begin
                                errs = errs + 1;
                                $display("in%0d: packet %0d ends inside buffer %0d (%0d of %0d, PKTEND %0d)", I,
                                         pidx - 1, bi, o, len, pe);
                            end
                            o = len;
                        end
                    end
                end
                if (rem != 0 && len != 4096) begin
                    errs = errs + 1;
                    $display("in%0d: packet %0d split at a short buffer %0d", I, pidx, bi);
                end
            end
            if (pidx != NP) begin
                errs = errs + 1;
                $display("in%0d: %0d of %0d packets", I, pidx, NP);
            end
        end
    endtask
endmodule


// FX3 -> FPGA: injects host transfers into the model's OUT thread O and checks the 64-bit output stream.
module out_agent #(parameter O = 0, parameter TAG = 0, parameter NP = 40) (
    input clk, input rst,
    input [63:0] tdata, input tlast, input tvalid, output reg tready = 0,
    output reg done = 0, output reg [31:0] errs = 0);
    `PKT_FUNCS
    integer seed = 200 + O;
    integer p, i, n, injected = 0;
    integer got = 0, words = 0;
    localparam BAD_AFTER = 25;              // the bad-header transfer goes after packet 25
    task inject(input integer p);
        integer i;
        for (i = 0; i < psize(p); i = i + 1) gpif_tb.fx3.put_word(O, pword(p, i));
    endtask
    initial begin
        @(negedge rst);
        seed = 200 + O + 1000 * gpif_tb.seed;
        repeat (100 + 500 * O) @(posedge clk);
        p = 0;
        while (p < NP) begin
            if (p == 20) begin                          // one transfer, three packets
                inject(20); inject(21); inject(22);
                p = 23;
            end else begin
                inject(p);
                p = p + 1;
            end
            gpif_tb.fx3.end_transfer(O);
            if (p == BAD_AFTER + 1) begin               // bad header: length 0 bytes, then two junk words
                gpif_tb.fx3.put_word(O, {TAG[3:0], 12'hFFF, 16'd0});
                gpif_tb.fx3.put_word(O, 32'h0BAD0BAD);
                gpif_tb.fx3.put_word(O, 32'h00000004);
                gpif_tb.fx3.end_transfer(O);
            end
            if ({$random(seed)} % 3 == 0) repeat ({$random(seed)} % 4000) @(posedge clk);
        end
    end
    // output side: random tready (sometimes long stalls), unpack, compare
    integer stall = 0, pk = 0, widx = 0, nw = 0;
    reg [31:0] w;
    always @(posedge clk) begin
        if (stall > 0) begin stall = stall - 1; tready <= 0; end
        else if ({$random(seed)} % 500 == 0) begin stall = {$random(seed)} % 2000; tready <= 0; end
        else tready <= ({$random(seed)} % 4) != 0;
        if (tvalid && tready) begin
            for (i = 0; i < 2; i = i + 1) begin
                w = i == 0 ? tdata[63:32] : tdata[31:0];
                if (i == 0 && widx == 0) begin
                    if (pk >= NP) begin
                        errs = errs + 1;
                        if (errs < 10) $display("out%0d: extra beat %h", O, tdata);
                    end
                    nw = psize(pk);
                end
                if (widx < nw) begin
                    if (w !== pword(pk, widx)) begin
                        errs = errs + 1;
                        if (errs < 10) $display("out%0d: packet %0d word %0d got %h want %h", O, pk, widx, w,
                                                pword(pk, widx));
                    end
                    widx = widx + 1; words = words + 1;
                end
            end
            if ((widx >= nw) != tlast) begin
                errs = errs + 1;
                if (errs < 10) $display("out%0d: packet %0d tlast %0d at word %0d of %0d", O, pk, tlast, widx, nw);
            end
            if (tlast || widx >= nw) begin
                pk = pk + 1; got = got + 1; widx = 0; nw = 0;
                if (got == NP) done <= 1;
            end
        end
    end
endmodule
