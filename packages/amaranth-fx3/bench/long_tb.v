// long_tb: one IN and one OUT thread of a slave-FIFO block against the pin-level FX3 model (fx3_model.v), with packets
// of any length, several DMA buffers long included. The device under test is the module `long_dut`, one 32-bit packet
// stream each way on the bus clock (tests/test_longpackets.py writes it around the block).
// Packet lengths come from files, one decimal number per line, 0 ends: +in=<file> FPGA -> host packets, whose words
// count up from 0 across packets; +out=<file> host -> FPGA transfers, likewise. Log (+log=<file>): "B <words> <pktend>"
// then one hex word per line for every IN buffer the model commits; "O <word> <last>" for every OUT word delivered.
// +stb=<0..1000> source rate, per mille of clocks; +cycles=N; +seed=N. TH = 0: threads OUT0 / IN0, 1: OUT1 / IN1.
`timescale 1ns/1ps
module long_tb;
    parameter TH = 0, NBUF = 4, HOST_DELAY = 400, BUF_WORDS = 4096, USB_WORDS = 256;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst = 1;
    wire [31:0] gpif_d; wire [3:0] ctl;
    wire sloe, slrd, slwr, slcs, pktend; wire [1:0] fifoadr;
    reg [31:0] in_data = 0; reg stb = 1, have = 0; wire in_ready;
    wire [31:0] out_data; wire out_last, out_valid;
    integer left = 0;
    wire in_valid = have && stb, in_last = left == 1;
    long_dut dut (.clk(clk), .rst(rst), .gpif_d(gpif_d), .gpif_ctl(ctl), .sloe(sloe), .slrd(slrd), .slwr(slwr),
        .slcs(slcs), .pktend(pktend), .fifoadr(fifoadr), .in_data(in_data), .in_last(in_last), .in_valid(in_valid),
        .in_ready(in_ready), .out_data(out_data), .out_last(out_last), .out_valid(out_valid), .out_ready(1'b1));
    fx3_model #(.SEED(5), .NBUF(NBUF), .HOST_DELAY(HOST_DELAY), .BUF_WORDS(BUF_WORDS), .USB_WORDS(USB_WORDS),
                .QBUFS(1 << 15)) fx3
        (.clk(clk), .fifoadr(fifoadr), .sloe(sloe), .slrd(slrd), .slwr(slwr), .slcs(slcs), .pktend(pktend), .d(gpif_d),
         .ctl(ctl));

    integer cycles, stb_pm, seed, fi, fo, f, rc, n, k, c = 0, logged = 0, ln, st, o_n, o_w = 0;
    integer words = 0, first = -1, last = 0;
    reg [8*256-1:0] name;
    initial begin
        if (!$value$plusargs("cycles=%d", cycles)) cycles = 100000;
        if (!$value$plusargs("stb=%d", stb_pm)) stb_pm = 1000;
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        if (!$value$plusargs("in=%s", name)) $finish;
        fi = $fopen(name, "r");
        if (!$value$plusargs("log=%s", name)) name = "long_tb.log";
        f = $fopen(name, "w");
        repeat (20) @(posedge clk);
        #1 rst = 0;
        rc = $fscanf(fi, "%d", n);
        left = n; have = n != 0;
    end
    initial if ($value$plusargs("out=%s", name)) begin
        fo = $fopen(name, "r");
        repeat (100) @(posedge clk);
        rc = $fscanf(fo, "%d", o_n);
        while (o_n != 0) begin
            for (k = 0; k < o_n; k = k + 1) begin fx3.put_word(TH, o_w); o_w = o_w + 1; end
            fx3.end_transfer(TH);
            repeat (50) @(posedge clk);
            rc = $fscanf(fo, "%d", o_n);
        end
    end
    always @(negedge clk) begin
        while (logged < fx3.in_nbuf[TH]) begin
            ln = fx3.in_len[TH*fx3.QBUFS + logged]; st = fx3.in_start[TH*fx3.QBUFS + logged];
            $fwrite(f, "B %0d %0d\n", ln, fx3.in_pkend[TH*fx3.QBUFS + logged]);
            for (n = 0; n < ln; n = n + 1) $fwrite(f, "%08x\n", fx3.in_mem[TH*fx3.QWORDS + (st + n) % fx3.QWORDS]);
            logged = logged + 1;
        end
    end
    always @(posedge clk) begin
        c = c + 1;
        if (!rst && !slwr) begin
            words = words + 1; last = c;
            if (first < 0) first = c;
        end
        if (!rst && out_valid) $fwrite(f, "O %08x %0d\n", out_data, out_last);
        if (!rst && in_valid && in_ready) begin
            in_data <= #1 in_data + 1;
            if (left == 1) begin
                rc = $fscanf(fi, "%d", ln);
                left <= #1 ln; have <= #1 ln != 0;
            end else left <= #1 left - 1;
        end
        stb <= #1 (stb_pm >= 1000) || (({$random(seed)} % 1000) < stb_pm);
        if (c == cycles) begin
            $fclose(f);
            $display("LONGTB words %0d clocks %0d errors %0d left %0d", words, last - first + 1, fx3.errors, have);
            $finish;
        end
    end
endmodule
