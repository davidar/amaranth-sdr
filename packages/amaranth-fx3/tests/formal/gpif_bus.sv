// SPDX-License-Identifier: MIT
// The slave-FIFO bus master (amaranth_fx3.slavefifo.BusMaster, one clock) against a formal FX3 slave-FIFO model
// written from docs/PROTOCOL.md and bench/fx3_model.v. Run by tests/formal/test_formal.py (SymbiYosys, abc bmc3).
// Thread map as the default: OUT0 = addr 0 (data, rd[0]), IN0 = 1 (data, wr[0]),
// OUT1 = 2 (control, rd[1]), IN1 = 3 (response, wr[1]).
//
// FX3 side (nondeterministic): an OUT thread gets a committed buffer of any size 1..4096 whenever it has none;
// after its last word READY stays low for a buffer switch of SWMIN..SWMAX clocks. An IN thread has NBUF buffers of
// 4096 words; the host collects committed buffers at any time; a commit (PKTEND or a full buffer) switches for
// SWMIN..SWMAX clocks. Flags {WATERMARK, READY} of the addressed thread reach the pins LAT clocks after the edge
// that sampled the strobe or the new address: READY = data/space and no switch; WATERMARK = READY and more than
// WM_RD words left (OUT) / more than WM_WR words of space (IN). Read data: slrd sampled low at edge k -> the word
// is on the bus between edges k+1 and k+2; with no read the bus carries garbage (free).
// FPGA side: the local OUT buffers (4096 words, guard 8) drain at any rate; the IN packet stores offer whole
// packets of 1..4096 words. Data independence: words carry [2:0] a per-thread sequence tag, [3] "last" (of the
// FX3 buffer for OUT, of the packet for IN), [4] "real" (1 on every word; 0 = the FPGA's pad word).
//
// Claims (asserted every clock):
//   - the FX3 contract (fx3_model.v's assertion list): no read underflow, no read during a switch, no write
//     overflow, no write during a switch, no read of an IN / write of an OUT thread, slrd/slwr never together,
//     reads only with sloe low, writes only with sloe high, pktend only with slwr, no strobe within FLAG_SETTLE edges
//     of an address change, no address change with sloe low or a strobe low, sloe up only >= 3 edges after a read,
//     bursts end within the allowance after WATERMARK falls (write 2 edges, read 3);
//   - OUT: every word the FX3 delivers is pushed into the local buffer exactly once, in order (tags), with
//     push_last exactly on the FX3 buffer's last word; the local buffer never overflows;
//   - IN: every word taken from a packet store is written to the FX3 exactly once, in order; PKTEND goes with the
//     packet's last word, or with the one pad word that follows it when the buffer would end on a 1 KiB multiple
//     below full; no buffer is committed by PKTEND at a 1 KiB multiple below full.
`ifndef LAT
`define LAT 2
`endif
`ifndef WM_RD
`define WM_RD 5
`endif
`ifndef WM_WR
`define WM_WR 6
`endif
`ifndef SWMIN
`define SWMIN 2
`endif
`ifndef SWMAX
`define SWMAX 68
`endif
`ifndef NBUF
`define NBUF 2
`endif
// buffer and USB packet size in words (4096 / 256 by default). The bounded runs use BusMaster(buffer_words=16,
// usb_packet_words=8) with BUFW 16 / USBW 8, so buffer ends,
// straddling packets and pads are reachable in a few dozen clocks. IN packets may be longer than a buffer (PKMAX,
// default 3 buffers): the IN packet store releases a packet that does not fit (release_when_full), so a packet can
// straddle FX3 buffers, and that is where the write watermark matters.
`ifndef BUFW
`define BUFW 4096
`endif
`ifndef USBW
`define USBW 256
`endif
`ifndef PKMAX
`define PKMAX (3 * `BUFW)
`endif
`ifndef LOCALW
`define LOCALW 4096
`endif
module gpif_bus (input clk);
  (* anyseq *) reg rst, enb;
  reg init = 1;
  always @(posedge clk) init <= 0;
  always @(*) assume (rst == init);       // reset in the first clock only (a mid-run reset restarts mid-stream)
`ifdef ENB1
  always @(*) assume (enb);               // enable tied high, as most designs run it
`endif

  wire [31:0] d_o; wire d_oe, sloe, slrd, slwr, pktend; wire [1:0] fifoadr;
  wire [31:0] rd_pd0, rd_pd1; wire rd_pl0, rd_pl1, rd_pe0, rd_pe1, wr_ren0, wr_ren1;
  wire [12:0] lvl0, lvl1; wire [15:0] pk0, pk1; wire [2:0] st0, st1_;
  reg [31:0] p1 = 0, p2 = 0;
  reg [1:0] adr_q = 0, f1 = 0, f2 = 0, f3 = 0;
  wire [1:0] stn = (`LAT == 3) ? f3 : f2;
  wire [31:0] d_i = sloe ? d_o : p2;
  bm dut (.clk(clk), .rst(rst), .enb(enb), .ctl({2'b00, stn}), .d_i(d_i), .d_o(d_o), .d_oe(d_oe), .sloe(sloe),
    .slrd(slrd), .slwr(slwr), .pktend(pktend), .fifoadr(fifoadr),
    .rd0_push_data(rd_pd0), .rd0_push_last(rd_pl0), .rd0_push_en(rd_pe0),
    .rd0_local_empty(lvl0 == 0), .rd0_guard_ok(lvl0 < `LOCALW - 8),
    .rd1_push_data(rd_pd1), .rd1_push_last(rd_pl1), .rd1_push_en(rd_pe1),
    .rd1_local_empty(lvl1 == 0), .rd1_guard_ok(lvl1 < `LOCALW - 8),
    .wr0_avail(pk0 != 0), .wr0_data({27'd0, 1'b1, pk0 == 1, st0}), .wr0_last(pk0 == 1), .wr0_r_en(wr_ren0),
    .wr1_avail(pk1 != 0), .wr1_data({27'd0, 1'b1, pk1 == 1, st1_}), .wr1_last(pk1 == 1), .wr1_r_en(wr_ren1));

  wire rd_now = !slrd, wr_now = !slwr;
  (* anyseq *) reg [6:0] swlen;
  (* anyseq *) reg [4:0] garbage;
  always @(*) assume (swlen >= `SWMIN && swlen <= `SWMAX);     // READY low for swlen clocks after a buffer ends

  // OUT threads (FX3 -> FPGA) at addresses 0 and 2, and their local buffers
  wire [1:0] fl_o0, fl_o1, fl_i0, fl_i1;
  wire rv0, rv1; wire [31:0] rw0, rw1; wire bo0, bo1, bi0, bi1, bl0, bl1, bs0, bs1;
  fx3_out #(0) o0 (.clk(clk), .adr(fifoadr), .rd(rd_now), .swlen(swlen), .flags(fl_o0), .rvalid(rv0), .rword(rw0),
                   .bad(bo0), .push(rd_pe0), .pdata(rd_pd0), .plast(rd_pl0), .lvl(lvl0), .bad_local(bl0));
  fx3_out #(2) o1 (.clk(clk), .adr(fifoadr), .rd(rd_now), .swlen(swlen), .flags(fl_o1), .rvalid(rv1), .rword(rw1),
                   .bad(bo1), .push(rd_pe1), .pdata(rd_pd1), .plast(rd_pl1), .lvl(lvl1), .bad_local(bl1));
  // IN threads (FPGA -> FX3) at addresses 1 and 3, and their packet sources
  fx3_in #(1) i0 (.clk(clk), .adr(fifoadr), .wr(wr_now), .pktend(pktend), .d(d_o), .swlen(swlen), .flags(fl_i0),
                  .bad(bi0), .ren(wr_ren0), .pk(pk0), .stag(st0), .bad_src(bs0));
  fx3_in #(3) i1 (.clk(clk), .adr(fifoadr), .wr(wr_now), .pktend(pktend), .d(d_o), .swlen(swlen), .flags(fl_i1),
                  .bad(bi1), .ren(wr_ren1), .pk(pk1), .stag(st1_), .bad_src(bs1));
  wire [1:0] fl_q = (adr_q == 0) ? fl_o0 : (adr_q == 2) ? fl_o1 : (adr_q == 1) ? fl_i0 : fl_i1;

  // flag and read-data pipelines, bus-level protocol
  reg [1:0] adr_prev = 0; reg sloe_prev = 1, rd_prev = 0, wr_prev = 0; reg [4:0] wm_hist = 5'b11111;
  reg [3:0] since_adr = 15, since_rd = 15;
  reg bad_proto = 0;
  always @(posedge clk) begin
    adr_q <= fifoadr; f1 <= fl_q; f2 <= f1; f3 <= f2; p2 <= p1;
    p1 <= rv0 ? rw0 : rv1 ? rw1 : {27'd0, garbage};
    if (!slrd && !slwr) bad_proto <= 1;
    if (rd_now && sloe) bad_proto <= 1;
    if (wr_now && !sloe) bad_proto <= 1;
    if (!pktend && slwr) bad_proto <= 1;
    if ((rd_now || wr_now) && since_adr < 5) bad_proto <= 1;
    if (fifoadr != adr_prev && (!sloe || rd_now || wr_now)) bad_proto <= 1;
    if (sloe && !sloe_prev && since_rd < 3) bad_proto <= 1;
    if (wr_now && wr_prev && !wm_hist[1] && !wm_hist[2]) bad_proto <= 1;
    if (rd_now && rd_prev && !wm_hist[1] && !wm_hist[2] && !wm_hist[3]) bad_proto <= 1;
    if (rd_now && (fifoadr == 1 || fifoadr == 3)) bad_proto <= 1;     // read of an IN thread
    if (wr_now && (fifoadr == 0 || fifoadr == 2)) bad_proto <= 1;     // write of an OUT thread
    since_adr <= (fifoadr != adr_prev) ? 0 : (since_adr == 15 ? 15 : since_adr + 1);
    since_rd <= rd_now ? 0 : (since_rd == 15 ? 15 : since_rd + 1);
    adr_prev <= fifoadr; sloe_prev <= sloe; rd_prev <= rd_now; wr_prev <= wr_now;
    wm_hist <= {wm_hist[3:0], stn[1]};
  end
  always @(*) if (!init) begin
    assert (!bad_proto);
    assert (!bo0 && !bo1 && !bi0 && !bi1);      // per-thread FX3 contract and data order
    assert (!bl0 && !bl1 && !bs0 && !bs1);      // local buffer overflow, packet source misuse
  end
endmodule

// One FX3 OUT thread at address A, plus the FPGA's local buffer it fills (level, any drain rate).
module fx3_out #(parameter A = 0) (input clk, input [1:0] adr, input rd, input [6:0] swlen, output [1:0] flags,
    output rvalid, output [31:0] rword, output reg bad = 0, input push, input [31:0] pdata, input plast,
    output reg [12:0] lvl = 0, output reg bad_local = 0);
  reg [12:0] rem = 0; reg [6:0] sw = 0; reg [2:0] rtag = 0, ptag = 0;
  (* anyseq *) reg commit, pop; (* anyseq *) reg [12:0] size;
  always @(*) assume (size >= 1 && size <= `BUFW);
  wire ready = rem != 0 && sw == 0;
  assign flags = {ready && rem > `WM_RD, ready};
  wire me = rd && adr == A;
  assign rvalid = me && ready;
  assign rword = {27'd0, 1'b1, rem == 1, rtag};
  always @(posedge clk) begin
    if (me && !ready) bad <= 1;                  // underflow or read during a buffer switch
    if (me && ready) begin
      rtag <= rtag + 1; rem <= rem - 1; sw <= (rem == 1) ? swlen : 0;
    end else begin
      if (sw != 0) sw <= sw - 1;
      if (rem == 0 && commit) rem <= size;
    end
    if (push) begin
      if (lvl == `LOCALW) bad_local <= 1;
      if (pdata[2:0] != ptag || !pdata[4] || plast != pdata[3]) bad <= 1;   // order, garbage, buffer end
      ptag <= ptag + 1;
    end
    lvl <= lvl + push - (pop && lvl != 0);
  end
endmodule

// One FX3 IN thread at address A, plus the FPGA packet store it is fed from (packets of 1..PKMAX words).
module fx3_in #(parameter A = 1) (input clk, input [1:0] adr, input wr, input pktend, input [31:0] d,
    input [6:0] swlen, output [1:0] flags, output reg bad = 0, input ren, output reg [15:0] pk = 0,
    output reg [2:0] stag = 0, output reg bad_src = 0);
  reg [12:0] fill = 0; reg [1:0] pend = 0; reg [6:0] sw = 0; reg [2:0] wtag = 0; reg pad_due = 0;
  (* anyseq *) reg collect, newpk; (* anyseq *) reg [15:0] pksize;
  always @(*) assume (pksize >= 1 && pksize <= `PKMAX);
  wire ready = pend < `NBUF && sw == 0;
  assign flags = {ready && (`BUFW - fill) > `WM_WR, ready};
  wire me = wr && adr == A;
  wire [12:0] f1 = fill + 1;
  wire kib = f1 % `USBW == 0 && f1 != `BUFW;         // this word would end the buffer on a 1 KiB multiple below full
  wire col = collect && pend != 0;
  always @(posedge clk) begin
    if (me) begin
      if (!ready) bad <= 1;                      // overflow or write during a buffer switch
      if (d[4]) begin                            // a real word: next in order, never while a pad is due
        if (d[2:0] != wtag || pad_due) bad <= 1;
        if (!pktend != (d[3] && !kib && f1 != `BUFW)) bad <= 1;   // PKTEND exactly with the packet's last word
        wtag <= wtag + 1;
        pad_due <= d[3] && kib;
      end else begin                             // the pad word: only when due, with PKTEND
        if (!pad_due || pktend) bad <= 1;
        pad_due <= 0;
      end
      if (!pktend && kib) bad <= 1;              // PKTEND committing a 1 KiB multiple below full (FX3 would hold it)
      if (!pktend || f1 == `BUFW) begin
        fill <= 0; pend <= pend + 1 - col; sw <= swlen;
      end else begin
        fill <= f1; pend <= pend - col; if (sw != 0) sw <= sw - 1;
      end
    end else begin
      pend <= pend - col; if (sw != 0) sw <= sw - 1;
    end
    if (ren) begin
      if (pk == 0) bad_src <= 1;
      pk <= pk - 1; stag <= stag + 1;
    end else if (pk == 0 && newpk) pk <= pksize;
  end
endmodule
