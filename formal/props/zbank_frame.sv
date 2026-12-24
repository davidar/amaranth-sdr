// ZigbeeRxBank (amaranth_ieee802154.fold), the folded 802.15.4 receiver: its frame machine, for every bin, against
// the receiver specification packages/amaranth-ieee802154/spec/Frame.md (Cryptol), function `frame`.
//
// The bank keeps each bin's frame state (search window, preamble / SFD / PHR / PSDU state, target, resume point,
// FCS register, counters, signal levels) in a RAM (BinState "ctl"): read at clock 13, updated at 15 (with the FCS
// step at 14), written back at the end of 15. The proof follows one bin B (anyconst, so every bin) through any
// traffic on the bus:
//   - The datapath is cut at clock 13 (Yosys `expose -cut`): the sample's valid / bin / hold bits, its number and
//     the search's delay-ring fill flag, the symbol evaluator's decision (decided, best count, symbol, offset), the
//     signal level, and the search delay ring's read data (the match count of sample n - DELAY) are free, every
//     clock. So the claims hold for ANY decisions, ANY search counts and ANY interleaving of bins, as long as bin B
//     comes back to clock 13 no sooner than 3 clocks after its last visit there (the bank's period is 12; `GAP2`
//     allows 2, and the proof must then fail).
//   - The RAM's read data is cut as well and comes from `rd_model` below: entry B as a one-entry RAM with BinState's
//     port behaviour (written at the end of a clock with wr_en and wr_bin == B; read address in one clock, data the
//     next, a write in the read's clock not seen). Every other entry reads as anything (`junk`). The real wr_bin,
//     wr_en, wr and rd_bin of the bank drive it. That BinState's RAM is this model is proved separately
//     (zbank_ctl_entry); that the bank's reads and writes of every entry alternate, and that B's visits reach
//     clock 13 at least 11 clocks apart, on the bank's netlist (zbank_sched).
//   - The reference `frame_ref` is the specification's `frame` (formal/cryptol.py), called once per clock: valid on
//     a visit of B at clock 15, where the bank computes the next state, with what that visit presents (sample number,
//     level, the search count and its sample number, the decision); not valid on every other clock. On the first
//     clock it is called with hold, which puts it in its initial state `idle`, the RAM's initial content.
// Claims, every clock from the second:
//   - the specification's invariant `valid` holds;
//   - the state the bank holds for B is the specification's, field by field;
//   - at the outputs, 1 clock after the visit (the main lane): sof for B exactly when the specification starts a
//     frame, with its length and the level held at the SFD; stb for B exactly when it completes an octet, with the
//     octet; on the end lane one clock later: eof for B exactly when it ends a frame, with the FCS verdict, the
//     acknowledgement request bit and the sequence number;
//   - busy[B] and carrier[B] are the specification's busy and carrier.
module zbank_frame (input clk);
  localparam CW = `CW, BW = `BW;
  (* anyconst *) reg [BW-1:0] B;
  always @(*) assume (B < `M);
  // free: the stage-13 values of whatever sample is there, the unused bus inputs
  (* anyseq *) reg v13, h13, dok13, dec13, stb_in;
  (* anyseq *) reg [BW-1:0] b13, bin_in;
  (* anyseq *) reg [15:0] cnt13, i_in, q_in;
  (* anyseq *) reg [7:0] bh13, le13;
  (* anyseq *) reg [3:0] bsym13;
  (* anyseq *) reg [1:0] bo13;
  (* anyseq *) reg [5:0] sdel_rd;
  (* anyseq *) reg [`M-1:0] hold;
  (* anyseq *) reg [CW-1:0] junk;

  // entry B of the frame-state RAM, as a one-entry RAM (see above)
  reg [CW-1:0] shadow = `INIT;
  reg [CW-1:0] rd_model;
  wire [CW-1:0] cur, wr;
  wire [BW-1:0] rd_bin, wr_bin, b14, b15, tag, eof_tag;
  wire wr_en, v14, v15, h15, dok15, dec15;
  wire [15:0] cnt15, nd15, rssi; wire [7:0] le15, bh14, data, seq; wire [5:0] dcnt15; wire [3:0] bsym15;
  wire [1:0] bo14; wire [6:0] length;
  wire sof, stb, eof, crc_ok, ack_req;
  wire [`M-1:0] busy, carrier; wire [8*`M-1:0] energy;
  always @(posedge clk) begin
    rd_model <= (rd_bin == B) ? shadow : junk;
    if (wr_en && wr_bin == B) shadow <= wr;
  end

  bank dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .bin_in(bin_in), .hold(hold),
    .v13_i(v13), .b13_i(b13), .h13_i(h13), .cnt13_i(cnt13), .dok13_i(dok13), .dec13_i(dec13), .bh13_i(bh13),
    .bsym13_i(bsym13), .bo13_i(bo13), .le13_i(le13), .sdel_rd_i(sdel_rd), .ctl_rd_i(rd_model),
    .tag(tag), .sof(sof), .stb(stb), .length(length), .rssi(rssi), .data(data), .eof_tag(eof_tag), .eof(eof),
    .crc_ok(crc_ok), .ack_req(ack_req), .seq(seq), .energy(energy), .busy(busy), .carrier(carrier),
    .v14_o(v14), .b14_o(b14), .v15_o(v15), .b15_o(b15), .h15_o(h15), .dok15_o(dok15), .cnt15_o(cnt15),
    .le15_o(le15), .dcnt15_o(dcnt15), .nd15_o(nd15), .dec15_o(dec15), .bsym15_o(bsym15), .bh14_o(bh14),
    .bo14_o(bo14), .cur_o(cur), .ctl_rd_bin_o(rd_bin), .ctl_wr_o(wr), .ctl_wr_bin_o(wr_bin), .ctl_wr_en_o(wr_en));

  // one call of the specification per clock, valid on a visit of B (at clock 15); hold on the first clock
  reg started = 0;
  reg [7:0] bh15 = 0; reg [1:0] bo15 = 0;      // the decision's best count and offset, as clock 15 sees them
  always @(posedge clk) begin started <= 1; bh15 <= bh14; bo15 <= bo14; end
  wire visit = v15 && b15 == B;
  wire ok;
  wire [2:0] s_state; wire s_armed, s_inwin, s_ar; wire [15:0] s_resume, s_bestn, s_target, s_crc;
  wire [7:0] s_best_h, s_seq, s_cand, s_rssi; wire [1:0] s_wcnt; wire [3:0] s_zeros, s_nib;
  wire [6:0] s_cnt, s_length;
  wire o_sof, o_stb, o_eof, o_ok, o_ar, o_busy, o_carrier; wire [6:0] o_length; wire [7:0] o_rssi, o_byte, o_seq;
  frame_ref spec (.clk(clk), .i_valid(visit || !started), .i_hold(h15 || !started), .i_n(cnt15), .i_energy(le15),
    .i_searchValid(dok15), .i_count({2'b0, dcnt15}), .i_nd(nd15), .i_decided(dec15), .i_best(bh15), .i_sym(bsym15),
    .i_off(bo15),
    .s_state(s_state), .s_armed(s_armed), .s_resume(s_resume), .s_inwin(s_inwin), .s_bestH(s_best_h),
    .s_bestN(s_bestn), .s_wcnt(s_wcnt), .s_target(s_target), .s_zeros(s_zeros), .s_nib(s_nib), .s_cnt(s_cnt),
    .s_length(s_length), .s_crc(s_crc), .s_ackReq(s_ar), .s_seq(s_seq), .s_cand(s_cand), .s_rssi(s_rssi),
    .o_sof(o_sof), .o_length(o_length), .o_rssi(o_rssi), .o_byteValid(o_stb), .o_byte(o_byte), .o_endValid(o_eof),
    .o_crcOk(o_ok), .o_ackReq(o_ar), .o_seq(o_seq), .o_busy(o_busy), .o_carrier(o_carrier), .ok(ok));

  // the end lane is one clock behind the main lane
  reg e_eof = 0, e_ok = 0, e_ar = 0; reg [7:0] e_seq = 0;
  always @(posedge clk) begin e_eof <= o_eof; e_ok <= o_ok; e_ar <= o_ar; e_seq <= o_seq; end

  // the bank's state for B, by field
  wire [2:0] h_state = shadow[`O_state +: 3]; wire h_armed = shadow[`O_armed], h_inwin = shadow[`O_inwin];
  wire [15:0] h_resume = shadow[`O_resume +: 16], h_bestn = shadow[`O_bestn +: 16], h_target = shadow[`O_target +: 16];
  wire [15:0] h_crc = shadow[`O_crc +: 16]; wire [5:0] h_best_h = shadow[`O_best_h +: 6];
  wire [1:0] h_wcnt = shadow[`O_wcnt +: 2]; wire [3:0] h_zeros = shadow[`O_zeros +: 4], h_nib = shadow[`O_nib +: 4];
  wire [6:0] h_cnt = shadow[`O_cnt +: 7], h_length = shadow[`O_length +: 7]; wire h_ar = shadow[`O_ar];
  wire [7:0] h_seq = shadow[`O_seq +: 8], h_cand = shadow[`O_cand +: 8], h_rssi = shadow[`O_rssi_hold +: 8];

  // bin B comes back to clock 13 no sooner than 3 clocks after its last visit there (13: read, 15: write)
  wire B13 = v13 && b13 == B, B14 = v14 && b14 == B;
`ifdef GAP2
  always @(*) assume (!(B13 && B14));
`else
  always @(*) assume (!(B13 && (B14 || visit)));
`endif

  always @(*) if (started) begin
    assert (ok);
    // the state the bank holds for B is the specification's
    assert (h_state == s_state); assert (h_armed == s_armed); assert (h_resume == s_resume);
    assert (h_inwin == s_inwin); assert ({2'b0, h_best_h} == s_best_h); assert (h_bestn == s_bestn);
    assert (h_wcnt == s_wcnt); assert (h_target == s_target); assert (h_zeros == s_zeros); assert (h_nib == s_nib);
    assert (h_cnt == s_cnt); assert (h_length == s_length); assert (h_crc == s_crc); assert (h_ar == s_ar);
    assert (h_seq == s_seq); assert (h_cand == s_cand); assert (h_rssi == s_rssi);
    // the outputs
    assert ((sof && tag == B) == o_sof);
    if (sof && tag == B) begin assert (length == o_length); assert (rssi == {8'd0, o_rssi}); end
    assert ((stb && tag == B) == o_stb);
    if (stb && tag == B) assert (data == o_byte);
    assert ((eof && eof_tag == B) == e_eof);
    if (eof && eof_tag == B) begin assert (crc_ok == e_ok); assert (ack_req == e_ar); assert (seq == e_seq); end
    assert (busy[B] == o_busy);
    assert (carrier[B] == o_carrier);
    // lemmas for the induction: no two visits of B in flight; a visit works on what the previous one wrote
    assert (!(B14 && visit));
`ifndef GAP2
    if (B14) assert (rd_model == shadow);
    if (visit) assert (cur == shadow);
`endif
  end
endmodule
