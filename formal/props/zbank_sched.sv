// ZigbeeRxBank (amaranth_ieee802154.fold): the read/write schedule of its per-bin memories, on the bank's netlist.
// Each memory holds per-bin registers. A visit reads an entry, works on it for a few clocks and writes it back:
//   BinState "front" (delay-line phase, fill, sample number)   read 0, written 1
//   the delay line (5 samples per bin, entry = bin and phase)    read 1, written 2
//   BinState "hist" (the 162-bit history)                        read 6, written 7
//   BinState "acc" (the signal-level filter)                     read 6, written 8
//   BinState "trig" (the next sample ends a symbol)              read 6, written 16
//   BinState "eval" (the symbol evaluator)                       read 7, written 12
//   the snapshot (162 bits per bin)                              read 7 by every visit, written 8 on a trigger
//   BinState "ctl" (the frame machine)                           read 13, written 15
// The folded datapath is a one-channel receiver per bin only if every visit's read comes after the previous visit's
// write (a RAM returns the last write before the read's clock: zbank_ctl_entry and zbank_eval_entry prove that of
// the two BinStates the other proofs model; the snapshot and the delay line are plain Amaranth memories, whose
// synchronous read port does the same, and by the claims below an entry is never written in a clock that reads it,
// so whether a port is transparent does not matter).
// The memories' read data are cut (free), so everything computed from them (the delay-line phase that picks an
// entry, the trigger that writes the snapshot) is anything at all. The visits are anything at the input (stb_in,
// bin_in, hold free), except that one bin, B, comes back no sooner than 11 clocks after its last strobe (the 12-bin
// bank's period is 12; `GAP10` allows 10, and the proof must fail: "trig" is read at 6 and written at 16).
// Claims, for every entry of bin B (the delay line: and phase P), every clock:
//   - every write to an entry comes exactly its latency (the clocks between the two stages above) after a read of
//     it: a visit writes back what it read, and nothing else writes;
//   - an entry is not read again within that latency, so no read is stale (its previous visit's write has landed);
//   - bin B's visits reach clock 7 and clock 13, where zbank_eval.sv and zbank_frame.sv cut the bank, at least 11
//     clocks apart (those proofs assume 6 and 3).
// The search delay ring (the match count of sample n, read for sample n + 44, 64 entries per bin) is not covered:
// which entry holds which sample is a matter of the per-bin sample number, which the bench checks.
module zbank_sched (input clk);
  localparam BW = `BW;
  (* anyconst *) reg [BW-1:0] B; (* anyconst *) reg [2:0] P;
  always @(*) assume (B < `M);
  (* anyseq *) reg stb_in; (* anyseq *) reg [BW-1:0] bin_in; (* anyseq *) reg [`M-1:0] hold;
  (* anyseq *) reg [15:0] i_in, q_in;
  (* anyseq *) reg [`FW-1:0] front_rd; (* anyseq *) reg [31:0] dl_rd; (* anyseq *) reg [161:0] hist_rd, snap_rd;
  (* anyseq *) reg [29:0] acc_rd; (* anyseq *) reg [5:0] sdel_rd; (* anyseq *) reg trig_rd;
  (* anyseq *) reg [`EW-1:0] eval_rd; (* anyseq *) reg [`CW-1:0] ctl_rd;
  wire [16:0] v; wire [BW-1:0] b [0:16];
  wire v0 = v[0], v1 = v[1], v2 = v[2], v6 = v[6], v7 = v[7], v8 = v[8], v13 = v[13];
  wire [BW-1:0] f_ra, f_wa, h_ra, h_wa, a_ra, a_wa, t_ra, t_wa, e_ra, e_wa, c_ra, c_wa, s_ra, s_wa;
  wire [BW+2:0] d_ra, d_wa;
  wire f_we, h_we, a_we, t_we, e_we, c_we, s_we, d_we;
  bank dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .bin_in(bin_in), .hold(hold),
    .front_rd_i(front_rd), .dl_rd_i(dl_rd), .hist_rd_i(hist_rd), .acc_rd_i(acc_rd), .sdel_rd_i(sdel_rd),
    .trig_rd_i(trig_rd), .snap_rd_i(snap_rd), .eval_rd_i(eval_rd), .ctl_rd_i(ctl_rd),
    .v0_o(v[0]), .b0_o(b[0]), .v1_o(v[1]), .b1_o(b[1]), .v2_o(v[2]), .b2_o(b[2]), .v3_o(v[3]), .b3_o(b[3]),
    .v4_o(v[4]), .b4_o(b[4]), .v5_o(v[5]), .b5_o(b[5]), .v6_o(v[6]), .b6_o(b[6]), .v7_o(v[7]), .b7_o(b[7]),
    .v8_o(v[8]), .b8_o(b[8]), .v9_o(v[9]), .b9_o(b[9]), .v10_o(v[10]), .b10_o(b[10]), .v11_o(v[11]), .b11_o(b[11]),
    .v12_o(v[12]), .b12_o(b[12]), .v13_o(v[13]), .b13_o(b[13]), .v14_o(v[14]), .b14_o(b[14]), .v15_o(v[15]), .b15_o(b[15]),
    .v16_o(v[16]), .b16_o(b[16]),
    .front_rd_bin_o(f_ra), .front_wr_bin_o(f_wa), .front_wr_en_o(f_we),
    .dl_rd_addr_o(d_ra), .dl_wr_addr_o(d_wa), .dl_wr_en_o(d_we),
    .hist_rd_bin_o(h_ra), .hist_wr_bin_o(h_wa), .hist_wr_en_o(h_we),
    .acc_rd_bin_o(a_ra), .acc_wr_bin_o(a_wa), .acc_wr_en_o(a_we),
    .trig_rd_bin_o(t_ra), .trig_wr_bin_o(t_wa), .trig_wr_en_o(t_we),
    .eval_rd_bin_o(e_ra), .eval_wr_bin_o(e_wa), .eval_wr_en_o(e_we),
    .snap_rd_addr_o(s_ra), .snap_wr_addr_o(s_wa), .snap_wr_en_o(s_we),
    .ctl_rd_bin_o(c_ra), .ctl_wr_bin_o(c_wa), .ctl_wr_en_o(c_we));

  // bin B at the bus: hB[k] = it was on the bus k + 1 clocks ago, i.e. it is at stage k now (lemma below); never
  // again within 10 clocks (GAP10: within 9)
  reg [16:0] hB = 0;
  wire sB = stb_in && bin_in == B;
  always @(posedge clk) hB <= {hB[15:0], sB};
`ifdef GAP10
  always @(*) assume (!(sB && |hB[8:0]));
`else
  always @(*) assume (!(sB && |hB[9:0]));
`endif
  genvar k;
  for (k = 0; k < 17; k = k + 1) begin : stage
    always @(*) assert ((v[k] && b[k] == B) == hB[k]);
  end

  // a read of the entry by a visit (the stage's valid bit), and a write to it
  wire rf = v0 && f_ra == B, wf = f_we && f_wa == B;
  wire rd = v1 && d_ra == {B, P}, wd = d_we && d_wa == {B, P};
  wire rh = v6 && h_ra == B, wh = h_we && h_wa == B;
  wire ra = v6 && a_ra == B, wa = a_we && a_wa == B;
  wire rt = v6 && t_ra == B, wt = t_we && t_wa == B;
  wire re = v7 && e_ra == B, we = e_we && e_wa == B;
  wire rs = v7 && s_ra == B, ws = s_we && s_wa == B;
  wire rc = v13 && c_ra == B, wc = c_we && c_wa == B;
  // read history: rX[k] = the entry was read k + 1 clocks ago
  reg [0:0] hf = 0, hd = 0, hh = 0, hs = 0; reg [1:0] ha = 0, hc = 0; reg [9:0] ht = 0; reg [4:0] he = 0;
  reg [9:0] r7 = 0, r13 = 0;
  always @(posedge clk) begin
    hf <= rf; hd <= rd; hh <= rh; hs <= rs;
    ha <= {ha[0], ra}; hc <= {hc[0], rc}; ht <= {ht[8:0], rt}; he <= {he[3:0], re};
    r7 <= {r7[8:0], re}; r13 <= {r13[8:0], rc};
  end
  // Every write to an entry lands exactly its latency after a read of it, and an entry is not read again within
  // that latency: so each read comes after the previous visit's write.
  always @(*) begin
    if (wf) assert (hf[0]);   if (rf) assert (!hf);
    if (wd) assert (hd[0]);   if (rd) assert (!hd);
    if (wh) assert (hh[0]);   if (rh) assert (!hh);
    if (wa) assert (ha[1]);   if (ra) assert (!ha);
    if (wt) assert (ht[9]);   if (rt) assert (!ht);
    if (we) assert (he[4]);   if (re) assert (!he);
    if (ws) assert (hs[0]);   if (rs) assert (!hs);
    if (wc) assert (hc[1]);   if (rc) assert (!hc);
    assert (!(re && |r7));
    assert (!(rc && |r13));
  end
endmodule
