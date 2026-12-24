// ZigbeeRxBank (amaranth_ieee802154.fold): its symbol evaluator, one of the 48 candidates per visit, for every bin,
// against the receiver specification packages/amaranth-ieee802154/spec/Frame.md (Cryptol), function
// `evaluateCounted`: `evaluate` (which reaches the decision `decide` 48 steps after a trigger: property
// evaluateDecides there) given the count of the candidate a step is on. zbank_count.sv proves that the bank's count
// at clock 12 is `candidate` of the snapshot and step read at clock 8; here the count is free, and the claim is
// that what clock 8 reads is the specification's snapshot and step.
//
// The bank keeps each bin's evaluator state (running, step k, best count, symbol, offset) in a RAM (BinState "eval",
// read at clock 7, written at the end of 12) and the history snapshot in another (written at clock 8 on a trigger,
// read at 7 by every visit). Between them, a visit selects window and pattern for step k (8), XORs and masks (9),
// counts the mismatches (10-12) and keeps the better candidate (12). The proof follows one bin B (anyconst):
//   - The datapath is cut at clock 7: the valid / bin / hold bits, the trigger (the sample after a symbol's
//     expected end, from the bank's per-bin trigger state) and the history the snapshot would take are free, every
//     clock. Bin B comes back to clock 7 no sooner than 6 clocks after its last visit there (the bank's period is
//     12; `GAP5` allows 5, and the proof must then fail).
//   - Both RAMs' read data are cut and come from one-entry models of entry B (as in zbank_frame.sv), driven by the
//     bank's own ports; every other entry reads as anything. zbank_eval_entry proves the evaluator's BinState is
//     this model; the snapshot is a plain Amaranth memory with a synchronous read port (zbank_sched.sv). The count
//     (clock 12) is cut too: anything.
//   - The reference `eval_ref` is the specification's `evaluateCounted`, called once per clock: valid on a visit
//     of B at clock 12, with that visit's hold and trigger bits, its history and the bank's count.
// Claims, every clock:
//   - a visit of B that will step reads (clock 8) the specification's snapshot and step k: the count zbank_count.sv
//     proves is then `candidate` of the specification's snapshot and step, i.e. `evaluate`'s own;
//   - whether B's evaluator runs is the specification's; while it runs, its step is the specification's, and from
//     the first step on its best count, symbol and offset are too, and the snapshot it works on is the
//     specification's;
//   - the decision for B leaves the evaluator (dec13, read by the frame machine at clock 13) exactly when the
//     specification decides, with the specification's best count, symbol and offset.
module zbank_eval (input clk);
  localparam EW = `EW, BW = `BW;
  (* anyconst *) reg [BW-1:0] B;
  always @(*) assume (B < `M);
  (* anyseq *) reg v7, h7, trig8, stb_in;
  (* anyseq *) reg [BW-1:0] b7, bin_in;
  (* anyseq *) reg [161:0] hn8, snap_junk;
  (* anyseq *) reg [15:0] i_in, q_in;
  (* anyseq *) reg [`M-1:0] hold;
  (* anyseq *) reg [EW-1:0] junk;
  (* anyseq *) reg [7:0] cnt;

  // entry B of the evaluator RAM and of the snapshot RAM, as one-entry RAMs
  reg [EW-1:0] shadow = 0, rd_model;
  reg [161:0] snap = 0, snap_model;
  wire [EW-1:0] wr;
  wire [BW-1:0] rd_bin, wr_bin, snr_addr, snw_addr, b8, b9, b10, b11, b12, b13;
  wire wr_en, snw_en, v8, v9, v10, v11, v12, v13, h12, trig12, dec13;
  wire [161:0] snw_data; wire [EW-1:0] E9, E12;
  wire [7:0] bh13; wire [3:0] bsym13; wire [1:0] bo13;
  always @(posedge clk) begin
    rd_model <= (rd_bin == B) ? shadow : junk;
    if (wr_en && wr_bin == B) shadow <= wr;
    snap_model <= (snr_addr == B) ? snap : snap_junk;
    if (snw_en && snw_addr == B) snap <= snw_data;
  end

  bank dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .bin_in(bin_in), .hold(hold),
    .v7_i(v7), .b7_i(b7), .h7_i(h7), .trig8_i(trig8), .hn8_i(hn8), .eval_rd_i(rd_model), .snap_rd_i(snap_model),
    .eval_cnt_i(cnt),
    .v8_o(v8), .b8_o(b8), .v9_o(v9), .b9_o(b9), .v10_o(v10), .b10_o(b10), .v11_o(v11), .b11_o(b11),
    .v12_o(v12), .b12_o(b12), .h12_o(h12), .trig12_o(trig12), .v13_o(v13), .b13_o(b13),
    .dec13_o(dec13), .bh13_o(bh13), .bsym13_o(bsym13), .bo13_o(bo13),
    .eval_rd_bin_o(rd_bin), .eval_wr_o(wr), .eval_wr_bin_o(wr_bin), .eval_wr_en_o(wr_en),
    .snap_rd_addr_o(snr_addr), .snap_wr_addr_o(snw_addr), .snap_wr_en_o(snw_en), .snap_wr_data_o(snw_data),
    .E9_o(E9), .E12_o(E12));

  // the history as clock 12 sees it (the snapshot RAM is written with it at clock 8)
  reg [161:0] hist9 = 0, hist10 = 0, hist11 = 0, hist12 = 0;
  always @(posedge clk) begin hist9 <= hn8; hist10 <= hist9; hist11 <= hist10; hist12 <= hist11; end

  wire visit = v12 && b12 == B;
  wire s_run, o_dec; wire [5:0] s_k; wire [7:0] s_best, o_best; wire [3:0] s_sym, o_sym; wire [1:0] s_off, o_off;
  wire [161:0] s_snap;
  eval_ref spec (.clk(clk), .i_valid(visit), .i_hold(h12), .i_trigger(trig12), .i_history(hist12), .i_count(cnt),
    .s_run(s_run), .s_k(s_k), .s_best(s_best), .s_sym(s_sym), .s_off(s_off), .s_snap(s_snap),
    .o_decided(o_dec), .o_best(o_best), .o_sym(o_sym), .o_off(o_off));

  wire h_run = shadow[`O_run]; wire [5:0] h_k = shadow[`O_k +: 6]; wire [7:0] h_bh = shadow[`O_bh +: 8];
  wire [3:0] h_bsym = shadow[`O_bsym +: 4]; wire [1:0] h_bo = shadow[`O_bo +: 2];

  // bin B comes back to clock 7 no sooner than 6 clocks after its last visit there (7: read, 12: write)
  wire B7 = v7 && b7 == B, B8 = v8 && b8 == B, B9 = v9 && b9 == B, B10 = v10 && b10 == B, B11 = v11 && b11 == B;
`ifdef GAP5
  always @(*) assume (!(B7 && (B8 || B9 || B10 || B11)));
`else
  always @(*) assume (!(B7 && (B8 || B9 || B10 || B11 || visit)));
`endif

  always @(*) begin
    // the state written back for B is the specification's
    assert (h_run == s_run);
    if (s_run) begin
      assert (h_k == s_k);
      assert (s_k <= 47);
      if (s_k != 0) begin assert (h_bh == s_best); assert (h_bsym == s_sym); assert (h_bo == s_off); end
      if (!(B9 || B10 || B11 || visit)) assert (snap == s_snap);   // not while a visit is between the RAM write (8) and 12
    end
    // the count's inputs: a visit that steps (the evaluator runs and the visit is no trigger or hold, which
    // clock 8 does not know yet) reads the specification's snapshot and step
    if (B8 && s_run) begin assert (snap_model == s_snap); assert (rd_model[`O_k +: 6] == s_k); end
    // the decision
    assert ((v13 && b13 == B && dec13) == o_dec);
    if (o_dec) begin assert (bh13 == o_best); assert (bsym13 == o_sym); assert (bo13 == o_off); end
    // lemmas for the induction: no two visits of B in flight; a visit reads what the previous one wrote
    assert (!(B8 && (B9 || B10 || B11 || visit)) && !(B9 && (B10 || B11 || visit)) && !(B10 && (B11 || visit))
            && !(B11 && visit));
`ifndef GAP5
    if (B8) begin assert (rd_model == shadow); assert (snap_model == snap); end
    if (B9) assert (E9 == shadow);
    if (visit) assert (E12 == shadow);
`endif
  end
endmodule
