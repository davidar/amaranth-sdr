// ZigbeeRx (amaranth_ieee802154.rx): its symbol evaluator, the 48 candidates one per clock, against the receiver
// specification packages/amaranth-ieee802154/spec/Frame.md, function `evaluateCounted`: `evaluate` (which reaches
// the decision `decide` 48 steps after a trigger: property evaluateDecides there) given the count of the candidate
// a step is on. zrx_count.sv proves that the receiver's count is `candidate` of its snapshot and step 4 clocks
// earlier; here the count is free, and the claim is that those are the specification's snapshot and step.
//
// The receiver is cut where its evaluator begins: the 162-bit history and the signals its trigger is made of (the
// sample strobe history, the frame state, the target and its valid bit, the sample number) are free, every clock,
// so the trigger and the history it snapshots are anything. Triggers are at least 48 clocks apart (the 48
// candidates take 48 clocks, and in the receiver a symbol is 160 samples, at least 640 clocks): ZigbeeRx does not
// abandon the counts of a run that is still in its popcount pipeline, where the specification would.
// The reference `eval_ref` runs 4 clocks behind the receiver (the count's pipeline): called every clock with the
// trigger and history of 4 clocks earlier and the receiver's count of now.
// Claims, every clock:
//   - whether the evaluator ran 4 clocks ago, its step and its snapshot then are the specification's now (so the
//     count of now is `candidate` of the specification's snapshot and step: `evaluate`'s own count);
//   - its best count, symbol and offset are the specification's, and its decision (`dec`, with best count, symbol
//     and offset) comes exactly when the specification's.
module zrx_eval (input clk);
  (* anyseq *) reg [12:0] vs; (* anyseq *) reg [2:0] state; (* anyseq *) reg tgt_ok, stb_in;
  (* anyseq *) reg [15:0] tag, tgt1, i_in, q_in; (* anyseq *) reg [161:0] hist; (* anyseq *) reg [7:0] cnt;
  wire eval_run, dec; wire [3:0] es, bsym; wire [1:0] eo, bo; wire [7:0] bh; wire [161:0] snap;
  wire [7:0] data, seq, energy; wire [6:0] length; wire [15:0] rssi;
  wire stb, sof, eof, crc_ok, ack_req, busy, carrier;
  zrx dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in),
    .vs_i(vs), .state_i(state), .tgt_ok_i(tgt_ok), .tag_i(tag), .tgt1_i(tgt1), .hist_i(hist), .eval_cnt_i(cnt),
    .data(data), .stb(stb), .sof(sof), .length(length), .eof(eof), .crc_ok(crc_ok), .ack_req(ack_req), .seq(seq),
    .rssi(rssi), .busy(busy), .energy(energy), .carrier(carrier),
    .eval_run_o(eval_run), .es_o(es), .eo_o(eo), .snap_o(snap), .bh_o(bh), .bsym_o(bsym), .bo_o(bo), .dec_o(dec));

  // ZigbeeRx's trigger, from the free signals it is made of (rx.py, "symbol evaluator")
  wire trig = vs[8] && state != 0 && tgt_ok && tag == tgt1;
  reg [6:0] since = 127;
  always @(posedge clk) since <= trig ? 7'd0 : (since == 127 ? 7'd127 : since + 7'd1);
  always @(*) assume (!trig || since >= 48);

  // the receiver's trigger, history and evaluator registers, 4 clocks late
  reg [3:0] t_d = 0, r_d = 0; reg [161:0] h_d [0:3], n_d [0:3]; reg [5:0] k_d [0:3];
  integer j;
  initial for (j = 0; j < 4; j = j + 1) begin h_d[j] = 0; n_d[j] = 0; k_d[j] = 0; end
  always @(posedge clk) begin
    t_d <= {t_d[2:0], trig}; r_d <= {r_d[2:0], eval_run};
    h_d[0] <= hist; n_d[0] <= snap; k_d[0] <= {eo, es};
    for (j = 1; j < 4; j = j + 1) begin h_d[j] <= h_d[j-1]; n_d[j] <= n_d[j-1]; k_d[j] <= k_d[j-1]; end
  end

  wire s_run, o_dec; wire [5:0] s_k; wire [7:0] s_best, o_best; wire [3:0] s_sym, o_sym; wire [1:0] s_off, o_off;
  wire [161:0] s_snap;
  eval_ref spec (.clk(clk), .i_valid(1'b1), .i_hold(1'b0), .i_trigger(t_d[3]), .i_history(h_d[3]), .i_count(cnt),
    .s_run(s_run), .s_k(s_k), .s_best(s_best), .s_sym(s_sym), .s_off(s_off), .s_snap(s_snap),
    .o_decided(o_dec), .o_best(o_best), .o_sym(o_sym), .o_off(o_off));

  // the specification's trigger: clocks since it
  reg [6:0] since4 = 127;
  always @(posedge clk) since4 <= t_d[3] ? 7'd0 : (since4 == 127 ? 7'd127 : since4 + 7'd1);

  always @(*) begin
    assert (r_d[3] == s_run);
    if (s_run) begin assert (k_d[3] == s_k); assert (n_d[3] == s_snap); end
    if (s_run && s_k != 0) begin assert (bh == s_best); assert (bsym == s_sym); assert (bo == s_off); end
    assert (dec == o_dec);
    if (dec) begin assert (bh == o_best); assert (bsym == o_sym); assert (bo == o_off); end
    // lemmas for the induction: the clocks since the last trigger are the specification's step, the receiver's
    // registers are those of 4 clocks later
    assert (s_run == (since4 < 48)); if (s_run) assert (since4 == s_k);
    for (j = 0; j < 4; j = j + 1) assert (t_d[j] == (since == j));
    if (since >= 4 && since < 127) assert (since4 == since - 4);
    if (since == 127) assert (since4 >= 123);
    if (since < 4) assert (since4 >= 44 + since);
  end
endmodule
