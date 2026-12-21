// Halfband2(in_bits=B) (amaranth_dsp.interp) against the specification packages/amaranth-dsp/spec/Halfband.md
// (Cryptol), for any samples and any pattern of requests. Three reference circuits come from the specification
// at sample width B (formal/cryptol.py): halfband_ref = `tick`, called once per clock with every request and
// the input sample; weighted_ref = `weighted` (the exact weighted sum of eight samples); finish_ref = `finish`,
// the rest of `between` (divide by 8192 rounding down, clamp to B bits).
// Claims, every clock:
//   - the block's phase and its sample registers x0 .. x7 are the specification's `odd` and history;
//   - take (the block asking its source for a sample) == a request on the specification's even phase;
//   - stb_out fires exactly 2 clocks after a request. After an even request i, q are the specification's
//     answer (the delayed input sample). After an odd request, the block's sum register is `weighted` of the
//     history it had, and i, q are `finish` of that sum: together `between` of the history, the
//     specification's answer. That `tick` gives exactly that composition is proved by Cryptol in
//     test_formal.py (test_split_proofs_cover_the_whole_step).
// The odd answer is claimed in those two steps, and weighted_ref is written with one multiplier per weight as
// the block is (and proved equal to `weighted`), because a solver cannot match the block's four multipliers
// against SAW's export of the sum, which has one multiplier per sample.
// `define B
module halfband_chk (input clk);
  (* anyseq *) reg stb;
  (* anyseq *) reg [`B-1:0] i_in, q_in;
  wire take; wire [`B-1:0] i, q; wire stb_out;
  wire [8*`B-1:0] h_i, h_q; wire h_phase; wire [`B+19:0] h_sum_i, h_sum_q;
  hb dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .take(take), .stb(stb), .i(i), .q(q), .stb_out(stb_out),
          .phase_o(h_phase), .sum_i_o(h_sum_i), .sum_q_o(h_sum_q),
          .xi0_o(h_i[8*`B-1:7*`B]), .xi1_o(h_i[7*`B-1:6*`B]), .xi2_o(h_i[6*`B-1:5*`B]), .xi3_o(h_i[5*`B-1:4*`B]),
          .xi4_o(h_i[4*`B-1:3*`B]), .xi5_o(h_i[3*`B-1:2*`B]), .xi6_o(h_i[2*`B-1:`B]), .xi7_o(h_i[`B-1:0]),
          .xq0_o(h_q[8*`B-1:7*`B]), .xq1_o(h_q[7*`B-1:6*`B]), .xq2_o(h_q[6*`B-1:5*`B]), .xq3_o(h_q[5*`B-1:4*`B]),
          .xq4_o(h_q[4*`B-1:3*`B]), .xq5_o(h_q[3*`B-1:2*`B]), .xq6_o(h_q[2*`B-1:`B]), .xq7_o(h_q[`B-1:0]));
  wire [8*`B-1:0] s_i, s_q; wire s_odd, s_ok, r_v; wire [`B-1:0] r_i, r_q;
  halfband_ref spec (.clk(clk), .i_request(stb), .i_i(i_in), .i_q(q_in), .s_i(s_i), .s_q(s_q), .s_odd(s_odd),
                     .o_valid(r_v), .o_i(r_i), .o_q(r_q), .ok(s_ok));
  // one clock after a request: which kind it was, the history the block had, the specification's answer
  reg v1 = 0, odd1 = 0; reg [8*`B-1:0] hi1 = 0, hq1 = 0;
  // two clocks after: the same, and the sum the block had formed
  reg v2 = 0, odd2 = 0; reg [`B-1:0] d_i = 0, d_q = 0; reg [`B+19:0] sum_i2 = 0, sum_q2 = 0;
  always @(posedge clk) begin
    v1 <= stb; odd1 <= s_odd; hi1 <= h_i; hq1 <= h_q;
    v2 <= v1; odd2 <= odd1; d_i <= r_i; d_q <= r_q; sum_i2 <= h_sum_i; sum_q2 <= h_sum_q;
  end
  wire [`B+19:0] w_i, w_q; wire [`B-1:0] f_i, f_q;
  weighted_ref wi (.a0(hi1), .out(w_i));
  weighted_ref wq (.a0(hq1), .out(w_q));
  finish_ref fi (.a0(sum_i2), .out(f_i));
  finish_ref fq (.a0(sum_q2), .out(f_q));
  always @(*) begin
    assert (h_phase == s_odd); assert (h_i == s_i); assert (h_q == s_q);
    assert (take == (stb && !s_odd));
    assert (v1 == r_v);
    if (v1 && odd1) begin assert (h_sum_i == w_i); assert (h_sum_q == w_q); end
    assert (stb_out == v2);
    if (stb_out && !odd2) begin assert (i == d_i); assert (q == d_q); end
    if (stb_out && odd2) begin assert (i == f_i); assert (q == f_q); end
  end
endmodule
