// Premix(-1 MHz) (amaranth_dsp.premix) against the specification packages/amaranth-dsp/spec/Premix.md (Cryptol),
// for any samples and any strobe pattern. Three reference circuits come from the specification
// (formal/cryptol.py): premix_ref = `tick`, called once per clock with every input sample and step = 1;
// osc_ref = `oscillator` (the table); rot_ref = `rotate` (both products, the sums, the floor to 16 bits).
// Claims, every clock:
//   - the block's table index is the specification's phase, which stays inside the 60-entry table;
//   - one clock after a sample (v0), the block holds that sample and the specification's oscillator value for
//     that sample's phase;
//   - stb fires exactly 3 clocks after stb_in, and i, q are then the specification's `rotate` of what the block
//     held, i.e. `mix` of that sample with its phase. That the specification's `tick` gives exactly that
//     composition is proved by Cryptol in test_formal.py (test_split_proofs_cover_the_whole_step).
// The claim is made in these two steps, table then arithmetic, because a solver cannot match the block's
// multipliers against the specification's when the operands reach them through differently built table
// lookups; given the same operands it can.
module premix_chk (input clk);
  (* anyseq *) reg stb_in; (* anyseq *) reg [11:0] i_in, q_in;
  wire signed [15:0] i, q; wire stb; wire [5:0] idx;
  wire [11:0] c0, s0, i0, q0; wire v0;
  pm dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .i(i), .q(q), .stb(stb), .idx_o(idx),
          .c0_o(c0), .s0_o(s0), .i0_o(i0), .q0_o(q0), .v0_o(v0));
`ifndef STEP
`define STEP 6'd1
`endif
  wire s_ok, r_v; wire [5:0] s_phase; wire [15:0] r_i, r_q;
  premix_ref spec (.clk(clk), .i_valid(stb_in), .i_step(`STEP), .i_i(i_in), .i_q(q_in),
                   .s_phase(s_phase), .o_valid(r_v), .o_i(r_i), .o_q(r_q), .ok(s_ok));
  // the sample taken at the last strobe, and the specification's phase for it
  reg [5:0] pn = 0; reg [11:0] pi = 0, pq = 0;
  always @(posedge clk) if (stb_in) begin pn <= s_phase; pi <= i_in; pq <= q_in; end
  wire [11:0] gc, gs;
  osc_ref tab (.a0(pn), .out({gc, gs}));
  // what the block held one clock after the sample, carried to the clock of its output
  reg v1 = 0, v2 = 0; reg [11:0] c1 = 0, s1 = 0, i1 = 0, q1 = 0, c2 = 0, s2 = 0, i2 = 0, q2 = 0;
  always @(posedge clk) begin
    v1 <= v0; c1 <= c0; s1 <= s0; i1 <= i0; q1 <= q0;
    v2 <= v1; c2 <= c1; s2 <= s1; i2 <= i1; q2 <= q1;
  end
  wire [15:0] wi, wq;
  rot_ref rot (.a0(c2), .a1(s2), .a2(i2), .a3(q2), .out({wi, wq}));
  always @(*) begin
    assert (s_ok);
    assert (idx == s_phase);
    assert (v0 == r_v);
    if (v0) begin assert (i0 == pi); assert (q0 == pq); assert (c0 == gc); assert (s0 == gs); end
    assert (stb == v2);
    if (stb) begin assert (i == wi); assert (q == wq); end
  end
endmodule
