// TunableDdc's oscillator (amaranth_dsp.tunable_ddc) against the specification packages/amaranth-dsp/spec/Nco.md
// (Cryptol), for any constant increment and any strobe pattern. The reference `nco_ref` is the specification's
// `tick`, called once per clock (formal/cryptol.py) with every input strobe and the increment.
// Claim: the signed cosine and sine that the mixer multiplies by (stage-1 registers cos1/sin1, exposed) are the
// specification's `oscillator` of each sample's angle, for every sample, in order: the 32-bit angle, the
// quarter-wave table (which the gateware keeps in a block RAM and reads at an address and its complement) and
// the choice of sign and table direction by quarter.
// The specification's result is one clock after the strobe and the block's is two, so it is carried one clock.
// Lemmas for the induction: the block's phase accumulator is the specification's angle, its increment register
// is the increment, and the quarter it remembers is the top two bits of the angle the last sample had.
module nco_chk (input clk);
  (* anyseq *) reg stb_in; (* anyseq *) reg [11:0] i_in, q_in;
  (* anyconst *) reg [31:0] inc;
  wire signed [15:0] i, q; wire stb; wire [3:0] ra; wire [31:0] ia; wire ep, mu;
  wire signed [16:0] sin1, cos1; wire v1; wire [31:0] h_acc, h_inc; wire [1:0] h_quad0; wire v0;
  tddc dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .inc(inc), .ratio(4'd0), .gain(3'd0),
            .i(i), .q(q), .stb(stb), .ratio_active(ra), .inc_active(ia), .epoch(ep), .muted(mu),
            .sin1_o(sin1), .cos1_o(cos1), .v1_o(v1),
            .acc_o(h_acc), .inc_r_o(h_inc), .quad0_o(h_quad0), .v0_o(v0));
  reg t0 = 1;
  always @(posedge clk) t0 <= 0;
  always @(*) if (t0) assume (!stb_in);       // the increment register loads in the first clock
  wire [31:0] s_angle; wire r_v, s_ok; wire [16:0] r_cos, r_sin;
  nco_ref spec (.clk(clk), .i_valid(stb_in), .i_inc(inc), .s_angle(s_angle),
                .o_valid(r_v), .o_cos(r_cos), .o_sin(r_sin), .ok(s_ok));
  reg [1:0] quarter = 0; reg d_v = 0; reg [16:0] d_cos = 0, d_sin = 0;
  always @(posedge clk) begin
    if (stb_in) quarter <= s_angle[31:30];
    d_v <= r_v; d_cos <= r_cos; d_sin <= r_sin;
  end
  always @(*) begin
    if (!t0) begin assert (h_inc == inc); assert (h_acc == s_angle); end
    assert (v0 == r_v);
    if (v0) assert (h_quad0 == quarter);
    assert (v1 == d_v);
    if (v1) begin assert (cos1 == d_cos); assert (sin1 == d_sin); end
  end
endmodule
