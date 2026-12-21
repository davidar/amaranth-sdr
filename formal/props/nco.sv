// TunableDdc's NCO (amaranth_dsp.tunable_ddc): 32-bit phase accumulator + quarter-wave table (one RAMB18,
// two read ports, quadrant folding) against the model nco_mix: phase p = acc >> 20 of the sample's own
// accumulator value (0 for the first sample); sin/cos = nco_mix's quadrant select of quarter_table()[a] and
// quarter_table()[1023 - a] (ncotab is generated from quarter_table(); the hardware reads its RAM at ~a).
// Claim: for any constant increment and any strobe pattern, the signed sin/cos that the mixer multiplies by
// (stage-1 registers sin1/cos1, exposed) are the model's for every sample, in order.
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
  reg [31:0] gacc = 0; reg [11:0] p0 = 0, p1 = 0;
  always @(posedge clk) begin
    if (stb_in) begin gacc <= gacc + inc; p0 <= gacc[31:20]; end
    p1 <= p0;
  end
  // zero: keeps yosys from folding the p1 register into the golden ROM's read port (memory_dff), whose
  // private address register would then be free state in the induction step
  (* anyconst *) reg [9:0] zero;
  always @(*) assume (zero == 0);
  wire [9:0] ga = p1[9:0] ^ zero, gna = (10'd1023 - p1[9:0]) ^ zero;
  wire [15:0] ta, tn;
  ncotab tab_a (.a(ga), .t(ta));
  ncotab tab_n (.a(gna), .t(tn));
  wire signed [16:0] sa = {1'b0, ta}, sn = {1'b0, tn};
  reg signed [16:0] gs, gc;
  always @(*) case (p1[11:10])
    2'd0: begin gs = sa;  gc = sn;  end
    2'd1: begin gs = sn;  gc = -sa; end
    2'd2: begin gs = -sa; gc = -sn; end
    default: begin gs = -sn; gc = sa; end
  endcase
  // induction lemmas: the accumulator and its increment register track the reference
  always @(*) if (!t0) begin
    assert (h_inc == inc); assert (h_acc == gacc);
    if (v0) assert (h_quad0 == p0[11:10]);
  end
  always @(*) if (v1) begin
    assert (sin1 == gs);
    assert (cos1 == gc);
  end
endmodule
