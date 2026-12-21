// Premix(-1 MHz) (amaranth_dsp.premix): the oscillator against premix_model: sample n (counted in strobes
// from reset) is multiplied by table entry (n * step) mod 60. Claim: at every stage-0 valid, the registered
// sample is the input of that strobe and the registered cos/sin are the model's for that sample index. The
// rest (one sum of two products, floor to 16 bits) is the model's expression written the same way.
module premix_chk (input clk);
  (* anyseq *) reg stb_in; (* anyseq *) reg [11:0] i_in, q_in;
  wire signed [15:0] i, q; wire stb;
  wire signed [11:0] c0, s0, i0, q0; wire v0;
  pm dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .i(i), .q(q), .stb(stb),
          .c0_o(c0), .s0_o(s0), .i0_o(i0), .q0_o(q0), .v0_o(v0));
  reg [5:0] n = 0;                              // sample index mod 60
  reg [11:0] pi = 0, pq = 0; reg [5:0] pn = 0;
  always @(posedge clk) if (stb_in) begin
    n <= (n == 59) ? 0 : n + 1; pi <= i_in; pq <= q_in; pn <= n;
  end
  wire signed [11:0] gc, gs;
  osctab tab (.k(pn), .c(gc), .s(gs));
  always @(*) if (v0) begin
    assert (i0 == pi); assert (q0 == pq); assert (c0 == gc); assert (s0 == gs);
  end
endmodule
