// Pfb(m): the strobe pipeline. Contract (assumption): two input strobes are never on adjacent clocks
// (>= 2 clocks apart; the documented 60 MS/s strobe is exactly every 2nd clock, a special case).
// Claim: input samples 0, D, 2D, ... (D = m/2, counted from reset) each start a frame: exactly M output
// strobes on M consecutive clocks, the first LAT clocks after that sample's strobe, sof on the first and
// only on the first, and no output strobe at any other time.
// With `define EXACT2 the strobe is assumed to come exactly every 2nd clock once it has started, and the
// extra claim is that the output strobe, once up, never drops (the FFT's clock enable is then constant 1).
// `define M, LAT, W (output width)
module pfb_ctrl (input clk);
  (* anyseq *) reg stb_in;
  (* anyseq *) reg [15:0] i_in, q_in;
  wire [`W-1:0] i, q; wire stb, sof;
  pfb dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .i(i), .q(q), .stb(stb), .sof(sof));
  reg p_stb = 0; reg [7:0] ph = 0;            // input sample count mod D
  reg [`LAT+`M-2:0] dl = 0;                   // dl[k]: a frame-starting strobe k+1 clocks ago
  wire trig = stb_in && ph == 0;
  always @(*) if (p_stb) assume (!stb_in);
`ifdef EXACT2
  reg started = 0;
  always @(*) if (started && !p_stb) assume (stb_in);
`endif
  always @(posedge clk) begin
    p_stb <= stb_in;
`ifdef EXACT2
    if (stb_in) started <= 1;
`endif
    if (stb_in) ph <= (ph == `M / 2 - 1) ? 0 : ph + 1;
    dl <= {dl[`LAT+`M-3:0], trig};
  end
  wire ref_sof = dl[`LAT-1];
  wire ref_stb = |dl[`LAT+`M-2:`LAT-1];
  always @(*) begin
    assert (stb == ref_stb);
    assert (sof == ref_sof);
  end
`ifdef EXACT2
  reg up = 0;
  always @(posedge clk) if (stb) up <= 1;
  always @(*) if (up) assert (stb);
`endif
endmodule
