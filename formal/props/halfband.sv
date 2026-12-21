// Halfband2(in_bits=B) (amaranth_dsp.interp): output against EXACT arithmetic, any stb pattern.
// Reference: the history of taken input samples x[0] (newest) .. x[7], snapshotted with the phase at every
// output request (stb) and carried 2 clocks to the matching stb_out. Claims at every stb_out:
//   even phase: out == x[3] exactly (the delayed input);
//   odd phase:  with S = sum_k tap_k * (x[a_k] + x[b_k]) computed in 48-bit arithmetic (exact) and E = S / 2^13
//               the exact interpolated value, out == clamp(floor(E)) to B bits: i.e. when E is in range,
//               0 <= E - out < 1 LSB (truncation, never rounding up, never wrapping), else out is the rail.
// `define B, T1..T4 (taps for offsets 1,3,5,7)
module halfband_chk (input clk);
  (* anyseq *) reg stb;
  (* anyseq *) reg signed [`B-1:0] i_in, q_in;
  wire take; wire signed [`B-1:0] i, q; wire stb_out;
  hb dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .take(take), .stb(stb), .i(i), .q(q), .stb_out(stb_out));
  reg signed [`B-1:0] xi [0:7], xq [0:7];
  integer a;
  initial for (a = 0; a < 8; a = a + 1) begin xi[a] = 0; xq[a] = 0; end
  reg ph = 0;                                  // the reference's own phase: even (0) requests take a sample
  always @(*) assert (take == (stb && !ph));
  always @(posedge clk) begin
    if (stb) ph <= !ph;
    if (take) begin
      for (a = 7; a > 0; a = a - 1) begin xi[a] <= xi[a - 1]; xq[a] <= xq[a - 1]; end
      xi[0] <= i_in; xq[0] <= q_in;
    end
  end
  function signed [47:0] S(input signed [`B-1:0] x0, x1, x2, x3, x4, x5, x6, x7);
    S = `T1 * ($signed({{48-`B{x4[`B-1]}}, x4}) + x3) + `T2 * ($signed({{48-`B{x5[`B-1]}}, x5}) + x2)
      + `T3 * ($signed({{48-`B{x6[`B-1]}}, x6}) + x1) + `T4 * ($signed({{48-`B{x7[`B-1]}}, x7}) + x0);
  endfunction
  wire signed [47:0] si = S(xi[0], xi[1], xi[2], xi[3], xi[4], xi[5], xi[6], xi[7]);
  wire signed [47:0] sq = S(xq[0], xq[1], xq[2], xq[3], xq[4], xq[5], xq[6], xq[7]);
  // pipeline the reference result to the output clock
  reg v1 = 0, v2 = 0, p1 = 0, p2 = 0;
  reg signed [47:0] si1 = 0, sq1 = 0, si2 = 0, sq2 = 0;
  reg signed [`B-1:0] ei1 = 0, eq1 = 0, ei2 = 0, eq2 = 0;
  always @(posedge clk) begin
    v1 <= stb; p1 <= ph; si1 <= si; sq1 <= sq; ei1 <= xi[3]; eq1 <= xq[3];
    v2 <= v1; p2 <= p1; si2 <= si1; sq2 <= sq1; ei2 <= ei1; eq2 <= eq1;
  end
  localparam signed [47:0] HI = (48'sd1 <<< (`B - 1)) - 1, LO = -(48'sd1 <<< (`B - 1));
  function signed [47:0] fl(input signed [47:0] s); fl = s >>> 13; endfunction
  function signed [47:0] cl(input signed [47:0] e); cl = e > HI ? HI : (e < LO ? LO : e); endfunction
  wire signed [47:0] wi = i, wq = q;
  always @(*) begin
    assert (stb_out == v2);
    if (stb_out && !p2) begin assert (i == ei2); assert (q == eq2); end
    if (stb_out && p2) begin
      assert (wi == cl(fl(si2)));
      assert (wq == cl(fl(sq2)));
      // the same claim spelled as the error bound against the exact value, when not clipped
      if (fl(si2) <= HI && fl(si2) >= LO) assert (wi * 8192 <= si2 && si2 < (wi + 1) * 8192);
    end
  end
endmodule
