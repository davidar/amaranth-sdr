// Fft(n): the strobe pipeline, for ANY stb_in pattern (gaps anywhere, of any length).
// Contract (assumption): sof_in, when taken (sof_in & stb_in), is on the n-strobe grid set by the first
// taken sof_in (or is the first). Claims, every clock:
//   stb_out == (stb_in one clock ago) & (at least LAT strobes taken since the first sof, counting it)
//   sof_out == the same, & the strobe taken LAT-1 strobes before the last one sat at position 0 of the frame
//             grid (sof_in is needed once; frames then repeat every N strobes; repeating it is allowed)
// i.e. every strobe in gives exactly one strobe out, LAT strobes later, and sof travels with its sample.
// With `define ANYSOF R the grid assumption is dropped: sof_in may come anywhere, each taken sof_in restarts
// the reference grid, and the sof_out claim is made only once more than R strobes have passed since the
// last off-grid sof_in (the stb_out claim stays unconditional). The smallest R that proves is the
// recovery time of the output frame marking after a misplaced sof.
// `define N, LAT
module fft_ctrl (input clk);
  (* anyseq *) reg stb_in, sof_in;
  (* anyseq *) reg [15:0] i_in, q_in;
  wire [`OW-1:0] i_out, q_out; wire stb_out, sof_out;
  fft dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .sof_in(sof_in),
           .i_out(i_out), .q_out(q_out), .stb_out(stb_out), .sof_out(sof_out));
  wire take = stb_in & sof_in;
  wire grid0 = take || (seen && pos == 0);    // this strobe carries sample 0 of a frame
  reg seen = 0; reg [7:0] pos = 0;            // strobes since the last taken sof, mod N
  reg [`LAT-1:0] dl = 0;                      // frame-start flag of the last LAT strobes, strobe domain
  reg [7:0] age = 0; reg p_stb = 0;
`ifndef ANYSOF
  always @(*) if (take && seen) assume (pos == 0);
`endif
  always @(posedge clk) begin
    p_stb <= stb_in;
    if (stb_in) begin
      dl <= {dl[`LAT-2:0], grid0};
      pos <= take ? (`N == 1 ? 0 : 1) : (pos == `N - 1 ? 0 : pos + 1);
      if (take) seen <= 1;
      if ((seen || take) && age != `LAT) age <= age + 1;
    end
  end
  wire live = age == `LAT;
  reg [9:0] since_bad = 10'h3ff;              // strobes since the last off-grid sof_in (saturating)
  always @(posedge clk) if (stb_in) begin
    if (take && seen && pos != 0) since_bad <= 0;
    else if (since_bad != 10'h3ff) since_bad <= since_bad + 1;
  end
`ifdef ANYSOF
  wire settled = since_bad > `ANYSOF;
`else
  wire settled = 1;
`endif
  always @(*) begin
    assert (stb_out == (p_stb && live));
    if (settled) assert (sof_out == (p_stb && live && dl[`LAT-1]));
  end
endmodule
