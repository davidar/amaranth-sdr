// ZigbeeRxBank (amaranth_ieee802154.fold): the counter of its symbol evaluator against `candidate` of the receiver
// specification packages/amaranth-ieee802154/spec/Frame.md, the mismatches of the candidate (offset, symbol) a step
// is on, which is `count` of `masked`. With the evaluator and snapshot RAMs' read data free (every clock, any value):
//   - the XOR stage (clock 9) holds `masked` of the snapshot and the step k read at clock 8;
//   - the popcount (clocks 10-12) gives `count` of the XOR stage 3 clocks earlier.
// So the count at clock 12 is `candidate` of what clock 8 read. zbank_eval.sv proves the rest of the evaluator
// against `evaluateCounted` with this count.
module zbank_count (input clk);
  localparam EW = `EW;
  (* anyseq *) reg stb_in; (* anyseq *) reg [`BW-1:0] bin_in; (* anyseq *) reg [`M-1:0] hold;
  (* anyseq *) reg [15:0] i_in, q_in;
  (* anyseq *) reg [EW-1:0] eval_rd; (* anyseq *) reg [161:0] snap_rd;
  wire [159:0] ex; wire [7:0] cnt;
  bank dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .bin_in(bin_in), .hold(hold),
    .eval_rd_i(eval_rd), .snap_rd_i(snap_rd), .ex_o(ex), .eval_cnt_o(cnt));
  wire [159:0] x;
  masked_ref m (.a0(snap_rd), .a1(eval_rd[`O_k +: 6]), .out(x));
  wire [7:0] c;
  count_ref n_ (.a0(ex), .out(c));
  reg [159:0] xd; reg [7:0] cd [0:2]; reg [2:0] n = 0;
  integer j;
  always @(posedge clk) begin
    xd <= x; cd[0] <= c; for (j = 1; j < 3; j = j + 1) cd[j] <= cd[j-1];
    if (n != 4) n <= n + 1;
  end
  always @(*) begin
    if (n >= 1) assert (ex == xd);
    if (n >= 3) assert (cnt == cd[2]);
  end
endmodule
