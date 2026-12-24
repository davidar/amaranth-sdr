// ZigbeeRx (amaranth_ieee802154.rx): the counter of its symbol evaluator against `candidate` of the receiver
// specification packages/amaranth-ieee802154/spec/Frame.md, which is `count` of `masked`. With the snapshot and the
// step registers (offset eo, symbol es) free (every clock, any value):
//   - the XOR stage holds `masked` of the snapshot and the step {eo, es} of the clock before;
//   - the popcount gives `count` of the XOR stage 3 clocks earlier.
// So the count is `candidate` of the snapshot and step of 4 clocks earlier. zrx_eval.sv proves the rest of the
// evaluator against `evaluateCounted` with this count.
module zrx_count (input clk);
  (* anyseq *) reg stb_in; (* anyseq *) reg [15:0] i_in, q_in;
  (* anyseq *) reg [161:0] snap; (* anyseq *) reg [1:0] eo; (* anyseq *) reg [3:0] es;
  wire [159:0] ex; wire [7:0] cnt, data, seq, energy; wire [6:0] length; wire [15:0] rssi;
  wire stb, sof, eof, crc_ok, ack_req, busy, carrier;
  zrx dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in),
    .snap_i(snap), .eo_i(eo), .es_i(es), .ex_o(ex), .eval_cnt_o(cnt),
    .data(data), .stb(stb), .sof(sof), .length(length), .eof(eof), .crc_ok(crc_ok), .ack_req(ack_req), .seq(seq),
    .rssi(rssi), .busy(busy), .energy(energy), .carrier(carrier));
  wire [159:0] x;
  masked_ref m (.a0(snap), .a1({eo, es}), .out(x));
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
