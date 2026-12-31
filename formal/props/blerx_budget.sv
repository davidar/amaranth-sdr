// BleRx's per-sample budget ("needs >= 27 clocks between input strobes", rx.py header), stated as a
// property: if input strobes are at least SPACE clocks apart, then (a) a strobe never arrives while the
// iterative CORDIC is still running (it would restart it, losing the previous sample's phase), (b) a
// correlator run never starts while the previous one is still reading taps, and (c) between a run's start
// (swr1) and its last accumulation (lastE, where the sample-phase and RSSI tags rph/ema_run are taken) no new
// sample is written (swr), so the tags belong to the run. Proved for SPACE = the
// documented budget; a BMC counterexample for SPACE - 1 shows the budget is tight.
// `define SPACE
module blerx_budget (input clk);
  (* anyseq *) reg stb_in; (* anyseq *) reg [15:0] i_in, q_in;
  wire [7:0] data; wire stb, sof, eof, crc_ok; wire [15:0] rssi;
  wire crun, run, swr1, swr, laste;
  blerx dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .raw(1'b0), .access_address(32'h8E89BED6),
    .channel_index(6'd37), .crc_init(24'h555555), .data(data), .stb(stb), .sof(sof), .eof(eof), .crc_ok(crc_ok),
    .rssi(rssi), .crun_o(crun), .run_o(run), .swr1_o(swr1), .swr_o(swr), .lastE_o(laste));
  reg [7:0] since = 8'hff;                     // clocks since the last strobe (saturating)
  always @(posedge clk) since <= stb_in ? 1 : (since == 8'hff ? 8'hff : since + 1);
  always @(*) if (stb_in) assume (since >= `SPACE);
  reg pending = 0;
  always @(posedge clk) pending <= swr1 ? 1 : (laste ? 0 : pending);
  always @(*) begin
    if (stb_in) assert (!crun);
    if (swr1) assert (!run);
    if (swr) assert (!pending || laste);
  end
endmodule
