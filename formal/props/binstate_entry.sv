// amaranth_dsp.fold.BinState, as BleRxBank uses it for its link state (30 entries, the LINK layout, every entry
// starting with searching = 1) and ZigbeeRxBank for its frame state and its symbol evaluator (12 entries, the CTL
// and EVAL layouts): every entry behaves as a register of its own, with BinState's port timing. This is the model
// blerxbank_link.sv, zbank_frame.sv and zbank_eval.sv put in place of the RAM.
// For any entry B (anyconst) and any use of the ports (read and write addresses, data and enable free, every
// clock): the data read in the clock after the read address was B is what the last write to B before that address
// clock stored, or the initial value (a write in the read's own clock is not seen).
module binstate_entry (input clk);
  localparam LW = `LW, BW = `BW;
  (* anyconst *) reg [BW-1:0] B;
  (* anyseq *) reg [BW-1:0] rd_bin, wr_bin; (* anyseq *) reg [LW-1:0] wr; (* anyseq *) reg wr_en;
  always @(*) assume (B < `M && rd_bin < `M && wr_bin < `M);
  wire [LW-1:0] rd;
  st dut (.clk(clk), .rst(1'b0), .st_rd_bin(rd_bin), .st_rd(rd), .st_wr_bin(wr_bin), .st_wr(wr), .st_wr_en(wr_en));
  reg [LW-1:0] shadow = `INIT, model = 0;
  reg was = 0;
  always @(posedge clk) begin
    model <= shadow; was <= rd_bin == B;
    if (wr_en && wr_bin == B) shadow <= wr;
  end
  always @(*) if (was) assert (rd == model);
endmodule
