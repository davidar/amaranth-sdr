// BleRxBank (amaranth_ble.fold): the read/write schedule of its three per-bin memories, on the bank's netlist.
// Each memory holds per-bin registers (BinState "front": phases, EMA, sample phase; "rows": the correlator taps per
// bin and sample phase; BinState "link": the decision and bit state). A visit reads an entry, works on it for a few
// clocks and writes it back. The folded datapath is a one-channel receiver per bin only if the next visit's read
// comes after that write: then every read returns the value the previous visit of the same entry wrote (a RAM
// returns the last write before the read's clock: binstate_entry.sv for the BinState RAMs; the rows RAM is a plain
// Amaranth memory with the same ports).
// The memories' read data are cut (free), so the sample phase, which selects the row, is anything at all. The
// visits are anything at the input (stb_in, bin_in, hold free), except that one bin, B, comes back no sooner than
// 3 clocks after its last strobe (the bank's period is 30; `GAP2` allows 2, and the proof must fail).
// Claims, for every entry of bin B (the rows: and sample phase P), every clock:
//   - an entry is not read while the previous visit's write to it is still outstanding (the read would be stale);
//   - every write to an entry closes a read of it (a visit writes back what it read);
//   - at clock 22, where blerxbank_link.sv cuts the bank, bin B's visits are still at least 3 clocks apart (the
//     assumption that proof makes there).
// So reads and writes of every entry alternate, read first, with nothing in between: each visit sees its
// predecessor's result, and the pipeline being a chain of registers, that predecessor is the previous visit.
module blerxbank_sched (input clk);
  localparam BW = `BW;
  (* anyconst *) reg [BW-1:0] B; (* anyconst *) reg [1:0] P;
  always @(*) assume (B < `M);
  (* anyseq *) reg stb_in, adv; (* anyseq *) reg [BW-1:0] bin_in; (* anyseq *) reg [`M-1:0] hold;
  (* anyseq *) reg [15:0] i_in, q_in; (* anyseq *) reg [31:0] aa; (* anyseq *) reg [23:0] crc_init;
  (* anyseq *) reg [5:0] channel_index; (* anyseq *) reg [7:0] max_len;
  (* anyseq *) reg [`FW-1:0] front_rd; (* anyseq *) reg [`LW-1:0] link_rd; (* anyseq *) reg [`RW-1:0] rows_rd;
  wire v12, v13, v22, f_we, r_we, l_we;
  wire [BW-1:0] f_ra, f_wa, l_ra, l_wa; wire [BW+1:0] r_ra, r_wa;
  bank dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .bin_in(bin_in), .hold(hold), .aa(aa),
    .crc_init(crc_init), .channel_index(channel_index), .adv(adv), .max_len(max_len),
    .front_rd_i(front_rd), .link_rd_i(link_rd), .rows_rd_i(rows_rd),
    .v12_o(v12), .v13_o(v13), .v22_o(v22),
    .front_rd_bin_o(f_ra), .front_wr_bin_o(f_wa), .front_wr_en_o(f_we),
    .rows_rd_addr_o(r_ra), .rows_wr_addr_o(r_wa), .rows_wr_en_o(r_we),
    .link_rd_bin_o(l_ra), .link_wr_bin_o(l_wa), .link_wr_en_o(l_we));

  // bin B at the bus: never again within 2 clocks (GAP2: within 1)
  reg s1 = 0, s2 = 0;
  wire sB = stb_in && bin_in == B;
  always @(posedge clk) begin s1 <= sB; s2 <= s1; end
`ifdef GAP2
  always @(*) assume (!(sB && s1));
`else
  always @(*) assume (!(sB && (s1 || s2)));
`endif

  // a read of the entry by a visit (the stage's valid bit), and a write to it
  wire rf = v12 && f_ra == B, wf = f_we && f_wa == B;
  wire rr = v13 && r_ra == {B, P}, wr = r_we && r_wa == {B, P};
  wire rl = v22 && l_ra == B, wl = l_we && l_wa == B;
  reg pf = 0, pr = 0, pl = 0;           // read, write not yet done
  reg v22B1 = 0, v22B2 = 0;
  always @(posedge clk) begin
    pf <= (pf && !wf) || rf; pr <= (pr && !wr) || rr; pl <= (pl && !wl) || rl;
    v22B1 <= rl; v22B2 <= v22B1;
  end
  always @(*) begin
    if (rf) assert (!pf);
    if (wf) assert (pf);
    if (rr) assert (!pr);
    if (wr) assert (pr);
    if (rl) assert (!pl);
    if (wl) assert (pl);
    assert (!(rl && (v22B1 || v22B2)));
  end
endmodule
