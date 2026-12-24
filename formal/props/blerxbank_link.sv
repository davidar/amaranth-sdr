// BleRxBank (amaranth_ble.fold), the folded BLE receiver: its link stage, for every bin, against the link-layer
// specification packages/amaranth-ble/spec/Link.md (Cryptol), as blerx_link.sv proves it of BleRx.
//
// The bank keeps each bin's link state (candidate, sync, LFSR, CRC, counters, guard) in a RAM (BinState "link"):
// read at clock 22, updated at 24, written back at the end of 24. The proof follows one bin B (anyconst, so every
// bin) through any traffic on the bus:
//   - The datapath is cut at clock 22 (Yosys `expose -cut`): the sample's detector values (ok, metric, d, the
//     discriminator output s, the sample phase, rssi, on_adv), its valid / bin / hold bits and the configuration
//     inputs are free, every clock. So the claims hold for ANY bit stream, ANY sync decision and ANY interleaving of
//     bins the front end could produce, as long as bin B comes back no sooner than 3 clocks after its last visit
//     (the bank's period is 30; `GAP2` allows 2, and the proof must then fail).
//   - The RAM's read data is cut as well and comes from `rd_model` below: entry B as a one-entry RAM with BinState's
//     port behaviour (written at the end of a clock with wr_en and wr_bin == B; read address in one clock, data the
//     next, a write in the read's clock not seen). Every other entry reads as anything (`junk`). The real wr_bin,
//     wr_en, wr and rd_bin of the bank drive it, so the per-bin state is the free input it would be in a proof of
//     the update function alone, but only ever the value the bank itself wrote for B. That BinState's RAM is this
//     model is proved separately (binstate_entry.sv); that the bank's reads and writes of every entry alternate
//     under the bank's period, for all three of its per-bin memories, too (blerxbank_sched.sv).
//   - The reference `ble_ref` is the specification's `tick` (formal/cryptol.py), called once per clock: on a visit
//     of B with what that visit presents, on every other clock with no start, no bit and no abort (which leaves its
//     state alone). Its start is the bank's commit of a sync for B (the specification does not describe the search,
//     as for BleRx); its bit is a visit of B outside the search whose sample phase is the target one (the sliced
//     bit, `braw`); its abort is the header guard's decision, or a held visit (a held bin is a BleRx in reset:
//     back to search, no event). channel and crcInit are the values the bank read for this visit.
// Claims, every clock:
//   - the specification's invariant `valid` holds;
//   - the state the bank holds for B is the specification's: searching exactly when it is not in a packet, and in a
//     packet the LFSR, CRC (bit-reversed), bit and byte counters, length, CRC phase, CRC count, mismatch and the
//     bits of the byte so far are its registers;
//   - a start (commit) only comes outside a packet, and the guard aborts only at a PDU byte inside one;
//   - at the outputs, 3 clocks after the visit (the byte lane): an event record for B exactly for each visit of B;
//     stb exactly when the specification completed a byte, with that byte; eof exactly when it ended the packet,
//     with its CRC verdict;
//   - sof for B, 1 clock after a visit, exactly on the first visit after a commit unless that one is held, with the
//     rssi of the deciding sample; the abort lane for B, 4 clocks after a visit, exactly when the guard aborted it.
module blerxbank_link (input clk);
  localparam LW = `LW, BW = `BW;
  (* anyconst *) reg [BW-1:0] B;
  always @(*) assume (B < `M);
  // free: the stage-22 values of whatever sample is there, the configuration, the unused front-end inputs
  (* anyseq *) reg v22, h22, ok22, onadv22, stb_in, adv;
  (* anyseq *) reg [BW-1:0] b22, bin_in;
  (* anyseq *) reg [19:0] metric22;
  (* anyseq *) reg [12:0] d22;
  (* anyseq *) reg [11:0] s22;
  (* anyseq *) reg [1:0] ph22;
  (* anyseq *) reg [7:0] rssi22, max_len;
  (* anyseq *) reg [15:0] i_in, q_in;
  (* anyseq *) reg [`M-1:0] hold;
  (* anyseq *) reg [31:0] aa;
  (* anyseq *) reg [23:0] crc_init;
  (* anyseq *) reg [5:0] channel_index;
  (* anyseq *) reg [LW-1:0] junk;

  // entry B of the link RAM, as a one-entry RAM (see above)
  reg [LW-1:0] shadow = `INIT;
  reg [LW-1:0] rd_model;
  wire [LW-1:0] cur, wr;
  wire [BW-1:0] rd_bin, wr_bin, b23, b24, tag, sof_tag, abort_tag;
  wire wr_en, v23, v24, h24, phm, braw, ev_ab;
  wire [23:0] ci24; wire [5:0] chn24;
  wire sof, valid, stb, eof, crc_ok, aborted, aborted_type; wire [7:0] data; wire [15:0] rssi;
  always @(posedge clk) begin
    rd_model <= (rd_bin == B) ? shadow : junk;
    if (wr_en && wr_bin == B) shadow <= wr;
  end

  bank dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .bin_in(bin_in), .hold(hold), .aa(aa),
    .crc_init(crc_init), .channel_index(channel_index), .adv(adv), .max_len(max_len),
    .v22_i(v22), .b22_i(b22), .h22_i(h22), .ok22_i(ok22), .metric22_i(metric22), .d22_i(d22), .s22_i(s22),
    .ph22_i(ph22), .rssi22_i(rssi22), .onadv22_i(onadv22), .link_rd_i(rd_model),
    .sof_tag(sof_tag), .sof(sof), .rssi(rssi), .tag(tag), .valid(valid), .stb(stb), .eof(eof), .data(data),
    .crc_ok(crc_ok), .abort_tag(abort_tag), .aborted(aborted), .aborted_type(aborted_type),
    .v23_o(v23), .b23_o(b23), .v24_o(v24), .b24_o(b24), .h24_o(h24), .cur_o(cur), .phm_o(phm), .braw_o(braw),
    .ci24_o(ci24), .chn24_o(chn24), .link_rd_bin_o(rd_bin), .link_wr_o(wr), .link_wr_bin_o(wr_bin),
    .link_wr_en_o(wr_en)
`ifndef NOGUARD
    , .ev_ab_o(ev_ab)
`endif
  );
`ifdef NOGUARD
  assign ev_ab = 1'b0;
`endif

  // one visit of B per call of the specification
  wire visit = v24 && b24 == B;
  wire c_search = cur[`O_searching], c_cand = cur[`O_cand]; wire [1:0] c_ccnt = cur[`O_ccnt +: 2];
  wire start = visit && !h24 && c_search && c_cand && c_ccnt == 2;
  wire bitv = visit && !h24 && !c_search && phm;
  wire abrt = visit && (h24 || ev_ab);
  wire s_ok, s_inf, s_in_crc, s_mism, s_byte_v, s_end_v, s_crc_ok;
  wire [6:0] s_lfsr; wire [23:0] s_crc; wire [7:0] s_part, s_len, s_byte; wire [2:0] s_nbit; wire [8:0] s_nbyte;
  wire [4:0] s_ncrc;
  ble_ref spec (.clk(clk), .i_start(start), .i_channel(chn24), .i_crcInit(ci24), .i_bitValid(bitv), .i_airBit(braw),
    .i_abort(abrt), .s_inFrame(s_inf), .s_lfsr(s_lfsr), .s_crc(s_crc), .s_byte(s_part), .s_nbit(s_nbit),
    .s_nbyte(s_nbyte), .s_length(s_len), .s_inCrc(s_in_crc), .s_ncrc(s_ncrc), .s_mismatch(s_mism),
    .o_byteValid(s_byte_v), .o_byte(s_byte), .o_endValid(s_end_v), .o_crcOk(s_crc_ok), .ok(s_ok));

  // the bank's state for B, by field
  wire h_search = shadow[`O_searching], h_in_crc = shadow[`O_in_crc], h_mism = shadow[`O_mism];
  wire h_pend = shadow[`O_pend_sof];
  wire [6:0] h_wl = shadow[`O_wl +: 7]; wire [23:0] h_crc = shadow[`O_crc +: 24]; wire [7:0] h_sr = shadow[`O_sr +: 8];
  wire [2:0] h_bit = shadow[`O_bitcnt +: 3]; wire [8:0] h_byte = shadow[`O_bytecnt +: 9];
  wire [7:0] h_len = shadow[`O_length +: 8], h_rssi = shadow[`O_rssi +: 8]; wire [4:0] h_ccnt = shadow[`O_crc_cnt +: 5];

  // what the outputs must show, delayed to their lanes; the rssi the bank carries with a sample (clock 22 to 24)
  reg vis1 = 0, vis2 = 0, vis3 = 0, sofx1 = 0, ab1 = 0, ab2 = 0, ab3 = 0, ab4 = 0, last_start = 0;
  reg sb1 = 0, sb2 = 0, se1 = 0, se2 = 0, sc1 = 0, sc2 = 0;
  reg [7:0] sd1 = 0, sd2 = 0, r23 = 0, r24 = 0, start_rssi = 0;
  reg B23r = 0, B24r = 0;
  always @(posedge clk) begin
    vis1 <= visit; vis2 <= vis1; vis3 <= vis2;
    sb1 <= s_byte_v; sb2 <= sb1; se1 <= s_end_v; se2 <= se1; sc1 <= s_crc_ok; sc2 <= sc1; sd1 <= s_byte; sd2 <= sd1;
    sofx1 <= visit && !h24 && last_start;
    ab1 <= visit && ev_ab; ab2 <= ab1; ab3 <= ab2; ab4 <= ab3;
    r23 <= rssi22; r24 <= r23;
    if (visit) last_start <= start;
    if (start) start_rssi <= r24;
  end

  // bin B comes back no sooner than 3 clocks after its last visit (stage 22 to the write at 24)
  wire B22 = v22 && b22 == B, B23 = v23 && b23 == B;
`ifdef GAP2
  always @(*) assume (!(B22 && B23));
`else
  always @(*) assume (!(B22 && (B23 || visit)));
`endif

  function [23:0] rev24(input [23:0] x); integer k; for (k = 0; k < 24; k = k + 1) rev24[k] = x[23 - k]; endfunction
  always @(*) begin
    assert (s_ok);
    // the state written back for B is the specification's next state
    assert (h_search == !s_inf);
    if (s_inf) begin
      assert (h_crc == rev24(s_crc)); assert (h_wl == s_lfsr); assert (h_bit == s_nbit); assert (h_byte == s_nbyte);
      assert (h_len == s_len); assert (h_in_crc == s_in_crc); assert (h_ccnt == s_ncrc); assert (h_mism == s_mism);
      assert ((h_sr >> (4'd8 - s_nbit)) == s_part);
    end
    if (start) assert (!s_inf);
    if (ab1) assert (s_byte_v);
    // the outputs
    assert ((valid && tag == B) == vis3);
    assert ((stb && tag == B) == sb2);
    if (stb && tag == B) assert (data == sd2);
    assert ((eof && tag == B) == se2);
    if (eof && tag == B) assert (crc_ok == sc2);
    assert ((sof && sof_tag == B) == sofx1);
    if (sof && sof_tag == B) assert (rssi == {8'd0, start_rssi});
    assert ((aborted && abort_tag == B) == ab4);
    // lemmas for the induction: the pending sync and its rssi; no two visits of B in flight
    assert (h_pend == last_start);
    if (h_pend) assert (!h_search);           // a commit leaves the search
    if (last_start) assert (h_rssi == start_rssi);
    assert (!(B23 && visit));
`ifndef GAP2
    // the state a visit of B works on is the one the previous visit wrote
    if (B23) assert (rd_model == shadow);
    if (visit) assert (cur == shadow);
`endif
  end
endmodule
