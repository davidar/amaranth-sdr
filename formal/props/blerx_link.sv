// BleRx (amaranth_ble.rx) after sync: dewhitening, byte assembly, length handling and the CRC-24 check,
// against the link-layer specification packages/amaranth-ble/spec/Link.md (Cryptol).
// The reference `ble_ref` is not written here: it is the specification's `tick`, turned into Verilog by SAW and
// called once per clock (formal/cryptol.py: state registers s_*, the previous call's result o_*, and ok =
// the specification's `valid` holds of the state). It is told what the receiver's front end said in this clock:
// start = sof, the sliced bit, and the user's abort.
// The demodulator front end is cut away (Yosys `expose -cut`): the decision inputs dec/ok1/gt and the
// sliced bit bv/braw become free inputs, so the claims hold for ANY bit stream and ANY sync timing the
// front end could produce (a sound over-approximation for these safety properties). The user's `abort` is free
// as well (any clock, in a packet or not), and goes to the specification's `abort`.
// `raw` is held low: with it high the block leaves BLE framing to another block (framer.py) and the claims do not apply.
// Claims, every clock:
//   - the specification's invariant `valid` holds (the length and CRC counters stay in bounds), and sof never
//     comes inside a packet;
//   - the receiver is searching exactly when the specification is not in a packet;
//   - stb fires exactly when the specification completes a PDU byte, with that byte as data;
//   - eof fires exactly when the specification ends the packet, with its verdict as crc_ok.
// Configuration (access address, channel index, crc_init) is held constant (anyconst).
module blerx_link (input clk);
  (* anyseq *) reg dec_i, ok1_i, gt_i, bv_i, braw_i, stb_in, abort;
  (* anyseq *) reg [15:0] i_in, q_in;
  (* anyconst *) reg [31:0] aa; (* anyconst *) reg [5:0] chn; (* anyconst *) reg [23:0] ci;
  wire [7:0] data; wire stb, sof, eof, crc_ok; wire [15:0] rssi; wire searching, in_crc;
  // internal state, exposed only to state the induction lemmas (hw state == specification state in a packet)
  wire [23:0] h_crc; wire [6:0] h_wl; wire [7:0] h_sr, h_len; wire [2:0] h_bit; wire [8:0] h_byte;
  wire [4:0] h_ccnt; wire h_mism;
  blerx dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .raw(1'b0), .access_address(aa),
    .channel_index(chn), .crc_init(ci), .data(data), .stb(stb), .sof(sof), .eof(eof), .crc_ok(crc_ok),
    .rssi(rssi), .abort(abort), .dec_i(dec_i), .ok1_i(ok1_i), .gt_i(gt_i), .bv_i(bv_i), .braw_i(braw_i),
    .searching_o(searching), .in_crc_o(in_crc), .crc_o(h_crc), .wl_o(h_wl), .sr_o(h_sr), .bitcnt_o(h_bit),
    .bytecnt_o(h_byte), .length_o(h_len), .crc_cnt_o(h_ccnt), .mism_o(h_mism));
  reg [3:0] t = 0;
  always @(posedge clk) if (t != 15) t <= t + 1;
  // the configuration registers inside BleRx take one clock to follow the (constant) inputs
  always @(*) if (t < 2) assume (!dec_i);

  wire s_ok, s_inf, s_in_crc, s_mism, s_byte_v, s_end_v, s_crc_ok;
  wire [6:0] s_lfsr; wire [23:0] s_crc; wire [7:0] s_part, s_len, s_byte; wire [2:0] s_nbit; wire [8:0] s_nbyte;
  wire [4:0] s_ncrc;
  ble_ref spec (.clk(clk), .i_start(sof), .i_channel(chn), .i_crcInit(ci), .i_bitValid(bv_i), .i_airBit(braw_i), .i_abort(abort),
    .s_inFrame(s_inf), .s_lfsr(s_lfsr), .s_crc(s_crc), .s_byte(s_part), .s_nbit(s_nbit), .s_nbyte(s_nbyte),
    .s_length(s_len), .s_inCrc(s_in_crc), .s_ncrc(s_ncrc), .s_mismatch(s_mism),
    .o_byteValid(s_byte_v), .o_byte(s_byte), .o_endValid(s_end_v), .o_crcOk(s_crc_ok), .ok(s_ok));

  function [23:0] rev24(input [23:0] x); integer k; for (k = 0; k < 24; k = k + 1) rev24[k] = x[23 - k]; endfunction
  always @(*) begin
    assert (s_ok);
    if (sof) assert (!s_inf);
    assert (searching == !(sof | s_inf));
    assert (stb == s_byte_v);
    if (stb) assert (data == s_byte);
    assert (eof == s_end_v);
    if (eof) assert (crc_ok == s_crc_ok);
    // lemmas: inside a packet the receiver's bit-level state is the specification's. BleRx keeps the CRC register
    // bit-reversed (it shifts right) and assembles a byte by shifting in from the top, so the bits received so
    // far sit in the top nbit places of sr. In the sof clock itself the specification's registers are one clock
    // behind (it loads them at the end of that clock), so nothing is claimed there; the next clock is covered.
`ifndef NOLEMMA
    if (s_inf) begin
      assert (h_crc == rev24(s_crc)); assert (h_wl == s_lfsr); assert (h_bit == s_nbit); assert (h_byte == s_nbyte);
      assert (h_len == s_len); assert (in_crc == s_in_crc); assert (h_ccnt == s_ncrc); assert (h_mism == s_mism);
      assert ((h_sr >> (4'd8 - s_nbit)) == s_part);
    end
`endif
  end
endmodule
