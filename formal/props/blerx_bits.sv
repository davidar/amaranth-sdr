// BleRx (amaranth_ble.rx) after sync: dewhitening, byte assembly, length handling and the CRC-24 check,
// against an independent golden written here from the model's spec (model.whitening_bits, crc24_state).
// The demodulator front end is cut away (Yosys `expose -cut`): the decision inputs dec/ok1/gt and the
// sliced bit bv/braw become free inputs, so the claims hold for ANY bit stream and ANY sync timing the
// front end could produce (a sound over-approximation for these safety properties).
// Claims, every clock:
//   - sof only while searching; between sof and eof the receiver is not searching; eof returns to searching;
//   - every output byte (stb, data) equals the golden's dewhitened LSB-first byte, and stb fires exactly
//     when the golden completes a PDU byte;
//   - eof fires exactly after 2 + length PDU bytes (length = the second byte) and 24 CRC bits;
//   - at eof, crc_ok == (the 24 received CRC bits equal the golden CRC-24 of the PDU bytes, crc_init preset).
// Configuration (access address, channel index, crc_init) is held constant (anyconst).
module blerx_bits (input clk);
  (* anyseq *) reg dec_i, ok1_i, gt_i, bv_i, braw_i, stb_in;
  (* anyseq *) reg [15:0] i_in, q_in;
  (* anyconst *) reg [31:0] aa; (* anyconst *) reg [5:0] chn; (* anyconst *) reg [23:0] ci;
  wire [7:0] data; wire stb, sof, eof, crc_ok; wire [15:0] rssi; wire searching, in_crc;
  // internal state, exposed only to state the induction lemmas (hw state == golden state in a frame)
  wire [23:0] h_crc; wire [6:0] h_wl; wire [7:0] h_sr, h_len; wire [2:0] h_bit; wire [8:0] h_byte;
  wire [4:0] h_ccnt; wire h_mism;
  blerx dut (.clk(clk), .rst(1'b0), .i_in(i_in), .q_in(q_in), .stb_in(stb_in), .access_address(aa),
    .channel_index(chn), .crc_init(ci), .data(data), .stb(stb), .sof(sof), .eof(eof), .crc_ok(crc_ok),
    .rssi(rssi), .dec_i(dec_i), .ok1_i(ok1_i), .gt_i(gt_i), .bv_i(bv_i), .braw_i(braw_i),
    .searching_o(searching), .in_crc_o(in_crc), .crc_o(h_crc), .wl_o(h_wl), .sr_o(h_sr), .bitcnt_o(h_bit),
    .bytecnt_o(h_byte), .length_o(h_len), .crc_cnt_o(h_ccnt), .mism_o(h_mism));
  reg [3:0] t = 0;
  always @(posedge clk) if (t != 15) t <= t + 1;
  // the configuration registers inside BleRx take one clock to follow the (constant) inputs
  always @(*) if (t < 2) assume (!dec_i);

  // ---- golden state (current values: re-initialised combinationally on sof) ----
  reg inf = 0;
  reg [6:0] gp = 0;           // gp[k] = whitening register position k
  reg [23:0] gc = 0;          // CRC register, bit 0 = first CRC bit on air
  reg [8:0] nby = 0; reg [2:0] nbit = 0; reg [7:0] gsr = 0; reg [7:0] glen = 0;
  reg gcrc = 0; reg [4:0] ncrc = 0; reg gmis = 0;
  reg g_stb = 0, g_eof = 0, g_ok = 0; reg [7:0] g_data = 0;
  function [23:0] rev24(input [23:0] x); integer k; for (k = 0; k < 24; k = k + 1) rev24[k] = x[23 - k]; endfunction
  wire [6:0] gp_c = sof ? {chn[0], chn[1], chn[2], chn[3], chn[4], chn[5], 1'b1} : gp;
  wire [23:0] gc_c = sof ? rev24(ci) : gc;
  wire [8:0] nby_c = sof ? 0 : nby; wire [2:0] nbit_c = sof ? 0 : nbit; wire [7:0] glen_c = sof ? 0 : glen;
  wire gcrc_c = sof ? 0 : gcrc; wire [4:0] ncrc_c = sof ? 0 : ncrc; wire gmis_c = sof ? 0 : gmis;
  wire inf_c = sof | inf;
  wire take = bv_i && inf_c;
  wire o = gp_c[6];
  wire b = braw_i ^ o;                                   // dewhitened bit
  wire [6:0] gp_n = {gp_c[5], gp_c[4], gp_c[3] ^ o, gp_c[2], gp_c[1], gp_c[0], o};
  wire fb = gc_c[0] ^ b;
`ifndef CPOLY
`define CPOLY 24'h5A6000
`endif
  wire [23:0] gc_n = fb ? ((gc_c >> 1) | 24'h800000) ^ `CPOLY : (gc_c >> 1);
  wire [7:0] byte_n = {b, gsr[7:1]};
  always @(posedge clk) begin
    g_stb <= 0; g_eof <= 0;
    gp <= gp_c; gc <= gc_c; nby <= nby_c; nbit <= nbit_c; glen <= glen_c; gcrc <= gcrc_c; ncrc <= ncrc_c;
    gmis <= gmis_c; inf <= inf_c;
    if (take) begin
      gp <= gp_n;
      if (!gcrc_c) begin
        gc <= gc_n; gsr <= byte_n; nbit <= nbit_c + 1;
        if (nbit_c == 7) begin
          g_stb <= 1; g_data <= byte_n; nby <= nby_c + 1;
          if (nby_c == 1) begin glen <= byte_n; if (byte_n == 0) gcrc <= 1; end
          else if (nby_c >= 2 && nby_c == glen_c + 1) gcrc <= 1;
        end
      end else begin
        gc <= gc_c >> 1; ncrc <= ncrc_c + 1; gmis <= gmis_c | (b != gc_c[0]);
        if (ncrc_c == 23) begin g_eof <= 1; g_ok <= !(gmis_c | (b != gc_c[0])); inf <= 0; end
      end
    end
  end
  always @(*) begin
    if (sof) assert (!inf);
    assert (searching == !inf_c);
    assert (stb == g_stb);
    if (stb) assert (data == g_data);
    assert (eof == g_eof);
    if (eof) assert (crc_ok == g_ok);
    assert (nby <= 257);
    // lemmas: in a frame the receiver's bit-level state is the golden's
`ifndef NOLEMMA
    if (inf_c) begin
      assert (h_crc == gc_c); assert (h_wl == gp_c); assert (h_bit == nbit_c); assert (h_byte == nby_c);
      assert (h_len == glen_c); assert (in_crc == gcrc_c); assert (h_ccnt == ncrc_c); assert (h_mism == gmis_c);
    end
    assert (h_sr == gsr);
`endif
    if (inf && !gcrc && nby >= 2) assert (glen != 0 && nby <= glen + 1);   // frame length bound
  end
endmodule
