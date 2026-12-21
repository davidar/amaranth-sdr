// amaranth_ieee802154.rx.crc16_byte (the flattened one-XOR-per-bit CRC-16 byte update used by ZigbeeRx and
// ZigbeeTx) against the bit-serial definition of model.crc16 (x^16+x^12+x^5+1 reflected = 0x8408, LSB first),
// for every 16-bit state and every byte.
`ifndef POLY
`define POLY 16'h8408
`endif
module crc16_chk (input clk);
  (* anyseq *) reg [15:0] crc; (* anyseq *) reg [7:0] data;
  wire [15:0] nxt;
  c16 dut (.crc(crc), .data(data), .nxt(nxt));
  function [15:0] golden(input [15:0] c, input [7:0] b);
    integer k; reg fb;
    begin
      golden = c;
      for (k = 0; k < 8; k = k + 1) begin
        fb = b[k] ^ golden[0];
        golden = golden >> 1;
        if (fb) golden = golden ^ `POLY;
      end
    end
  endfunction
  always @(*) assert (nxt == golden(crc, data));
endmodule
