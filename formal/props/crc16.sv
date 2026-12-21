// amaranth_ieee802154.rx.crc16_byte (the flattened one-XOR-per-bit CRC-16 byte update used by ZigbeeRx and
// ZigbeeTx) against the specification packages/amaranth-ieee802154/spec/Fcs.md (Cryptol), for every 16-bit
// state and every byte. The reference `crc_ref` is the specification's `crcByte` (formal/cryptol.py).
module crc16_chk (input clk);
  (* anyseq *) reg [15:0] crc; (* anyseq *) reg [7:0] data;
  wire [15:0] nxt, want;
  c16 dut (.crc(crc), .data(data), .nxt(nxt));
  crc_ref spec (.a0(crc), .a1(data), .out(want));
  always @(*) assert (nxt == want);
endmodule
