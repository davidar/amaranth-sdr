// amaranth_dsp.logenc.log_encode (W-bit unsigned in, 8-bit code out) against the specification
// packages/amaranth-dsp/spec/LogEncode.md (Cryptol), for every input. The reference `logenc_ref` is the
// specification's `logEncode` of the zero-extended W-bit level (formal/cryptol.py).
// `define W
module logenc_chk (input clk);
  (* anyseq *) reg [`W-1:0] v;
  wire [7:0] code, want;
  le dut (.v(v), .code(code));
  logenc_ref spec (.a0(v), .out(want));
  always @(*) assert (code == want);
endmodule
