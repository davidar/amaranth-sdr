// amaranth_dsp.logenc.log_encode (W-bit unsigned in, 8-bit code out) against log_encode_np, rewritten
// here independently: v for v < 16, else (e - 2) * 8 + bits e-1..e-3 of v, e = index of the leading one.
// `define W
module logenc_chk (input clk);
  (* anyseq *) reg [`W-1:0] v;
  wire [7:0] code;
  le dut (.v(v), .code(code));
  function [7:0] golden(input [23:0] x);
    integer k, e;
    begin
      e = 0;
      for (k = 0; k < 24; k = k + 1) if (x[k]) e = k;
      if (x < 16) golden = x[7:0];
      else golden = (e - 2) * 8 + ((x >> (e - 3)) & 7);
    end
  endfunction
`ifdef MUT
  always @(*) assert (code == (golden({{(24-`W){1'b0}}, v}) ^ (v == `MUT)));
`else
  always @(*) assert (code == golden({{(24-`W){1'b0}}, v}));
`endif
endmodule
