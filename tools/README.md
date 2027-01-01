# Tools

Small programs that belong to no one package.

| file | what |
|---|---|
| `verilog_signscan.py` | scans Verilog that Yosys wrote for unsigned cells whose operands are all whole signed wires: Verilog evaluates those as signed, Amaranth's simulator does not. Standard library only. Tests: `tests/test_verilog_signscan.py` |
