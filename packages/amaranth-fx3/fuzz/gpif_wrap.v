// Fuzz wrapper for FlatSlaveFifo32 (amaranth_fx3.slavefifo, variant 12/12/5/5): the bidirectional
// data bus is split for the C++ FX3 model (fx3_d / fx3_drive in, bus_d out) and the DUT's own output enable is
// brought out so the harness can check that both ends never drive at once. SPDX-License-Identifier: MIT
module gpif_wrap (
  input gpif_clk, input gpif_rst, input gpif_enb, input [3:0] gpif_ctl,
  input [31:0] fx3_d, input fx3_drive,
  output [31:0] bus_d, output dut_oe,
  output sloe, output slrd, output slwr, output slcs, output pktend, output [1:0] fifoadr,
  input fifo_clk, input fifo_rst,
  output [63:0] tx_tdata, output tx_tlast, output tx_tvalid, input tx_tready,
  input [63:0] rx_tdata, input rx_tlast, input rx_tvalid, output rx_tready,
  output [63:0] ctrl_tdata, output ctrl_tlast, output ctrl_tvalid, input ctrl_tready,
  input [63:0] resp_tdata, input resp_tlast, input resp_tvalid, output resp_tready,
  output [31:0] debug, output [1:0] bus_error
);
  wire [31:0] gpif_d;
  assign gpif_d = fx3_drive ? fx3_d : 32'bz;
  assign bus_d = gpif_d;
  fx3_slave_fifo32_d12_12_5_5 dut (
    .gpif_clk(gpif_clk), .gpif_rst(gpif_rst), .gpif_enb(gpif_enb), .gpif_d(gpif_d), .gpif_ctl(gpif_ctl),
    .sloe(sloe), .slrd(slrd), .slwr(slwr), .slcs(slcs), .pktend(pktend), .fifoadr(fifoadr),
    .fifo_clk(fifo_clk), .fifo_rst(fifo_rst),
    .tx_tdata(tx_tdata), .tx_tlast(tx_tlast), .tx_tvalid(tx_tvalid), .tx_tready(tx_tready),
    .rx_tdata(rx_tdata), .rx_tlast(rx_tlast), .rx_tvalid(rx_tvalid), .rx_tready(rx_tready),
    .ctrl_tdata(ctrl_tdata), .ctrl_tlast(ctrl_tlast), .ctrl_tvalid(ctrl_tvalid), .ctrl_tready(ctrl_tready),
    .resp_tdata(resp_tdata), .resp_tlast(resp_tlast), .resp_tvalid(resp_tvalid), .resp_tready(resp_tready),
    .debug(debug), .bus_error(bus_error));
  assign dut_oe = dut.\buf .oe;
endmodule
