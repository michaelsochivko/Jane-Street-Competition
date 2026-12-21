`default_nettype none
`timescale 1ns / 1ps
// Bare core for lockstep comparison with the Python model (no SPI host).
module tb_core ();
  reg clk = 1'b0;
  reg rst_n = 1'b0;
  reg [7:0] ui_in = 8'd0;
  reg [7:0] uio_in = 8'd0;
  reg [11:0] bus_addr = 12'd0;
  reg [31:0] bus_wdata = 32'd0;
  reg bus_we = 1'b0;
  reg bus_rack = 1'b0;
  reg bus_rreq = 1'b0;
  reg bus_pre = 1'b0;
  reg [11:0] bus_pre_addr = 12'd0;
  wire [7:0] uo_out, uio_out, uio_oe, irq_flags;
  wire [31:0] bus_rdata;
  wire irq_line;
  kairos_core dut (
      .clk(clk), .rst_n(rst_n), .rst_nn(rst_n), .ui_in(ui_in), .uio_in(uio_in),
      .uo_out(uo_out), .uio_out(uio_out), .uio_oe(uio_oe),
      .bus_addr(bus_addr), .bus_wdata(bus_wdata), .bus_we(bus_we), .bus_rack(bus_rack),
      .bus_rreq(bus_rreq), .bus_pre(bus_pre), .bus_pre_addr(bus_pre_addr),
      .bus_rdata(bus_rdata), .irq_line(irq_line), .irq_flags(irq_flags));
endmodule
