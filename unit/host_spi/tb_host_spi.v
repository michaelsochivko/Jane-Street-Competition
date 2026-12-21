`default_nettype none
`timescale 1ns/1ps
module tb_host_spi;
  reg clk = 0, rst_n = 0, sck = 0, cs_n = 1, mosi = 0;
  wire miso;
  wire [11:0] addr; wire [31:0] wdata; wire we, rack, busy;
  reg  [31:0] regs [0:15];
  reg  [31:0] fifo [0:7];
  reg  [2:0]  head = 0, tail = 0;
  reg  [3:0]  count = 0;
  wire [31:0] rdata = (addr == 12'h100) ? fifo[head] : regs[addr[3:0]];
  host_spi dut(.clk(clk), .rst_n(rst_n), .sck_i(sck), .cs_n_i(cs_n), .mosi_i(mosi),
               .miso_o(miso), .status_byte(8'hA5), .bus_addr(addr), .bus_wdata(wdata),
               .bus_we(we), .bus_rdata(rdata), .bus_rack(rack), .busy(busy));
  always @(posedge clk) begin
    if (we && addr == 12'h100) begin fifo[tail] <= wdata; tail <= tail + 1; count <= count + 1; end
    else if (we) regs[addr[3:0]] <= wdata;
    if (rack && addr == 12'h100) begin head <= head + 1; count <= count - 1; end
  end
  initial begin $dumpfile("tb.fst"); $dumpvars(0, tb_host_spi); end
endmodule
