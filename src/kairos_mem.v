/*
 * kairos_mem.v - the two kinds of memory in Kairos P4, each behind one
 * synchronous-read interface (address registered at the clock edge, data on
 * `dout` one clock later, `dout` holds when no read is made):
 *
 *   kairos_pmem  program store of one lane, 256 x 32 bits
 *   kairos_cmem  memory of the RV32E core (program, data, packet buffer),
 *                512 x 32 bits, written with a bit mask
 *
 * With KAIROS_MACRO defined they instantiate the IHP SG13G2 foundry macros
 * RM_IHPSG13_1P_256x32_c2_bm_bist and RM_IHPSG13_1P_512x32_c2_bm_bist. Without
 * it they are plain Verilog arrays with exactly the same port behaviour
 * (write: memory changes, dout holds; read: dout <= memory[addr]), which is
 * what RTL simulation uses by default and what a flop- or latch-array
 * fallback (parameter AW smaller than 8) would synthesise from.
 */
`default_nettype none

module kairos_pmem #(
    parameter AW = 8                 // 8 = 256 words; smaller for a flop-array fallback
) (
    input  wire        clk,
    input  wire        we,           // write din to mem[addr]; dout keeps its value
    input  wire [7:0]  addr,         // !we: dout <= mem[addr] at the clock edge
    input  wire [31:0] din,
    output wire [31:0] dout
);
`ifdef KAIROS_MACRO
  RM_IHPSG13_1P_256x32_c2_bm_bist u_mem (
      .A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(~we), .A_ADDR(addr), .A_DIN(din), .A_DLY(1'b1),
      .A_DOUT(dout), .A_BM(32'hFFFF_FFFF),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0),
      .A_BIST_ADDR(8'd0), .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0));
`else
  reg [31:0] mem [0:(1 << AW) - 1];
  reg [31:0] q;
  always @(posedge clk) begin
    if (we) mem[addr[AW-1:0]] <= din;
    else q <= mem[addr[AW-1:0]];
  end
  assign dout = q;
`ifndef SYNTHESIS
  integer k;
  initial begin
    q = 32'd0;
    for (k = 0; k < (1 << AW); k = k + 1) mem[k] = 32'd0;
  end
`endif
`endif
endmodule

module kairos_cmem (
    input  wire        clk,
    input  wire        we,           // write (din & bm) to mem[addr]; dout keeps its value
    input  wire        re,           // !we && re: dout <= mem[addr]; otherwise dout holds
    input  wire [8:0]  addr,
    input  wire [31:0] din,
    input  wire [31:0] bm,           // bit mask of a write: 1 = write this bit
    output wire [31:0] dout
);
`ifdef KAIROS_MACRO
  RM_IHPSG13_1P_512x32_c2_bm_bist u_mem (
      .A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(re & ~we), .A_ADDR(addr), .A_DIN(din), .A_DLY(1'b1),
      .A_DOUT(dout), .A_BM(bm),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0),
      .A_BIST_ADDR(9'd0), .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0));
`else
  reg [31:0] mem [0:511];
  reg [31:0] q;
  always @(posedge clk) begin
    if (we) mem[addr] <= (mem[addr] & ~bm) | (din & bm);
    else if (re) q <= mem[addr];
  end
  assign dout = q;
`ifndef SYNTHESIS
  integer k;
  initial begin
    q = 32'd0;
    for (k = 0; k < 512; k = k + 1) mem[k] = 32'd0;
  end
`endif
`endif
endmodule
