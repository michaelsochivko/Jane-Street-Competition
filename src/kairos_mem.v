// Kairos P5, chip A (layout feasibility trial). Memories: IHP macros with KAIROS_MACRO, plain arrays otherwise.
// Made by lean_lane_rtl/scripts/mk_chip.py from the cost study's sources (lean_lane_rtl/variants, scripts/mk_*.py); edit those, not this file.
// Program store of a lean lane: 256 x 32 bits, synchronous read, write with a bit mask (a lane's byte
// stores). Same port behaviour as kairos_pmem of P4 (write: the memory changes, dout holds).
`default_nettype none
module kairos_pmem_bm (
    input  wire        clk,
    input  wire        we,
    input  wire [7:0]  addr,
    input  wire [31:0] din,
    input  wire [31:0] bm,
    output wire [31:0] dout
);
`ifdef KAIROS_MACRO
  RM_IHPSG13_1P_256x32_c2_bm_bist u_mem (
      .A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(~we), .A_ADDR(addr), .A_DIN(din), .A_DLY(1'b1),
      .A_DOUT(dout), .A_BM(bm),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0),
      .A_BIST_ADDR(8'd0), .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0));
`else
  reg [31:0] mem [0:255];
  reg [31:0] q;
  always @(posedge clk) begin
    if (we) mem[addr] <= (mem[addr] & ~bm) | (din & bm);
    else q <= mem[addr];
  end
  assign dout = q;
`ifndef SYNTHESIS
  integer k;
  initial begin
    q = 32'd0;
    for (k = 0; k < 256; k = k + 1) mem[k] = 32'd0;
  end
`endif
`endif
endmodule

// Memory of the RV32E core: 512 x 32 bits, written with a bit mask (unchanged from P4)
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
