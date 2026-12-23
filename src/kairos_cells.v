// Kairos P5, chip A (layout feasibility trial). Library cells instantiated by name.
// Made by lean_lane_rtl/scripts/mk_chip.py from the cost study's sources (lean_lane_rtl/variants, scripts/mk_*.py); edit those, not this file.
// The clock gate and the latch used for latch storage, instantiated by name so that the flow maps nothing:
//   default            IHP SG13CMOS5L cells (the Tiny Tapeout flow)
//   KAIROS_SG13G2      the same cells under their SG13G2 names (the area recipe of the study)
//   KAIROS_BEHAV       behavioural models (RTL simulation)
`default_nettype none
`ifdef KAIROS_SG13G2
`define KAIROS_LGCP  sg13g2_lgcp_1
`define KAIROS_DLHRQ sg13g2_dlhrq_1
`else
`define KAIROS_LGCP  sg13cmos5l_lgcp_1
`define KAIROS_DLHRQ sg13cmos5l_dlhrq_1
`endif

// Clock gate: gclk is high during the high half of the clock that FOLLOWS a clock in which en was 1
// (the library's latch-based gate: en is sampled while the clock is low).
module kairos_cg (
    input  wire clk,
    input  wire en,
    output wire gclk
);
`ifdef KAIROS_BEHAV
  reg en_l;
  always @(*) if (!clk) en_l <= en;
  assign gclk = clk & en_l;
`else
  `KAIROS_LGCP u_cg (.CLK(clk), .GATE(en), .GCLK(gclk));
`endif
endmodule

// W latches with an asynchronous reset, transparent while g = 1. A bit whose reset value is 1 is stored
// inverted, so that every latch is the library's reset-to-0 cell.
module kairos_lat #(
    parameter W = 1,
    parameter [W-1:0] RV = 0
) (
    input  wire         rst_n,
    input  wire         g,
    input  wire [W-1:0] d,
    output wire [W-1:0] q
);
`ifdef KAIROS_BEHAV
  reg [W-1:0] l;
  always @(*) if (!rst_n) l <= {W{1'b0}}; else if (g) l <= d ^ RV;
  assign q = l ^ RV;
`else
  wire [W-1:0] l;
  wire [W-1:0] dx = d ^ RV;
  genvar i;
  generate
    for (i = 0; i < W; i = i + 1) begin : g_l
      `KAIROS_DLHRQ u_l (.D(dx[i]), .GATE(g), .RESET_B(rst_n), .Q(l[i]));
    end
  endgenerate
  assign q = l ^ RV;
`endif
endmodule
`default_nettype wire
