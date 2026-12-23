`default_nettype none
`timescale 1ns / 1ps

/*
 * Testbench top for the cocotb tests of chip A (copied from entry_p4/test/tb.v; top renamed). It instantiates the chip and models
 * the board around it:
 *
 *  - ui_in is driven by the tests (host SPI pins and external inputs).
 *  - Each bidirectional uio line sees four things: the chip's driver, an
 *    optional external push-pull driver (ext_oe/ext_out), an optional
 *    external open-drain pull-down (ext_pd), and a resistor that pulls an
 *    undriven line high (or low, where pull_dn is set, e.g. USB D+).
 *  - Two drivers fighting each other is "contention". It is latched in
 *    contention_seen, and every test checks it at the end. This is how the
 *    tests prove that open-drain buses (I2C, 1-Wire, PS/2) are never driven
 *    high by the chip and that bus turnarounds (SWD, USB) are clean.
 *  - p0..p23 expose every pin as its own 1-bit net, numbered the way the
 *    chip's protocol engine numbers them:
 *        0-7   uio[0..7]    (bidirectional)
 *        8-15  uo_out[0..7] (outputs)
 *        16-23 ui_in[0..7]  (inputs)
 */
module tb ();

  // No waveform by default (disk); compile with -DDUMP for one (pins only at gate level).
`ifdef DUMP
  initial begin
    $dumpfile("tb.fst");
`ifdef GL_TEST
    $dumpvars(1, tb);
`else
    $dumpvars(0, tb);
`endif
    #1;
  end
`endif

  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  reg [7:0] ext_oe;   // external push-pull driver enable, per uio line
  reg [7:0] ext_out;  // external push-pull value
  reg [7:0] ext_pd;   // external open-drain pull-down (1 = pull low)
  reg [7:0] pull_dn;  // resistor direction for an undriven line (1 = pull down)

  initial begin
    ext_oe  = 8'h00;
    ext_out = 8'h00;
    ext_pd  = 8'h00;
    pull_dn = 8'h00;
  end

  // The routed netlist of this flow (final/nl) has no power ports, as in the Tiny Tapeout template's
  // testbench. Define USE_POWER_PINS for a powered netlist (pnl).
`ifdef USE_POWER_PINS
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_kairos_p5 user_project (
`ifdef USE_POWER_PINS
      .VPWR   (VPWR),
      .VGND   (VGND),
`endif
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  // Resolve each bidirectional line. Before reset the chip's outputs can be
  // X in gate-level simulation, so only a definite 1 on uio_oe counts as
  // the chip driving.
  genvar i;
  generate
    for (i = 0; i < 8; i = i + 1) begin : g_uio
      wire chip_drv = (uio_oe[i] === 1'b1);
      wire ext_drv  = (ext_oe[i] === 1'b1);
      assign uio_in[i] = ext_pd[i] ? 1'b0 :
                         chip_drv  ? uio_out[i] :
                         ext_drv   ? ext_out[i] : ~pull_dn[i];
    end
  endgenerate

  wire [7:0] contention = (uio_oe & ext_oe & (uio_out ^ ext_out)) |
                          (uio_oe & uio_out & ext_pd);
  reg contention_seen;
  reg [7:0] contention_pins;
  initial begin
    contention_seen = 1'b0;
    contention_pins = 8'h00;
  end
  always @(posedge clk) begin
    if (rst_n === 1'b1 && (|contention) === 1'b1) begin
      contention_seen <= 1'b1;
      contention_pins <= contention_pins | contention;
    end
  end

  // One net per pin, in the engine's pin numbering.
  wire p0  = uio_in[0];
  wire p1  = uio_in[1];
  wire p2  = uio_in[2];
  wire p3  = uio_in[3];
  wire p4  = uio_in[4];
  wire p5  = uio_in[5];
  wire p6  = uio_in[6];
  wire p7  = uio_in[7];
  wire p8  = uo_out[0];
  wire p9  = uo_out[1];
  wire p10 = uo_out[2];
  wire p11 = uo_out[3];
  wire p12 = uo_out[4];
  wire p13 = uo_out[5];
  wire p14 = uo_out[6];
  wire p15 = uo_out[7];
  wire p16 = ui_in[0];
  wire p17 = ui_in[1];
  wire p18 = ui_in[2];
  wire p19 = ui_in[3];
  wire p20 = ui_in[4];
  wire p21 = ui_in[5];
  wire p22 = ui_in[6];
  wire p23 = ui_in[7];

endmodule
