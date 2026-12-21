/*
 * Kairos P4 - a protocol engine with three programmable engines on 24 pins:
 * two lanes that run Raspberry Pi PIO programs from private 256-word SRAM
 * program stores (with half-cycle timestamped I/O, line coding, CRC,
 * Manchester decoding and timeouts), and one RV32E core with a fixed cycle
 * table and 2 KB of memory that can pop and push the lanes' FIFOs, so that it
 * can act as an on-chip host for them.
 *
 * Pins:
 *   ui_in[0]  host CS_N   (RP2350 GPIO17 / SPI0 CSn)
 *   ui_in[1]  host SCK    (RP2350 GPIO18 / SPI0 SCK)
 *   ui_in[2]  host MOSI   (RP2350 GPIO19 / SPI0 TX)
 *   uo_out[3] host MISO while CS_N is low, interrupt request while it is high
 *   all other pins: protocol pins, assigned by firmware
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module tt_um_kairos_p4 #(
    // what each lane has (see kairos_lane.v); the defaults are the chip as built
    parameter NCELL    = 2,
    parameter L0_LH    = 2, parameter L0_CRC = 1, parameter L0_EDGE = 1, parameter L0_SLOT = 1,
    parameter L0_MANRX = 1, parameter L0_MATCH = 1,
    parameter L1_LH    = 1, parameter L1_CRC = 0, parameter L1_EDGE = 0, parameter L1_SLOT = 0,
    parameter L1_MANRX = 0, parameter L1_MATCH = 0
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  // Reset: asserted asynchronously (so the bidirectional pins are released
  // even without a clock), released synchronously. The falling-edge flops
  // get their own release, timed to the falling edge.
  reg [1:0] rs_p, rs_n;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) rs_p <= 2'b00;
    else rs_p <= {rs_p[0], 1'b1};
  end
  always @(negedge clk or negedge rst_n) begin
    if (!rst_n) rs_n <= 2'b00;
    else rs_n <= {rs_n[0], 1'b1};
  end
  wire arst_n  = rs_p[1];
  wire arst_nn = rs_n[1];

  wire [11:0] bus_addr;
  wire [31:0] bus_wdata, bus_rdata;
  wire        bus_we, bus_rack, bus_rreq, bus_pre, host_busy, miso, irq_line;
  wire [11:0] bus_pre_addr;
  wire [7:0]  irq_flags, core_uo;

  host_spi u_host (
      .clk(clk), .rst_n(arst_n),
      .sck_i(ui_in[1]), .cs_n_i(ui_in[0]), .mosi_i(ui_in[2]), .miso_o(miso),
      .status_byte(irq_flags),
      .bus_addr(bus_addr), .bus_wdata(bus_wdata), .bus_we(bus_we),
      .bus_rdata(bus_rdata), .bus_rack(bus_rack), .bus_rreq(bus_rreq),
      .bus_pre(bus_pre), .bus_pre_addr(bus_pre_addr), .busy(host_busy)
  );

  kairos_core #(
      .NCELL(NCELL),
      .L0_LH(L0_LH), .L0_CRC(L0_CRC), .L0_EDGE(L0_EDGE), .L0_SLOT(L0_SLOT), .L0_MANRX(L0_MANRX), .L0_MATCH(L0_MATCH),
      .L1_LH(L1_LH), .L1_CRC(L1_CRC), .L1_EDGE(L1_EDGE), .L1_SLOT(L1_SLOT), .L1_MANRX(L1_MANRX), .L1_MATCH(L1_MATCH)
  ) u_core (
      .clk(clk), .rst_n(arst_n), .rst_nn(arst_nn),
      .ui_in(ui_in), .uio_in(uio_in),
      .uo_out(core_uo), .uio_out(uio_out), .uio_oe(uio_oe),
      .bus_addr(bus_addr), .bus_wdata(bus_wdata), .bus_we(bus_we), .bus_rack(bus_rack),
      .bus_rreq(bus_rreq), .bus_pre(bus_pre), .bus_pre_addr(bus_pre_addr),
      .bus_rdata(bus_rdata), .irq_line(irq_line), .irq_flags(irq_flags)
  );

  assign uo_out = {core_uo[7:4], host_busy ? miso : irq_line, core_uo[2:0]};

  wire _unused = &{ena, core_uo[3], 1'b0};   // uo[3] carries MISO and the interrupt instead

endmodule
