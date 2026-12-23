// Kairos P5, chip A (layout feasibility trial). Lanes, core, memories, pin unit, logic cells, IRQ flags, shadow monitor, host register bus.
// Made by lean_lane_rtl/scripts/mk_chip.py from the cost study's sources (lean_lane_rtl/variants, scripts/mk_*.py); edit those, not this file.
/*
 * kairos_core.v (prototype P4) - two lanes, each with a private 256-word
 * program store; one RV32E core with a 512-word memory (program, data and
 * packet buffer); the pin unit they share (synchronisers, falling-edge
 * sampling, glitch-free half-cycle outputs); registered logic cells; the IRQ
 * flags; and the host register bus.
 * Specified by sw/kairos/model.py (class Chip).
 *
 * Pin priority (the one rule). Everybody writes the same output word
 * {virtual pins, output enables of uio 7-0, pin levels 15-0}. Writes made in
 * one clock are applied in the order lane 0, lane 1, core, logic cells; a
 * later writer wins on the bits both write. A bit nobody writes keeps its
 * value. Output inversion and the open-drain rule come after that, so an
 * open-drain pin is never driven high, whoever writes it.
 *
 * Pad outputs. Every pad signal is the XOR of a rising-edge flop (pa) and a
 * falling-edge flop (pb). Only one of the two changes at any clock edge, so a
 * pad can never show a runt pulse, whether a write lands on the rising edge
 * or (half-cycle writes of a lane) on the falling edge.
 *
 * Core memory. The core owns the memory port in every clock in which it asks
 * for it (c_req). A host access waits in a one-entry request register and is
 * served in the first clock without a core request, so it never moves an
 * instruction of the core. Read data is kept in MCAP for the bridge.
 */
`default_nettype none

module kairos_core #(
    parameter NCELL     = 2,        // logic cells (1..4)
    parameter L0_LH     = 2,        // lane 0: log2 FIFO words per direction
    parameter L0_CRC    = 1,
    parameter L0_EDGE   = 1,
    parameter L0_SLOT   = 1,
    parameter L0_MANRX  = 1,
    parameter L0_MATCH  = 1,
    parameter L1_LH     = 1,        // lane 1
    parameter L1_CRC    = 0,
    parameter L1_EDGE   = 0,
    parameter L1_SLOT   = 0,
    parameter L1_MANRX  = 0,
    parameter L1_MATCH  = 0,
    parameter LH        = 2,   // GL_LEAN: FIFO size of every lane (log2 of the words per direction)
    parameter LH0       = 2   // GL_LEAN: of lane 0
) (
    input  wire        clk,
    input  wire        rst_n,       // asynchronous reset, released after a rising edge
    input  wire        rst_nn,      // the same, released after a falling edge (for the falling-edge flops)
    input  wire [7:0]  ui_in,
    input  wire [7:0]  uio_in,
    output wire [7:0]  uo_out,
    output wire [7:0]  uio_out,
    output wire [7:0]  uio_oe,
    input  wire [11:0] bus_addr,
    input  wire [31:0] bus_wdata,
    input  wire        bus_we,
    input  wire        bus_rack,
    input  wire        bus_rreq,    // the bridge samples bus_rdata in the next clock
    input  wire        bus_pre,     // read ahead: the word at bus_pre_addr will be sampled later
    input  wire [11:0] bus_pre_addr,
    output reg  [31:0] bus_rdata,
    output wire        irq_line,
    output wire [7:0]  irq_flags
);

  localparam NL = 2;
  localparam OEINV = 1'b1;
  localparam ADOPT0 = 1;

  // ------------------------------------------------------------------ registers
  reg [NL:0] ctrl_en;         // [k] lane k, [NL] core
  reg [NL-1:0] step_req;
  reg [7:0]  irq;
  reg [31:1] time_q;
  reg [4*NL-1:0] fdebug;      // {txstall, txover, rxunder, rxstall}, NL bits each
  // host-written configuration: per-pin output inversion (pads 0-15), input inversion (32 pins), open
  // drain and output-enable inversion (uio pads); logic cells: four 5-bit input selects, drive virtual
  // pin 24+k, override a pad, which pad, truth table
  wire [7:0]  inte;
  wire [15:0] cfg_oinv;
  wire [31:0] cfg_iinv;
  wire [7:0]  cfg_od, cfg_oeinv;
  wire [19:0] cw_in  [0:NCELL-1];
  wire [NCELL-1:0] cw_ven, cw_ovr;
  wire [4:0]  cw_pin [0:NCELL-1];
  wire [15:0] cw_lut [0:NCELL-1];
  reg [NCELL-1:0] cell_q;
  reg [23:0] p1, p2, n2, n3;
  reg [23:0] n1;              // falling-edge sample
  reg [31:0] pin_out;         // logical value per pin (bits 16-23 are never written)
  reg [7:0]  pin_oe;          // logical output enables of the uio pins
  reg [23:0] pa;              // pad toggle flops, rising edge:  {uio_oe, uo_out, uio_out}
  reg [23:0] pb;              // pad toggle flops, falling edge
  reg [NL-1:0] fetch_busy;
  // host access to the core memory
  reg        mp_w, mp_r;      // a write / a read is waiting for a free clock
  reg [8:0]  mp_addr;
  reg        mp_take;         // the memory output holds the host's word in this clock
  reg [31:0] mcap;            // the word read for the host
  reg        mcap_v;
  reg        memerr;          // a host access was lost (sticky)
  // shadow-execution monitor (SHMASK pins are withheld and compared with the wire)
  wire [15:0] sh_mask;        // pins 0-15 in shadow: not driven, compared every clock half
  wire [7:0]  sh_ctrl;        // [3:0] slack (half-cycles), [6:4] IRQ flag, [7] set it on a failure
  wire [15:0] sh_adopt;       // lane 0: 1-bit OUT to these pins takes its data bit from the wire
  reg        sh_fail;         // sticky: the first mismatch has been recorded
  reg [4:0]  sh_run;          // consecutive mismatching half-cycle samples (saturates at 31)
  reg [31:0] sh_time;         // record: TIME of the half-cycle flagged
  reg [15:0] sh_pins;         // record: pins that differed
  reg [1:0]  sh_who;          // record: last writer of the lowest differing pin (0 lane 0, 1 lane 1, 2 core, 3 cell)
  reg [24:0] sh_pc;           // record: {core pc, lane 1 pc, lane 0 pc}
  reg [31:0] sh_own;          // last writer of each pin 0-15, 2 bits per pin
  reg [23:0] wp1, wp2;        // would-drive pads through the same synchroniser as the wire (rising edge)
  reg [23:0] wn1;             // ... falling-edge sample
  reg [23:0] wn2, wn3;

  wire [31:0] time_r = {time_q, 1'b0};

  integer i, j;               // loop indexes of combinational blocks
  integer iq;                 // loop index of the clocked block
  genvar g, gb;

  // ------------------------------------------------------------------ pads
  function [23:0] pad_state;   // {uio_oe, uo_out, uio_out} for logical values and enables
    input [15:0] val;
    input [7:0]  oe;
    input [15:0] oinv;
    input [7:0]  od;
    reg [15:0] v;
    begin
      v = val ^ oinv;
      pad_state = {(oe & ~od) | (oe & od & ~v[7:0]), v[15:8], v[7:0] & ~od};
    end
  endfunction

  wire [23:0] pad = pa ^ pb;     // the would-drive pads; a pin in SHMASK is withheld from the pad
  wire [7:0]  uo_real = pad[15:8] & ~sh_mask[15:8];
  assign uio_out = pad[7:0];
  assign uo_out  = uo_real;
  assign uio_oe  = pad[23:16] & ~sh_mask[7:0];

  // ------------------------------------------------------------------ pad inputs, virtual pins, cells
  // a withheld uo pin k reads its partner input ui k (the wire it is compared with)
  wire [23:0] raw  = {ui_in, uo_real | (ui_in & sh_mask[15:8]), uio_in} ^ cfg_iinv[23:0];
  reg  [7:0]  virt_c;
  always @(*) begin
    virt_c = pin_out[31:24];
    for (i = 0; i < NCELL; i = i + 1)
      if (cw_ven[i]) virt_c[i] = cell_q[i];
  end
  wire [7:0]  virt = virt_c ^ cfg_iinv[31:24];
  wire [31:0] pins_bus = {virt, p2};
  wire [31:0] n3_bus   = {virt, n3};

  wire [NCELL-1:0] cell_comb;
  generate
    for (g = 0; g < NCELL; g = g + 1) begin : g_cell
      wire [3:0] idx = {pins_bus[cw_in[g][19:15]], pins_bus[cw_in[g][14:10]],
                        pins_bus[cw_in[g][9:5]], pins_bus[cw_in[g][4:0]]};
      assign cell_comb[g] = cw_lut[g][idx];
    end
  endgenerate

  always @(negedge clk or negedge rst_nn) begin
    if (!rst_nn) begin
      n1 <= 24'd0;
      wn1 <= 24'd0;
      pb <= 24'd0;
    end else begin
      n1 <= raw;
      wn1 <= {8'd0, pad[15:8], 8'd0};   // V1: uo bank only
      pb <= pad_state(pin_out[15:0], pin_oe ^ cfg_oeinv, cfg_oinv, cfg_od) ^ pa;
    end
  end

  // ------------------------------------------------------------------ bus decode
  localparam [6:0] A_END = 2 + NL;
  localparam [3:0] PM_END = NL;
  wire [6:0] a_blk  = bus_addr[11:5];
  wire       a_lane = (a_blk >= 7'd2) && (a_blk < A_END);                      // 0x040, 0x060 (, 0x080)
  wire [1:0] a_ln   = a_blk[1:0] - 2'd2;
  wire       a_bank = (a_blk == 7'd5);                                          // 0x0A0: helper bank (GL_LEAN)
  wire       a_pm   = (bus_addr[11:8] >= 4'd1) && (bus_addr[11:8] <= PM_END);   // 0x100 per lane
  wire       a_mem  = (bus_addr[11:9] == 3'b010);                              // 0x400-0x5FF
  wire       w_ctrl = bus_we && (bus_addr == 12'h001);
  wire [7:0] sh_irq;         // IRQ flag set by the shadow monitor's first failure (declared early, set below)

  // ------------------------------------------------------------------ lanes
  wire [7:0]  l_pma  [0:NL-1];
  wire [31:0] l_ir   [0:NL-1];
  wire [31:0] l_rd   [0:NL-1];
  wire [31:0] l_om   [0:NL-1];
  wire [31:0] l_ov   [0:NL-1];
  wire [31:0] l_oh   [0:NL-1];
  wire [7:0]  l_em   [0:NL-1];
  wire [7:0]  l_ev   [0:NL-1];
  wire [7:0]  l_eh   [0:NL-1];
  wire [7:0]  l_iset [0:NL-1];
  wire [7:0]  l_iclr [0:NL-1];
  wire [NL-1:0] l_halt, l_txst, l_rxst, l_txov, l_rxun, l_txfull, l_rxfull;
  wire [NL-1:0] l_rxv, l_txaf, l_txe;
  wire [3:0]  l_txl  [0:NL-1];
  wire [3:0]  l_rxl  [0:NL-1];
  wire [NL-1:0] pm_we;
  wire [7:0]  l_pc   [0:NL-1];
  wire [31:0] l_rxh  [0:NL-1];
  wire [1:0]  c_pop, c_push;
  wire [2:0]  c_pop3 = {1'b0, c_pop};
  wire [2:0]  c_push3 = {1'b0, c_push};
  wire [31:0] c_txd;

  wire [32*NL-1:0] hp_d, hp_q;
  wire [13*NL-1:0] hp_c;
  wire [3*NL-1:0]  hp_rsel;
  wire [16*NL-1:0] hp_f;
  wire [24*NL-1:0] hp_sv;
  wire [31:0]      hb_rd = 32'd0;
  generate
    for (g = 0; g < NL; g = g + 1) begin : g_lane
      wire sel = a_lane && (a_ln == g);
      wire        lw;            // the lane stores into its program store
      wire [3:0]  lws;
      wire [31:0] lwd;
      assign pm_we[g] = bus_we && a_pm && (bus_addr[9:8] == g + 1);
      kairos_pmem_bm u_pmem (
          .clk(clk), .we(pm_we[g] || lw),
          .addr(pm_we[g] ? bus_addr[7:0] : l_pma[g]),
          .din(pm_we[g] ? bus_wdata : lwd),
          .bm(pm_we[g] ? 32'hFFFF_FFFF : {{8{lws[3]}}, {8{lws[2]}}, {8{lws[1]}}, {8{lws[0]}}}),
          .dout(l_ir[g])
      );
      kairos_lane #(.LANE(g), .LH(g == 0 ? LH0 : LH), .HAS_CRC(g == 0), .HAS_EDGE(g == 0), .HAS_SLOT(g == 0), .HAS_MANRX(g == 0),
                    .HAS_MATCH(g == 0), .HAS_ADOPT(g == 0 ? ADOPT0 : 0)) u_lane (
          .clk(clk), .rst_n(rst_n),
          .rst_ln(rst_nn),
          .en(ctrl_en[g]),
          .step(step_req[g]),
          .restart(w_ctrl && bus_wdata[4 + g]),
          .divrestart(w_ctrl && bus_wdata[8 + g]),
          .bp_skip_set(w_ctrl && ((bus_wdata[g] && !ctrl_en[g]) || bus_wdata[12 + g])),
          .fetch_busy(fetch_busy[g]), .ir(l_ir[g]), .pm_addr(l_pma[g]),
          .pm_host(pm_we[g]), .pm_we(lw), .pm_wstrb(lws), .pm_wdata(lwd),
          .pins(pins_bus), .n3_bus(n3_bus),
          .irq(irq), .time_now(time_r),
          .bus_we(bus_we && sel), .bus_rack(bus_rack && sel),
          .bus_off(bus_addr[4:0]), .bus_wdata(bus_wdata), .bus_rdata(l_rd[g]),
          .out_m(l_om[g]), .out_v(l_ov[g]), .out_h(l_oh[g]),
          .oe_m(l_em[g]), .oe_v(l_ev[g]), .oe_h(l_eh[g]),
          .irq_set(l_iset[g]), .irq_clr(l_iclr[g]),
          .halt(l_halt[g]),
          .ev_txstall(l_txst[g]), .ev_rxstall(l_rxst[g]),
          .ev_txover(l_txov[g]), .ev_rxunder(l_rxun[g]),
          .tx_level(l_txl[g]), .rx_level(l_rxl[g]),
          .tx_full(l_txfull[g]), .rx_full(l_rxfull[g]),
          .c_push(c_push3[g]), .c_wdata(c_txd), .c_pop(c_pop3[g]),
          .rx_head_o(l_rxh[g]), .rx_valid(l_rxv[g]), .tx_afull(l_txaf[g]), .tx_empty(l_txe[g]),
          .shfail(sh_fail), .adopt_m(g == 0 ? sh_adopt : 16'd0), .pc_o(l_pc[g])
      );
    end
  endgenerate

  // ------------------------------------------------------------------ the core and its memory
  wire        c_run = ctrl_en[NL];
  wire [8:0]  c_addr;
  wire        c_we, c_mreq;
  wire [31:0] c_wdata, mem_dout;
  wire [3:0]  c_wstrb;
  wire [31:0] c_pm, c_pv;
  wire [7:0]  c_iset, c_iclr;
  wire        c_halted, c_illegal, c_late;
  wire [8:0]  c_pc;
  // FLAGS: per lane {RX full, TX empty, TX has room, RX has data}, then the IRQ flags
  wire [15:0] c_flags = {irq, l_rxfull[1], l_txe[1], ~l_txfull[1], l_rxv[1],
                              l_rxfull[0], l_txe[0], ~l_txfull[0], l_rxv[0]};

  rv_core u_rv (
      .clk(clk), .rst_n(rst_n), .run(c_run),
      .rst_ln(rst_nn),
      .mem_addr(c_addr), .mem_we(c_we), .mem_wdata(c_wdata), .mem_wstrb(c_wstrb),
      .mem_rdata(mem_dout), .mem_req(c_mreq),
      .pins(pins_bus), .outw({pin_out[31:24], pin_oe, pin_out[15:0]}),
      .pw_m(c_pm), .pw_v(c_pv),
      .rx_valid(l_rxv[1:0]), .rx_data0(l_rxh[0]), .rx_data1(l_rxh[1]), .rx_pop(c_pop),
      .tx_full(l_txfull[1:0]), .tx_afull(l_txaf[1:0]), .tx_push(c_push), .tx_data(c_txd),
      .flags(c_flags), .irq_set(c_iset), .irq_clr(c_iclr),
      .halted(c_halted), .illegal(c_illegal), .late(c_late), .dbg_pc(c_pc)
  );

  wire        c_req  = c_run && c_mreq;          // the core uses the port in this clock
  wire        c_wr   = c_run && c_we;
  wire        g_w    = mp_w && !c_req;           // the waiting host access is served
  wire        g_r    = mp_r && !c_req;
  kairos_cmem u_cmem (
      .clk(clk),
      .we(c_wr || g_w),
      .re((c_req && !c_wr) || g_r),
      .addr(c_req ? c_addr : mp_addr),
      .din(c_req ? c_wdata : bus_wdata),
      .bm(c_req ? {{8{c_wstrb[3]}}, {8{c_wstrb[2]}}, {8{c_wstrb[1]}}, {8{c_wstrb[0]}}} : 32'hFFFF_FFFF),
      .dout(mem_dout)
  );
  wire        h_wr   = bus_we && a_mem;                          // new host requests
  wire        h_rd   = bus_pre && (bus_pre_addr[11:9] == 3'b010);
  wire        mp_left = (mp_w && !g_w) || (mp_r && !g_r);        // a request that is still waiting

  // ------------------------------------------------------------------ merge pin writes: lane 0, lane 1, core, cells
  reg [31:0] po_n;
  reg [15:0] hv_n;           // pins whose last write this cycle lands half a cycle late
  reg [7:0]  oe_n, ho_n;
  reg [7:0]  iset_all, iclr_all;
  reg [31:0] own_n;          // last writer of pins 0-15 after this cycle's writes
  always @(*) begin
    po_n = pin_out;
    hv_n = 16'd0;
    oe_n = pin_oe;
    ho_n = 8'd0;
    iset_all = c_iset;
    iclr_all = c_iclr;
    own_n = sh_own;
    for (i = 0; i < NL; i = i + 1) begin
      for (j = 8; j < 16; j = j + 1)
        if (l_om[i][j]) own_n[2*j +: 2] = i[1:0];
      po_n = (po_n & ~l_om[i]) | (l_ov[i] & l_om[i]);
      hv_n = (hv_n & ~l_om[i][15:0]) | (l_oh[i][15:0] & l_om[i][15:0]);
      oe_n = (oe_n & ~l_em[i]) | (l_ev[i] & l_em[i]);
      ho_n = (ho_n & ~l_em[i]) | (l_eh[i] & l_em[i]);
      iset_all = iset_all | l_iset[i];
      iclr_all = iclr_all | l_iclr[i];
    end
    // the core: whole-cycle writes to levels, virtual pins and output enables
    po_n = (po_n & ~c_pm) | (c_pv & c_pm);
    hv_n = hv_n & ~c_pm[15:0];
    oe_n = (oe_n & ~c_pm[23:16]) | (c_pv[23:16] & c_pm[23:16]);
    ho_n = ho_n & ~c_pm[23:16];
    for (j = 8; j < 16; j = j + 1)
      if (c_pm[j]) own_n[2*j +: 2] = 2'd2;
    // a logic cell that overrides a pad writes it every cycle, above everybody
    for (i = 0; i < NCELL; i = i + 1) begin
      if (cw_ovr[i] && !cw_pin[i][4]) begin
        po_n[cw_pin[i][3:0]] = cell_comb[i];
        hv_n[cw_pin[i][3:0]] = 1'b0;
        if (cw_pin[i][3]) own_n[{cw_pin[i][3:0], 1'b0} +: 2] = 2'd3;
      end
    end
    own_n = 32'd0;             // V2: owner tracking removed
  end
  // first-half pad values of the next cycle: a half-cycle write keeps the old value until the falling edge
  wire [15:0] val_h0 = (pin_out[15:0] & hv_n) | (po_n[15:0] & ~hv_n);
  wire [7:0]  oe_h0  = (pin_oe & ho_n) | (oe_n & ~ho_n);

  // ------------------------------------------------------------------ shadow monitor: compare
  // The would-drive pads go through flops that match the wire's synchronisers (rising: wp1 ->
  // wp2 like p1 -> p2; falling: wn1 -> wn2 -> wn3 like n1 -> n2 -> n3), so the wire sample and
  // the value the engines meant to drive at the same instant are compared: a perfect wire gives
  // no difference, whatever the clock. uio pin k (driven, enable 1) is compared with uio_in k;
  // uo pin k with ui_in k.
  function [15:0] sh_diff;
    input [23:0] w;           // would-drive {oe, uo, uio_out}
    input [15:0] s;           // synchronised raw sample {ui, uio}
    input [15:0] iv;          // input inversion of those pins
    input [15:0] m;
    begin
      sh_diff = {m[15:8] & (w[15:8] ^ s[15:8] ^ iv[15:8]), 8'd0};   // V1: uo bank (pins 8-15) only
    end
  endfunction
  wire [15:0] sh_mm_a = sh_diff(wn3, {n3[23:16], n3[7:0]}, {cfg_iinv[23:16], cfg_iinv[7:0]}, sh_mask);    // earlier half (falling-edge sample)
  wire [15:0] sh_mm_b = sh_diff(wp2, {p2[23:16], p2[7:0]}, {cfg_iinv[23:16], cfg_iinv[7:0]}, sh_mask);    // later half (rising-edge sample)
  wire [4:0]  sh_run_a = (sh_mm_a == 16'd0) ? 5'd0 : (sh_run == 5'd31) ? 5'd31 : sh_run + 5'd1;
  wire [4:0]  sh_run_b = (sh_mm_b == 16'd0) ? 5'd0 : (sh_run_a == 5'd31) ? 5'd31 : sh_run_a + 5'd1;
  wire        sh_fa = (sh_mm_a != 16'd0) && (sh_run_a > {1'b0, sh_ctrl[3:0]});
  wire        sh_fb = (sh_mm_b != 16'd0) && (sh_run_b > {1'b0, sh_ctrl[3:0]});
  wire        sh_new = !sh_fail && (sh_fa || sh_fb);
  wire [15:0] sh_mm = sh_fa ? sh_mm_a : sh_mm_b;
  reg  [3:0]  sh_low;        // lowest differing pin
  always @(*) begin
    sh_low = 4'd8;
    for (j = 15; j >= 8; j = j - 1)
      if (sh_mm[j]) sh_low = j[3:0];
  end
  wire        w_shclr = bus_we && (bus_addr == 12'h017) && bus_wdata[0];

  // ------------------------------------------------------------------ read mux
  reg [31:0] fstat, flevel, fdbg_rd;
  always @(*) begin
    fstat = 32'd0;
    flevel = 32'd0;
    fdbg_rd = 32'd0;
    for (i = 0; i < NL; i = i + 1) begin
      fstat[i]      = l_rxfull[i];
      fstat[8 + i]  = (l_rxl[i] == 4'd0);
      fstat[16 + i] = l_txfull[i];
      fstat[24 + i] = (l_txl[i] == 4'd0);
      flevel[8*i +: 4]     = l_txl[i];
      flevel[8*i + 4 +: 4] = l_rxl[i];
      fdbg_rd[i]      = fdebug[i];
      fdbg_rd[8 + i]  = fdebug[NL + i];
      fdbg_rd[16 + i] = fdebug[2*NL + i];
      fdbg_rd[24 + i] = fdebug[3*NL + i];
    end
  end

  always @(*) begin
    if (a_mem) begin
      bus_rdata = mcap;
    end else if (a_lane) begin
      bus_rdata = l_rd[a_ln];
    end else if (a_bank) begin
      bus_rdata = hb_rd;
    end else begin
      case (bus_addr)
        12'h000: bus_rdata = 32'h4B41_4952;    // "KAIR"
        12'h001: bus_rdata = {{(31-NL){1'b0}}, ctrl_en};
        12'h002: bus_rdata = fstat;
        12'h003: bus_rdata = fdbg_rd;
        12'h004: bus_rdata = flevel;
        12'h005: bus_rdata = {24'd0, irq};
        12'h007: bus_rdata = {24'd0, inte};
        12'h008: bus_rdata = time_r;
        12'h009: bus_rdata = pins_bus;
        12'h00A: bus_rdata = {pin_out[31:24], 8'd0, pin_out[15:0]};
        12'h00B: bus_rdata = {24'd0, pin_oe};
        12'h00C: bus_rdata = 32'h0004_0000;
        12'h00D: bus_rdata = {7'd0, c_pc, 9'd0, mcap_v, mp_w | mp_r, memerr, c_late, c_illegal, c_halted, c_run};
        12'h014: bus_rdata = {16'd0, sh_mask};
        12'h015: bus_rdata = {24'd0, sh_ctrl};
        12'h016: bus_rdata = {16'd0, sh_adopt};
        12'h017: bus_rdata = {14'd0, sh_who, 3'd0, sh_run, 7'd0, sh_fail};
        12'h018: bus_rdata = sh_time;
        12'h019: bus_rdata = {16'd0, sh_pins};
        12'h01A: bus_rdata = {7'd0, sh_pc};
        default: bus_rdata = 32'd0;
      endcase
    end
  end

  assign sh_irq = (sh_new && sh_ctrl[7]) ? (8'd1 << sh_ctrl[6:4]) : 8'd0;
  assign irq_line  = |(irq & inte);
  assign irq_flags = irq;

  // ------------------------------------------------------------------ host-written configuration in latches
  // One clock gate per word. A write in clock N opens the word's latches during the high half of clock
  // N+1 (contract: cfg_d keeps its value during the clock after bus_we), so the new value is visible
  // from the start of clock N+1, as with flip-flops.
  wire        rst_l = rst_nn;
  // the data of a host write, kept in a flop row for the clock in which the addressed latches are open
  wire        ck_cfg;
  reg  [31:0] cfg_wd;
  kairos_cg u_g_cfg (.clk(clk), .en(bus_we), .gclk(ck_cfg));
  always @(posedge ck_cfg or negedge rst_n) begin
    if (!rst_n) cfg_wd <= 32'd0;
    else cfg_wd <= bus_wdata;
  end
  wire [31:0] cfg_d = cfg_wd;
  wire g_inte;
  kairos_cg u_g_inte (.clk(clk), .en(bus_we && bus_addr == 12'h007), .gclk(g_inte));
  kairos_lat #(.W(8)) u_l_inte (.rst_n(rst_l), .g(g_inte), .d(cfg_d[7:0]), .q(inte));
  generate
    for (g = 0; g < 4; g = g + 1) begin : g_pcfg         // PINCFG0-3: 4 bits per pin {oeinv, od, iinv, oinv}
      wire       gp;
      wire [7:0] d_oi, d_ii, d_od, d_oe;
      for (gb = 0; gb < 8; gb = gb + 1) begin : g_b
        assign d_oi[gb] = cfg_d[4*gb];
        assign d_ii[gb] = cfg_d[4*gb + 1];
        assign d_od[gb] = cfg_d[4*gb + 2];
        assign d_oe[gb] = cfg_d[4*gb + 3];
      end
      kairos_cg u_g (.clk(clk), .en(bus_we && bus_addr[11:2] == 10'h004 && bus_addr[1:0] == g), .gclk(gp));
      kairos_lat #(.W(8)) u_ii (.rst_n(rst_l), .g(gp), .d(d_ii), .q(cfg_iinv[8*g +: 8]));
      if (g < 2) begin : g_oi
        kairos_lat #(.W(8)) u_oi (.rst_n(rst_l), .g(gp), .d(d_oi), .q(cfg_oinv[8*g +: 8]));
      end
      if (g == 0) begin : g_od
        kairos_lat #(.W(8)) u_od (.rst_n(rst_l), .g(gp), .d(d_od), .q(cfg_od));
        if (OEINV) begin : g_oe
          kairos_lat #(.W(8)) u_oe (.rst_n(rst_l), .g(gp), .d(d_oe), .q(cfg_oeinv));
        end else begin : g_nooe
          assign cfg_oeinv = 8'd0;
        end
      end
      wire _unused = &{d_oi, d_od, d_oe, 1'b0};
    end
    for (g = 0; g < NCELL; g = g + 1) begin : g_cw         // CELLn: two words each
      wire g0, g1;
      kairos_cg u_g0 (.clk(clk), .en(bus_we && bus_addr[11:3] == 9'h004 && bus_addr[2:1] == g && !bus_addr[0]), .gclk(g0));
      kairos_cg u_g1 (.clk(clk), .en(bus_we && bus_addr[11:3] == 9'h004 && bus_addr[2:1] == g && bus_addr[0]), .gclk(g1));
      kairos_lat #(.W(27)) u_l0 (.rst_n(rst_l), .g(g0),
          .d({cfg_d[31:27], cfg_d[26], cfg_d[25], cfg_d[22:18], cfg_d[16:12], cfg_d[10:6], cfg_d[4:0]}),
          .q({cw_pin[g], cw_ovr[g], cw_ven[g], cw_in[g]}));
      kairos_lat #(.W(16)) u_l1 (.rst_n(rst_l), .g(g1), .d(cfg_d[15:0]), .q(cw_lut[g]));
    end
  endgenerate
  wire g_shm, g_shc, g_sha;
  kairos_cg u_g_shm (.clk(clk), .en(bus_we && bus_addr == 12'h014), .gclk(g_shm));
  kairos_cg u_g_shc (.clk(clk), .en(bus_we && bus_addr == 12'h015), .gclk(g_shc));
  kairos_cg u_g_sha (.clk(clk), .en(bus_we && bus_addr == 12'h016), .gclk(g_sha));
  kairos_lat #(.W(8)) u_l_shm (.rst_n(rst_l), .g(g_shm), .d(cfg_d[15:8]), .q(sh_mask[15:8]));     // V1: pins 8-15 only
  kairos_lat #(.W(8)) u_l_shc (.rst_n(rst_l), .g(g_shc), .d(cfg_d[7:0]), .q(sh_ctrl));
  kairos_lat #(.W(8)) u_l_sha (.rst_n(rst_l), .g(g_sha), .d(cfg_d[15:8]), .q(sh_adopt[15:8]));
  assign sh_mask[7:0] = 8'd0;
  assign sh_adopt[7:0] = 8'd0;

  // ------------------------------------------------------------------ state update
  wire [4*NL-1:0] fd_set = {l_txst, l_txov, l_rxun, l_rxst};
  wire [4*NL-1:0] fd_clr = {bus_wdata[24 +: NL], bus_wdata[16 +: NL], bus_wdata[8 +: NL], bus_wdata[0 +: NL]};

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ctrl_en <= {(NL+1){1'b0}}; step_req <= {NL{1'b0}}; irq <= 8'd0; time_q <= 31'd0;
      fdebug <= {(4*NL){1'b0}}; cell_q <= {NCELL{1'b0}};
      p1 <= 24'd0; p2 <= 24'd0; n2 <= 24'd0; n3 <= 24'd0;
      pin_out <= 32'd0; pin_oe <= 8'd0; pa <= 24'd0;
      fetch_busy <= {NL{1'b1}};
      mp_w <= 1'b0; mp_r <= 1'b0; mp_addr <= 9'd0; mp_take <= 1'b0; mcap <= 32'd0; mcap_v <= 1'b0;
      memerr <= 1'b0;
      sh_fail <= 1'b0; sh_run <= 5'd0;
      sh_time <= 32'd0; sh_pins <= 16'd0; sh_who <= 2'd0; sh_pc <= 25'd0; sh_own <= 32'd0;
      wp1 <= 24'd0; wp2 <= 24'd0; wn2 <= 24'd0; wn3 <= 24'd0;
    end else begin
      // pins
      p1 <= raw;
      p2 <= p1;
      n2 <= n1;
      n3 <= n2;
      cell_q <= cell_comb;
      pin_out <= {po_n[31:24], 8'd0, po_n[15:0]};
      pin_oe <= oe_n;
      pa <= pad_state(val_h0, oe_h0 ^ cfg_oeinv, cfg_oinv, cfg_od) ^ pb;
      fetch_busy <= pm_we;

      // control
      step_req <= {NL{1'b0}};
      ctrl_en <= ctrl_en & {1'b1, ~l_halt};
      time_q <= time_q + 31'd1;
      fdebug <= fdebug | fd_set;
      irq <= (irq & ~iclr_all) | iset_all | sh_irq;

      // shadow monitor
      wp1 <= {8'd0, pad[15:8], 8'd0};
      wp2 <= wp1;
      wn2 <= wn1;
      wn3 <= wn2;
      sh_own <= own_n;
      sh_run <= sh_run_b;
      if (sh_new) begin
        sh_fail <= 1'b1;
        sh_time <= {16'd0, time_r[15:0] - (sh_fa ? 16'd4 : 16'd3)};   // V2: TIME low 16 bits
        sh_pins <= sh_mm;
        sh_who  <= 2'd0;                          // V2: no owner tracking
        sh_pc   <= {17'd0, l_pc[0]};                  // V2: lane 0 PC only
      end
      if (w_shclr) begin
        sh_fail <= 1'b0; sh_run <= 5'd0; sh_time <= 32'd0; sh_pins <= 16'd0; sh_who <= 2'd0; sh_pc <= 25'd0;
      end

      // host access to the core memory: one request waits for a clock the core leaves free
      mp_take <= g_r;
      if (mp_take) begin
        mcap <= mem_dout;
        mcap_v <= 1'b1;
      end
      if (g_w) mp_w <= 1'b0;
      if (g_r) mp_r <= 1'b0;
      if (bus_we && mp_w && !g_w) begin        // the data of a waiting write is gone
        mp_w <= 1'b0;
        memerr <= 1'b1;
      end
      if (h_wr) begin
        mp_w <= 1'b1; mp_r <= 1'b0; mp_addr <= bus_addr[8:0];
        if (mp_left) memerr <= 1'b1;
      end else if (h_rd) begin
        mp_r <= 1'b1; mp_w <= 1'b0; mp_addr <= bus_pre_addr[8:0];
        mcap_v <= 1'b0;
        if (mp_left) memerr <= 1'b1;
      end
      if (bus_rreq && a_mem && !(mcap_v || mp_take)) memerr <= 1'b1;   // sampled before the word was there

      if (bus_we) begin
        case (bus_addr)
          12'h001: begin
            ctrl_en <= bus_wdata[NL:0];
            step_req <= bus_wdata[12 +: NL];
          end
          12'h003: fdebug <= (fdebug & ~fd_clr) | fd_set;
          12'h005: irq <= (irq & ~iclr_all & ~bus_wdata[7:0]) | iset_all | sh_irq;
          12'h006: irq <= (irq & ~iclr_all) | iset_all | sh_irq | bus_wdata[7:0];
          12'h008: time_q <= bus_wdata[31:1];
          12'h00D: if (bus_wdata[4]) memerr <= 1'b0;
          default: ;
        endcase
      end
    end
  end

`ifdef FORMAL_CORE
  // ---- Formal properties, proved with SymbiYosys (formal/core.sby). -------------------
  // Both clock edges are modelled (multiclock); the lanes' program stores and the core
  // memory are cut out, so the properties hold for ANY program and memory contents.
  (* gclk *) reg f_gclk;
  reg        f_past_valid = 1'b0;
  reg        f_rn = 1'b0, f_rnn = 1'b0;   // the two resets at the previous instant
  reg [23:0] f_pa, f_pb;
  reg [7:0]  f_od_prev;
  always @(posedge f_gclk) begin
    f_past_valid <= 1'b1;
    f_pa <= pa;
    f_pb <= pb;
    f_rn <= rst_n;
    f_rnn <= rst_nn;
  end
  always @(posedge clk) f_od_prev <= cfg_od;
  // Environment (what src/project.v guarantees): both resets are active at the
  // start, and they are always asserted together; they are released separately.
  always @(*) if (!f_past_valid) assume(!rst_n && !rst_nn);
  always @(*) if (f_rn && !rst_n) assume(f_rnn && !rst_nn);
  always @(*) if (f_rnn && !rst_nn) assume(f_rn && !rst_n);
  // 1. The pin-priority rule never drives an open-drain pin high: the output value of
  //    an open-drain pin is always 0, so the pin can only pull low or let go, whatever
  //    the lanes, the core and the cells write (from the cycle after its open-drain
  //    bit was set).
  always @(*) if (f_past_valid) assert((uio_out & cfg_od & f_od_prev) == 8'd0);
  // 2. Reset releases every bidirectional pin at once, with or without a clock.
  //    (The formal model of an asynchronous reset acts one instant after the pin.)
  always @(*) if (!f_rn && !f_rnn && !rst_n && !rst_nn) assert(uio_oe == 8'd0);
  // 3. No pad can glitch: of the two flops whose XOR drives a pad, at most one
  //    changes at any instant (outside reset, which clears both).
  always @(posedge f_gclk) if (f_rn && f_rnn && rst_n && rst_nn) assert(((pa ^ f_pa) & (pb ^ f_pb)) == 24'd0);
  // Helper invariant for the induction: while only the falling-edge reset is
  // still active, the falling-edge pad flops are zero.
  always @(*) if (!f_rnn && !rst_nn) assert(pb == 24'd0);
  // 4. Memory arbitration: the host is served only in a clock the core does not use,
  //    and the memory is never written and read, or addressed by both, in one clock.
  always @(*) if (f_past_valid && rst_n) begin
    assert(!((g_w || g_r) && c_req));
    assert(!(mp_w && mp_r));
  end

  // ---- Shadow monitor (any program, any wire, any host writes) ----
  // Registers sampled at each rising edge; f_sh_ok = no reset since the last rising edge.
  reg        f_sh_ok;
  reg        f_fail_q, f_clr_q, f_new_q;
  reg [74:0] f_rec_q;
  reg [15:0] f_mask_q;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_sh_ok <= 1'b0;
    else begin
      f_sh_ok  <= 1'b1;
      f_fail_q <= sh_fail;
      f_clr_q  <= w_shclr;
      f_new_q  <= (sh_fa || sh_fb) && !w_shclr;
      f_rec_q  <= {sh_time, sh_pins, sh_who, sh_pc};
      f_mask_q <= sh_mask;
    end
  end
  always @(*) if (f_sh_ok && rst_n) begin
    // 5. The first-mismatch record is latched: once SHFAIL is set, it and the record
    //    (SHTIME, SHPINS, who, SHPC) stay exactly as they are until the host clears them.
    if (f_fail_q && !f_clr_q) assert(sh_fail && {sh_time, sh_pins, sh_who, sh_pc} == f_rec_q);
    // 6. SHFAIL never rises without a compared difference, and the pins it records did
    //    differ and were in shadow.
    if (!f_fail_q && sh_fail) assert(f_new_q && sh_pins != 16'd0 && (sh_pins & ~f_mask_q) == 16'd0);
  end

`ifdef FORMAL_SHADOW_ENV
  // 7. No false positive (formal/shadow.sby): if the wire always carries exactly what the
  //    engines mean to drive (every uio pin they enable, and ui k = uo k), SHFAIL never
  //    rises, for any program, mask, slack, clock pattern and reset timing. Environment:
  //    no host write to the input-inversion configuration (PINCFG), so it stays 0.
  always @(*) begin
    assume(ui_in == pad[15:8]);
    assume(((uio_in ^ pad[7:0]) & pad[23:16]) == 8'd0);
    assume(!(bus_we && bus_addr[11:2] == 10'h004));
    assume(cfg_iinv == 32'd0);
  end
  function [15:0] f_d;          // differences on every pin, mask ignored
    input [23:0] w;
    input [23:0] smp;
    begin
      f_d = {w[15:8] ^ smp[23:16], w[23:16] & (w[7:0] ^ smp[7:0])};
    end
  endfunction
  always @(*) begin
    // helper invariants: each would-drive flop agrees with the wire flop beside it
    assert(f_d(wp1, p1) == 16'd0);
    assert(f_d(wp2, p2) == 16'd0);
    assert(f_d(wn1, n1) == 16'd0);
    assert(f_d(wn2, n2) == 16'd0);
    assert(f_d(wn3, n3) == 16'd0);
    assert(sh_run == 5'd0);
    assert(!sh_fail);
  end
`endif
`endif

endmodule
