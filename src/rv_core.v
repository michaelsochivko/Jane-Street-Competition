// Kairos P5, chip A (layout feasibility trial). RV32E core, slim variant C4.
// Made by lean_lane_rtl/scripts/mk_chip.py from the cost study's sources (lean_lane_rtl/variants, scripts/mk_*.py); edit those, not this file.
/*
 * rv_core.v - the RV32E core of prototype P4: three stages, a fixed cycle
 * table and register-mapped timed I/O. It is the P3 core (lab/p3_rv32e) with
 * its pins, events and FIFOs connected to the rest of the chip:
 *   - pin reads come from the chip's pin unit (32 pins: 24 pads, 8 virtual),
 *     pin writes go to the chip's shared output word as (mask, value);
 *   - the two host FIFO ports became four lane FIFO ports (pop the RX FIFO and
 *     push the TX FIFO of each lane, blocking, one clock);
 *   - an event wait also ends on the FLAGS (lane FIFO flags, IRQ flags) that
 *     FMASK selects;
 *   - mem_req tells the chip in which clocks the core uses the memory port.
 *
 * Stages
 *   F  the synchronous memory access (address clocked into the memory at one
 *      edge, word on mem_rdata during the following cycle)
 *   D  decode, register read, port read, forwarding (instruction register IR)
 *   X  ALU, branch decision, register write, port write
 *
 * Cycle table (gap between the first X cycle of an instruction and the first
 * X cycle of the next one):
 *   ALU, shift, compare, LUI, AUIPC, FENCE, port write   1
 *   branch not taken                                     1
 *   branch taken                                         3
 *   JAL                                                  2   (redirect from D)
 *   JALR                                                 3
 *   load                                                 2
 *   store                                                2
 *   wait (write to x16, x26, x27)                        1 + n, n >= 1 wait cycles
 *   blocking lane FIFO access                            extra cycles in D
 *   EBREAK, ECALL, illegal                               halt
 *
 * Registers x1..x15 are ordinary. x16..x31 are ports (see USER_GUIDE.md):
 *        read                          write
 *   x16  DL                            DL       set the deadline and sleep
 *   x17  TIME                          DLSET    set the deadline
 *   x18  PIN  (pins 0-31)              OUT      output word = value
 *   x19  FLAGS                         SET      output word |= value
 *   x20  RX0  (pop lane 0, blocking)   CLR      output word &= ~value
 *   x21  RX1  (pop lane 1, blocking)   TGL      output word ^= value
 *   x22  0                             TX0      push to lane 0 (blocking)
 *   x23  0                             TX1      push to lane 1 (blocking)
 *   x24  INA                           BIT      one bit of the output word
 *   x25  INB                           ODB      open-drain write: enable bit = ~value[0]
 *   x26  CHG                           WAITCHG  snapshot = value, sleep until an event
 *   x27  EVT                           WAITCHGT the same, or the deadline
 *   x28  0                             PINSEL
 *   x29  0                             EVMASK
 *   x30  0                             FMASK
 *   x31  0                             CTL      [7:0] set IRQ flags, [15:8] clear them, [16] clear LATE
 * The output word is {virtual pins 31:24, output enables of pins 7-0, levels of pins 15-0}.
 * Port reads are sampled in D (the cycle before the instruction executes);
 * port writes land at the end of the instruction's X cycle.
 *
 * The memory has one port. A load or a store borrows it for one edge; the
 * word that was in flight goes to a 32-bit skid register, so the stall is
 * local to the load or store.
 */
`default_nettype none

// A register the program writes: flip-flops (LAT = 0: cleared by clr, written with d) or latches
// (LAT = 1: opened in the high half of the clock after clr or we, data from the write buffer wb)
module core_reg #(parameter W = 32, parameter LAT = 0) (
    input wire clk, input wire rst_n, input wire clr, input wire we,
    input wire [W-1:0] d, input wire [W-1:0] wb, output wire [W-1:0] q);
  generate
    if (LAT != 0) begin : g_l
      wire g;
      kairos_cg u_g (.clk(clk), .en(clr | we), .gclk(g));
      kairos_lat #(.W(W)) u_l (.rst_n(rst_n), .g(g), .d(wb), .q(q));
      wire _unused = &{d, 1'b0};
    end else begin : g_f
      reg [W-1:0] r;
      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) r <= {W{1'b0}};
        else if (clr) r <= {W{1'b0}};
        else if (we) r <= d;
      end
      assign q = r;
      wire _unused = &{wb, 1'b0};
    end
  endgenerate
endmodule

module rv_core #(
    parameter RF = 1,       // register file: 0 flops, 1 latches + write buffer, 2 latches written in the low half
    parameter PL = 2,       // port registers in latches: 1 PINSEL/EVMASK/FMASK, 2 also DL and SNAP
    parameter CG = 1        // 1: clock gates on the D/X register, IR, the skid register and EVT
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rst_ln,      // reset of the latches, released after a falling clock edge
    input  wire        run,         // 0: core held in reset (synchronous), ports cleared

    // 512 x 32 synchronous memory, one port
    output wire [8:0]  mem_addr,
    output wire        mem_we,
    output wire [31:0] mem_wdata,
    output wire [3:0]  mem_wstrb,
    input  wire [31:0] mem_rdata,
    output wire        mem_req,     // the core uses the memory port in this clock

    // pins
    input  wire [31:0] pins,        // the 32 pins as the lanes see them (synchronised pads, virtual pins)
    input  wire [31:0] outw,        // the chip's output word now (for TGL)
    output wire [31:0] pw_m,        // write to the output word in this clock: mask
    output wire [31:0] pw_v,        //   and value

    // lane FIFOs
    input  wire [1:0]  rx_valid,    // RX FIFO of lane k is not empty
    output wire [1:0]  rx_pop,
    input  wire [31:0] rx_data0,    // its head
    input  wire [31:0] rx_data1,
    input  wire [1:0]  tx_full,
    input  wire [1:0]  tx_afull,    // exactly one free word
    output wire [1:0]  tx_push,
    output wire [31:0] tx_data,

    // flags: [7:0] lane FIFO flags, [15:8] IRQ flags
    input  wire [15:0] flags,
    output wire [7:0]  irq_set,
    output wire [7:0]  irq_clr,

    // status
    output wire        halted,
    output wire        illegal,
    output wire        late,
    output wire [8:0]  dbg_pc
);

  localparam [1:0] XS_RUN = 2'd0, XS_MEM2 = 2'd1, XS_WAIT = 2'd2, XS_HALT = 2'd3;

  // ------------------------------------------------------------------
  // State
  // ------------------------------------------------------------------
  // fetch
  reg  [8:0]  fa;          // address of the last fetch issued
  reg         fl_valid;    // mem_rdata holds an instruction this cycle (pc = fa)
  reg  [31:0] ir;
  reg  [8:0]  ir_pc;
  reg         ir_valid;
  reg  [31:0] sk;          // skid register
  reg  [8:0]  sk_pc;
  reg         sk_valid;

  // D/X register
  reg         x_valid;
  reg  [1:0]  xst;
  reg  [31:0] xa, xb;
  reg  [10:0] x_imm;
  reg  [8:0]  x_pc;
  reg  [4:0]  x_rd;
  reg  [2:0]  x_f3;
  reg         x_wr;        // writes rd (register or port)
  reg         x_load, x_store, x_branch, x_jalr, x_wait, x_halt, x_ill;
  reg         x_sub, x_shr, x_sha;
  reg  [6:0]  x_sel;       // one-hot: 0 add, 1 slt, 2 sltu, 3 xor, 4 or, 5 and, 6 shift; none = pass B
  reg  [1:0]  x_alo;       // low address bits of a load (kept for MEM2)
  reg         w_first;     // first cycle of a wait

  // registers
  wire [511:0] rf;        // x0..x15, 32 bits each; x0 is never written and stays 0

  // ports
  reg  [27:0] tcnt;        // TIME[31:4]; reads as the reader's execution cycle
  wire [31:0] dl;          // deadline, 1/16 clock units
  wire [31:0] snap;
  wire [31:0] evmask;
  wire [15:0] fmask;
  wire [4:0]  insel_a, insel_b;
  wire [4:0]  osel;
  wire [2:0]  odsel;
  reg         late_q;
  reg         ill_q;
  reg  [31:0] pins_prev;   // PIN one cycle ago
  reg  [27:0] evt;         // time of the last change of a pin selected by EVMASK

  // ------------------------------------------------------------------
  // X stage
  // ------------------------------------------------------------------
  wire x_first = run & (xst == XS_RUN) & x_valid;   // nothing executes in a clock with run = 0

  wire [31:0] b_inv = xb ^ {32{x_sub}};
  wire [31:0] sum   = xa + b_inv + {31'd0, x_sub};
  // Branch and set-less-than decisions use a tree comparator of their own, not the adder's
  // carry chain: the taken/not-taken decision goes straight to the memory address.
  wire        eq, lt_u;
  p3_cmp #(.LOGW(5)) u_cmp (.a(xa), .b(xb), .ltu(lt_u), .eq(eq));
  wire        lt_s  = (xa[31] ^ xb[31]) ? xa[31] : lt_u;

  // one right shifter; left shifts go through it bit-reversed
  wire [31:0] xa_rev;
  genvar gi;
  generate
    for (gi = 0; gi < 32; gi = gi + 1) begin : g_rev
      assign xa_rev[gi] = xa[31-gi];
    end
  endgenerate
  wire [31:0] sh_in  = x_shr ? xa : xa_rev;
  wire [32:0] sh_ext = {x_sha & sh_in[31], sh_in};
  wire [32:0] sh_r   = $signed(sh_ext) >>> xb[4:0];
  wire [31:0] sh_res;
  generate
    for (gi = 0; gi < 32; gi = gi + 1) begin : g_rev2
      assign sh_res[gi] = x_shr ? sh_r[gi] : sh_r[31-gi];
    end
  endgenerate

  wire [31:0] alu_res =
      ({32{x_sel[0]}} & sum) |
      ({32{x_sel[1]}} & {31'd0, lt_s}) |
      ({32{x_sel[2]}} & {31'd0, lt_u}) |
      ({32{x_sel[3]}} & (xa ^ xb)) |
      ({32{x_sel[4]}} & (xa | xb)) |
      ({32{x_sel[5]}} & (xa & xb)) |
      ({32{x_sel[6]}} & sh_res) |
      ({32{~|x_sel}}  & xb);

  reg cond;
  always @* begin
    case (x_f3)
      3'b000:  cond = eq;
      3'b001:  cond = ~eq;
      3'b100:  cond = lt_s;
      3'b101:  cond = ~lt_s;
      3'b110:  cond = lt_u;
      default: cond = ~lt_u;
    endcase
  end

  // address adder: load/store address, JALR target, branch target (all modulo 2 KB)
  wire [10:0] aa_base  = x_branch ? {x_pc, 2'b00} : xa[10:0];
  wire [10:0] aa       = aa_base + x_imm;

  wire x_redirect = x_first & (x_jalr | (x_branch & cond));
  wire x_memacc   = x_first & (x_load | x_store);

  // wait exit
  // TIME >= deadline, modulo 2^28 (the sign of TIME - DL), again with a tree comparator
  wire        t_ltu, t_eq27;
  p3_cmp #(.LOGW(5)) u_tcmp (.a({5'd0, tcnt[26:0]}), .b({5'd0, dl[30:4]}), .ltu(t_ltu), .eq(t_eq27));
  wire        t_sign       = tcnt[27] ^ dl[31] ^ t_ltu;      // bit 27 of TIME - DL
  wire        t_equal      = t_eq27 & (tcnt[27] == dl[31]);
  wire        time_reached = ~t_sign;
  wire [31:0] evdiff       = (pins ^ snap) & evmask;
  wire        ev           = (|evdiff) | (|(flags & fmask));
  wire        wait_exit    = (x_rd[3:0] == 4'd0)  ? time_reached :
                             (x_rd[3:0] == 4'd10) ? ev : (ev | time_reached);
  wire        late_set     = (xst == XS_WAIT) & w_first & (x_rd[3:0] == 4'd0) & time_reached & ~t_equal;

  wire x_multi = x_load | x_store | x_wait | x_halt;
  wire x_done  = (xst == XS_RUN)  ? (~x_valid | ~x_multi) :
                 (xst == XS_MEM2) ? 1'b1 :
                 (xst == XS_WAIT) ? wait_exit : 1'b0;

  // load data
  wire [1:0]  la = x_alo;
  wire [7:0]  ld_b = la[1] ? (la[0] ? mem_rdata[31:24] : mem_rdata[23:16])
                           : (la[0] ? mem_rdata[15:8]  : mem_rdata[7:0]);
  wire [15:0] ld_h = la[1] ? mem_rdata[31:16] : mem_rdata[15:0];
  wire [31:0] load_data = (x_f3[1:0] == 2'b00) ? {{24{~x_f3[2] & ld_b[7]}}, ld_b} :
                          (x_f3[1:0] == 2'b01) ? {{16{~x_f3[2] & ld_h[15]}}, ld_h} : mem_rdata;

  // store data
  assign mem_wdata = (x_f3[1:0] == 2'b00) ? {4{xb[7:0]}} :
                     (x_f3[1:0] == 2'b01) ? {2{xb[15:0]}} : xb;
  assign mem_wstrb = (x_f3[1:0] == 2'b00) ? (4'b0001 << aa[1:0]) :
                     (x_f3[1:0] == 2'b01) ? (aa[1] ? 4'b1100 : 4'b0011) : 4'b1111;
  assign mem_we    = x_first & x_store;

  // register write and forwarding value
  wire        x_wreg   = x_valid & x_wr & ~x_rd[4] & (x_rd[3:0] != 4'd0);
  wire        rf_we    = run & x_wreg & (((xst == XS_RUN) & ~x_load) | ((xst == XS_MEM2) & x_load));
  wire [31:0] fwd_val  = (xst == XS_MEM2) ? load_data : alu_res;

  // port write strobe
  wire        pw       = x_first & x_wr & x_rd[4] & ~x_load;
  wire [3:0]  pw_idx   = x_rd[3:0];

  // ------------------------------------------------------------------
  // D stage
  // ------------------------------------------------------------------
  wire [6:0] opc   = ir[6:0];
  wire [2:0] f3    = ir[14:12];
  wire [4:0] d_rd  = ir[11:7];
  wire [4:0] d_rs1 = ir[19:15];
  wire [4:0] d_rs2 = ir[24:20];
  wire       f7z   = (ir[31:25] == 7'b0000000);
  wire       f7s   = (ir[31:25] == 7'b0100000);

  wire d_lui    = (opc == 7'b0110111);
  wire d_auipc  = (opc == 7'b0010111);
  wire d_jal    = (opc == 7'b1101111);
  wire d_jalr   = (opc == 7'b1100111) & (f3 == 3'b000);
  wire d_branch = (opc == 7'b1100011) & (f3[2:1] != 2'b01);
  wire d_load   = (opc == 7'b0000011) & ((f3 == 3'b000) | (f3 == 3'b001) | (f3 == 3'b010) | (f3 == 3'b100) | (f3 == 3'b101));
  wire d_store  = (opc == 7'b0100011) & ((f3 == 3'b000) | (f3 == 3'b001) | (f3 == 3'b010));
  wire d_opimm  = (opc == 7'b0010011) & ((f3 == 3'b001) ? f7z : (f3 == 3'b101) ? (f7z | f7s) : 1'b1);
  wire d_op     = (opc == 7'b0110011) & (f7z | (f7s & ((f3 == 3'b000) | (f3 == 3'b101))));
  wire d_fence  = (opc == 7'b0001111);
  wire d_ecall  = (ir == 32'h00000073);
  wire d_ebreak = (ir == 32'h00100073);
  wire d_legal  = d_lui | d_auipc | d_jal | d_jalr | d_branch | d_load | d_store | d_opimm | d_op | d_fence;
  wire d_halt   = ~d_legal;
  wire d_ill    = ~d_legal & ~d_ecall & ~d_ebreak;

  wire d_wr      = d_lui | d_auipc | d_jal | d_jalr | d_load | d_opimm | d_op;
  wire d_wr_port = (d_lui | d_auipc | d_jal | d_jalr | d_opimm | d_op) & d_rd[4];
  wire d_use1    = d_jalr | d_branch | d_load | d_store | d_opimm | d_op;
  wire d_use2    = d_branch | d_store | d_op;
  wire d_alu     = d_opimm | d_op;
  wire d_wait    = d_wr_port & ((d_rd[3:0] == 4'd0) | (d_rd[3:0] == 4'd10) | (d_rd[3:0] == 4'd11));

  wire [31:0] imm_i = {{20{ir[31]}}, ir[31:20]};
  wire [31:0] imm_u = {ir[31:12], 12'd0};
  wire [10:0] imm11 = d_store  ? {ir[30:25], ir[11:7]} :
                      d_branch ? {ir[30:25], ir[11:8], 1'b0} : ir[30:20];
  wire [8:0]  jal_target = ir_pc + ir[30:22];
  wire [31:0] link  = {21'd0, ir_pc + 9'd1, 2'b00};

  // lane FIFO blocking: a read of RXk waits for a word, a write of TXk for room
  wire [1:0] d_rd_rx = {(d_use1 & (d_rs1 == 5'd21)) | (d_use2 & (d_rs2 == 5'd21)),
                        (d_use1 & (d_rs1 == 5'd20)) | (d_use2 & (d_rs2 == 5'd20))};
  wire [1:0] d_wr_tx = {d_wr_port & (d_rd == 5'd23), d_wr_port & (d_rd == 5'd22)};
  assign tx_push = {pw & (pw_idx == 4'd7), pw & (pw_idx == 4'd6)};
  assign tx_data = alu_res;
  wire d_block   = (|(d_rd_rx & ~rx_valid)) | (|(d_wr_tx & (tx_full | (tx_afull & tx_push))));

  wire d_adv     = x_done & ir_valid & ~d_block & ~x_redirect;
  wire d_jal_go  = d_adv & d_jal;
  wire redirect  = x_redirect | d_jal_go;
  assign rx_pop  = {2{d_adv & run}} & d_rd_rx;

  // port read values
  wire        dl_fwd   = pw & (pw_idx == 4'd1);
  wire [31:0] p_dl     = dl_fwd ? alu_res : dl;
  wire [31:0] p_time   = {tcnt, 4'd0};
  wire        bit_a    = pins[insel_a];
  wire        bit_b    = pins[insel_b];
  wire [31:0] p_flags  = {15'd0, late_q | late_set, flags};
  wire        pin_chg  = |((pins ^ pins_prev) & evmask);
  wire [31:0] p_evt    = {pin_chg ? tcnt : evt, 4'd0};

  // port read multiplexers (one per operand)
  reg [31:0] port1, port2;
  always @* begin
    case (d_rs1[3:0])
      4'd0:    port1 = p_dl;
      4'd1:    port1 = p_time;
      4'd2:    port1 = pins;
      4'd3:    port1 = p_flags;
      4'd4:    port1 = rx_data0;
      4'd5:    port1 = rx_data1;
      4'd8:    port1 = {31'd0, bit_a};
      4'd9:    port1 = {31'd0, bit_b};
      4'd10:   port1 = evdiff;
      4'd11:   port1 = p_evt;
      default: port1 = 32'd0;
    endcase
    case (d_rs2[3:0])
      4'd0:    port2 = p_dl;
      4'd1:    port2 = p_time;
      4'd2:    port2 = pins;
      4'd3:    port2 = p_flags;
      4'd4:    port2 = rx_data0;
      4'd5:    port2 = rx_data1;
      4'd8:    port2 = {31'd0, bit_a};
      4'd9:    port2 = {31'd0, bit_b};
      4'd10:   port2 = evdiff;
      4'd11:   port2 = p_evt;
      default: port2 = 32'd0;
    endcase
  end

  wire [31:0] rf_r1 = rf[{d_rs1[3:0], 5'd0} +: 32];
  wire [31:0] rf_r2 = rf[{d_rs2[3:0], 5'd0} +: 32];
  wire        fwd1  = x_wreg & (x_rd[3:0] == d_rs1[3:0]) & ~d_rs1[4];
  wire        fwd2  = x_wreg & (x_rd[3:0] == d_rs2[3:0]) & ~d_rs2[4];
  wire [31:0] rs1v  = d_rs1[4] ? port1 : fwd1 ? fwd_val : rf_r1;
  wire [31:0] rs2v  = d_rs2[4] ? port2 : fwd2 ? fwd_val : rf_r2;

  wire [31:0] d_a = d_auipc ? {21'd0, ir_pc, 2'b00} : rs1v;
  wire [31:0] d_b = d_use2 ? rs2v :
                    (d_lui | d_auipc) ? imm_u :
                    (d_jal | d_jalr)  ? link : imm_i;

  wire [6:0] d_sel;
  assign d_sel[0] = d_auipc | (d_alu & (f3 == 3'b000));
  assign d_sel[1] = d_alu & (f3 == 3'b010);
  assign d_sel[2] = d_alu & (f3 == 3'b011);
  assign d_sel[3] = d_alu & (f3 == 3'b100);
  assign d_sel[4] = d_alu & (f3 == 3'b110);
  assign d_sel[5] = d_alu & (f3 == 3'b111);
  assign d_sel[6] = d_alu & ((f3 == 3'b001) | (f3 == 3'b101));
  wire d_sub = d_branch | (d_alu & ((f3 == 3'b010) | (f3 == 3'b011))) | (d_op & (f3 == 3'b000) & ir[30]);

  // ------------------------------------------------------------------
  // Fetch
  // ------------------------------------------------------------------
  wire        in_valid = fl_valid | sk_valid;
  wire [31:0] in_word  = sk_valid ? sk : mem_rdata;
  wire [8:0]  in_pc    = sk_valid ? sk_pc : fa;
  wire        ir_free  = ~ir_valid | d_adv;
  wire        issue    = redirect | (~x_memacc & (ir_free | ~in_valid));

  // x_redirect has priority in the outer multiplexer, so the inner select need not wait for it
  wire d_jal_sel = x_done & ir_valid & ~d_block & d_jal;
  assign mem_addr = (x_memacc | x_redirect) ? aa[10:2] :
                    d_jal_sel               ? jal_target : (fa + 9'd1);

  assign mem_req = issue | x_memacc;

  // writes to the chip's output word: {virtual pins, output enables, pin levels}
  wire [31:0] bit_m = 32'd1 << osel;
  wire [31:0] odb_m = 32'd1 << {2'b10, odsel};
  wire        pw_out = pw & (pw_idx == 4'd2);
  wire        pw_set = pw & (pw_idx == 4'd3);
  wire        pw_clr = pw & (pw_idx == 4'd4);
  wire        pw_tgl = pw & (pw_idx == 4'd5);
  wire        pw_bit = pw & (pw_idx == 4'd8);
  wire        pw_odb = pw & (pw_idx == 4'd9);
  assign pw_m = ({32{pw_out}} & 32'hFFFF_FFFF) |
                ({32{pw_set | pw_clr | pw_tgl}} & alu_res) |
                ({32{pw_bit}} & bit_m) | ({32{pw_odb}} & odb_m);
  assign pw_v = ({32{pw_out}} & alu_res) | {32{pw_set}} | ({32{pw_tgl}} & ~outw) |
                {32{pw_bit & alu_res[0]}} | {32{pw_odb & ~alu_res[0]}};
  wire        pw_ctl = pw & (pw_idx == 4'd15);
  assign irq_set = {8{pw_ctl}} & alu_res[7:0];
  assign irq_clr = {8{pw_ctl}} & alu_res[15:8];

  assign halted  = (xst == XS_HALT);
  assign illegal = ill_q;
  assign late    = late_q;
  assign dbg_pc  = x_pc;
  wire _unused = &{sh_r[32], 1'b0};

  // ------------------------------------------------------------------
  // Sequential
  // ------------------------------------------------------------------
  // ---- write buffer: the value written to a register or port, kept for the clock after the write.
  // A latch row is opened in the high half of that clock, so a read in that clock passes through
  // the open latch from the buffer, which does not change until the next rising edge.
  wire        rst_l  = rst_ln;
  wire        clr    = ~run;
  wire [31:0] wb;
  wire [31:0] wb_d   = run ? fwd_val : 32'd0;
  wire        wb_ld  = clr | rf_we | pw;
  generate
    if (RF == 1 || PL != 0) begin : g_wb
      wire       ck_wb;
      reg [31:0] wb_q;
      kairos_cg u_cwb (.clk(clk), .en(wb_ld), .gclk(ck_wb));
      always @(posedge ck_wb or negedge rst_n) begin
        if (!rst_n) wb_q <= 32'd0;
        else wb_q <= wb_d;
      end
      assign wb = wb_q;
    end else begin : g_nowb
      assign wb = 32'd0;
      wire _unused_wb = &{wb_d, wb_ld, 1'b0};
    end
  endgenerate

  // ---- register file
  wire [15:0] rf_row = rf_we ? (16'd1 << x_rd[3:0]) : 16'd0;
  wire        clk_n  = ~clk;
  assign rf[31:0] = 32'd0;
  generate
    for (gi = 1; gi < 16; gi = gi + 1) begin : g_rf
      if (RF == 0) begin : g_ff
        reg [31:0] q;
        always @(posedge clk or negedge rst_n) begin
          if (!rst_n) q <= 32'd0;
          else if (rf_row[gi]) q <= fwd_val;
        end
        assign rf[32*gi +: 32] = q;
      end else if (RF == 1) begin : g_lat          // from the write buffer, high half of the next clock
        wire g;
        kairos_cg u_g (.clk(clk), .en(rf_row[gi]), .gclk(g));
        kairos_lat #(.W(32)) u_l (.rst_n(rst_l), .g(g), .d(wb), .q(rf[32*gi +: 32]));
      end else begin : g_lat2                      // directly, low half of the write clock
        wire g;
        kairos_cg u_g (.clk(clk_n), .en(rf_row[gi]), .gclk(g));
        kairos_lat #(.W(32)) u_l (.rst_n(rst_l), .g(g), .d(fwd_val), .q(rf[32*gi +: 32]));
      end
    end
  endgenerate
  wire _unused_rf = &{rf_row[0], clk_n, 1'b0};

  // ---- port registers written by the program
  wire [15:0] pw_dec = pw ? (16'd1 << pw_idx) : 16'd0;
  core_reg #(.W(32), .LAT(PL >= 2)) u_dl   (.clk(clk), .rst_n((PL >= 2) ? rst_l : rst_n), .clr(clr), .we(pw_dec[0] | pw_dec[1]),
                                            .d(alu_res), .wb(wb), .q(dl));
  core_reg #(.W(32), .LAT(PL >= 2)) u_snap (.clk(clk), .rst_n((PL >= 2) ? rst_l : rst_n), .clr(clr), .we(pw_dec[10] | pw_dec[11]),
                                            .d(alu_res), .wb(wb), .q(snap));
  core_reg #(.W(18), .LAT(PL >= 1)) u_psel (.clk(clk), .rst_n((PL >= 1) ? rst_l : rst_n), .clr(clr), .we(pw_dec[12]),
                                            .d({alu_res[26:24], alu_res[20:16], alu_res[12:8], alu_res[4:0]}),
                                            .wb({wb[26:24], wb[20:16], wb[12:8], wb[4:0]}),
                                            .q({odsel, osel, insel_b, insel_a}));
  core_reg #(.W(32), .LAT(PL >= 1)) u_evm  (.clk(clk), .rst_n((PL >= 1) ? rst_l : rst_n), .clr(clr), .we(pw_dec[13]),
                                            .d(alu_res), .wb(wb), .q(evmask));
  core_reg #(.W(16), .LAT(PL >= 1)) u_fm   (.clk(clk), .rst_n((PL >= 1) ? rst_l : rst_n), .clr(clr), .we(pw_dec[14]),
                                            .d(alu_res[15:0]), .wb(wb[15:0]), .q(fmask));

  // ---- register groups with an enable: a hold path (CG = 0) or a gated clock (CG = 1)
  wire        en_x   = run & x_done & d_adv;                    // D/X register
  wire        en_ir  = run & ~redirect & ir_free;               // instruction register
  wire        en_sk  = run & ~redirect & ~ir_free & fl_valid;   // skid register
  wire        en_evt = clr | pin_chg;                           // EVT
  wire        ck_x, ck_ir, ck_sk, ck_evt;
  generate
    if (CG != 0) begin : g_cg
      kairos_cg u_cx  (.clk(clk), .en(en_x),   .gclk(ck_x));
      kairos_cg u_cir (.clk(clk), .en(en_ir),  .gclk(ck_ir));
      kairos_cg u_csk (.clk(clk), .en(en_sk),  .gclk(ck_sk));
      kairos_cg u_cev (.clk(clk), .en(en_evt), .gclk(ck_evt));
    end else begin : g_nocg
      assign ck_x = clk;
      assign ck_ir = clk;
      assign ck_sk = clk;
      assign ck_evt = clk;
    end
  endgenerate
  wire        q_x   = (CG != 0) | en_x;
  wire        q_ir  = (CG != 0) | en_ir;
  wire        q_sk  = (CG != 0) | en_sk;
  wire        q_evt = (CG != 0) | en_evt;

  always @(posedge ck_x or negedge rst_n) begin
    if (!rst_n) begin
      xa <= 32'd0; xb <= 32'd0; x_imm <= 11'd0; x_pc <= 9'd0; x_rd <= 5'd0; x_f3 <= 3'd0;
      x_wr <= 1'b0; x_load <= 1'b0; x_store <= 1'b0; x_branch <= 1'b0; x_jalr <= 1'b0;
      x_wait <= 1'b0; x_halt <= 1'b0; x_ill <= 1'b0; x_sub <= 1'b0; x_shr <= 1'b0; x_sha <= 1'b0;
      x_sel <= 7'd0;
    end else if (q_x) begin
      xa <= d_a; xb <= d_b; x_imm <= imm11; x_pc <= ir_pc; x_rd <= d_rd; x_f3 <= f3;
      x_wr <= d_wr; x_load <= d_load; x_store <= d_store; x_branch <= d_branch; x_jalr <= d_jalr;
      x_wait <= d_wait; x_halt <= d_halt; x_ill <= d_ill;
      x_sub <= d_sub; x_shr <= f3[2]; x_sha <= ir[30]; x_sel <= d_sel;
    end
  end
  always @(posedge ck_ir or negedge rst_n) begin
    if (!rst_n) begin
      ir <= 32'd0; ir_pc <= 9'd0;
    end else if (q_ir) begin
      ir <= in_word; ir_pc <= in_pc;
    end
  end
  always @(posedge ck_sk or negedge rst_n) begin
    if (!rst_n) begin
      sk <= 32'd0; sk_pc <= 9'd0;
    end else if (q_sk) begin
      sk <= mem_rdata; sk_pc <= fa;
    end
  end
  always @(posedge ck_evt or negedge rst_n) begin
    if (!rst_n) evt <= 28'd0;
    else if (q_evt) evt <= run ? tcnt : 28'd0;
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fa <= 9'h1FF; fl_valid <= 1'b0;
      ir_valid <= 1'b0; sk_valid <= 1'b0;
      x_valid <= 1'b0; xst <= XS_RUN;
      x_alo <= 2'd0; w_first <= 1'b0;
      tcnt <= 28'd1; late_q <= 1'b0; ill_q <= 1'b0;
      pins_prev <= 32'd0;
    end else begin
      pins_prev <= pins;

      if (!run) begin
        fa <= 9'h1FF; fl_valid <= 1'b0; ir_valid <= 1'b0; sk_valid <= 1'b0;
        x_valid <= 1'b0; xst <= XS_RUN; w_first <= 1'b0;
        tcnt <= 28'd1; late_q <= 1'b0; ill_q <= 1'b0;
      end else begin
        tcnt <= tcnt + 28'd1;

        // ---- fetch ----
        if (issue) fa <= mem_addr;
        fl_valid <= issue;
        if (redirect) begin
          ir_valid <= 1'b0;
          sk_valid <= 1'b0;
        end else begin
          if (ir_free) begin
            ir_valid <= in_valid;
            sk_valid <= 1'b0;
          end else if (fl_valid) begin
            sk_valid <= 1'b1;
          end
        end

        // ---- D -> X ----
        w_first <= 1'b0;
        if (x_done) begin
          xst     <= XS_RUN;
          x_valid <= d_adv;
        end else if (x_first) begin
          xst     <= x_halt ? XS_HALT : x_wait ? XS_WAIT : XS_MEM2;
          w_first <= x_wait;
          x_alo   <= aa[1:0];
          if (x_halt) ill_q <= x_ill;
        end

        // ---- ports ----
        if (late_set) late_q <= 1'b1;
        if (pw_dec[15] && alu_res[16]) late_q <= 1'b0;
      end
    end
  end


`ifdef FORMAL_P3
  // ------------------------------------------------------------------
  // Cycle-exactness, proved by induction (formal/p3_core.sby).
  //
  // Theorem. Let an instruction start executing in cycle s (x_first). The next
  // instruction starts executing in cycle s + cost + stall, where
  //   cost  = 2 for a load or store, 3 for jalr or a taken branch, 2 for jal, else 1
  //           (a function of the instruction class and, for branches, taken/not taken)
  //   stall = the cycles spent in the WAIT state plus the cycles in which the next
  //           instruction was held in D by a blocking lane FIFO access.
  // Nothing else - no register value, no memory content, no pin - changes the gap.
  //
  // f_cnt counts the fixed part down. A: no instruction starts while it is non-zero.
  // B: once it is zero an instruction starts, unless the cycle is excused (WAIT, HALT,
  // the FIFO blocked the instruction in the previous cycle, or run is 0: nothing
  // executes in a clock with run = 0, and the core restarts from address 0). S*: the pipeline
  // invariants that make A and B inductive.
  // ------------------------------------------------------------------
  reg [1:0] f_cnt;
  reg       f_x_jal;
  reg       f_blk;
  wire [1:0] f_cost = (x_load | x_store) ? 2'd2 :
                      (x_jalr | (x_branch & cond)) ? 2'd3 :
                      f_x_jal ? 2'd2 : 2'd1;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      f_cnt <= 2'd3; f_x_jal <= 1'b0; f_blk <= 1'b0;
    end else if (!run) begin
      f_cnt <= 2'd3; f_blk <= 1'b0;
    end else begin
      if (x_first) f_cnt <= f_cost - 2'd1;
      else if (f_cnt != 2'd0) f_cnt <= f_cnt - 2'd1;
      if (x_done & d_adv) f_x_jal <= d_jal;
      f_blk <= x_done & ir_valid & d_block & ~x_redirect;
    end
  end
  reg f_req_q;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) f_req_q <= 1'b0;
    else f_req_q <= run & mem_req;
  end

`ifdef FORMAL_MC
  (* gclk *) reg f_gclk;
  reg f_ck = 1'b0;
  always @(posedge f_gclk) f_ck <= ~f_ck;
  always @(*) assume (clk == f_ck);
`endif
  // reset: low in the first step, high afterwards
  always @* if ($initstate) assume (!rst_n); else assume (rst_n);

  wire f_one_buf = sk_valid ^ fl_valid;
  wire f_xf      = (xst == XS_RUN) & x_valid;     // x_first without the run gate (a state invariant)
  always @(posedge clk) begin
    if (rst_n) begin
      // ---- the theorem ----
      A_no_early:  assert (!x_first || f_cnt == 2'd0);
      B_no_late:   assert (!(f_cnt == 2'd0 && !x_first) || xst == XS_WAIT || xst == XS_HALT || f_blk || !run);
      // ---- pipeline invariants ----
      S0: assert (!(sk_valid && fl_valid));
      S1: assert (!sk_valid || ir_valid);
      S2: assert (f_cnt != 2'd3 || (!ir_valid && !sk_valid && !fl_valid && !x_valid && xst == XS_RUN));
      S3: assert (f_cnt != 2'd2 || (!ir_valid && !sk_valid && fl_valid &&
                                    ((xst == XS_RUN && !x_valid) || xst == XS_WAIT)));
      S4: assert (f_cnt != 2'd1 || (ir_valid && f_one_buf &&
                                    ((xst == XS_RUN && !x_valid) || xst == XS_WAIT || xst == XS_MEM2)));
      S5: assert (f_cnt != 2'd0 || xst == XS_HALT ||
                  ((f_xf && f_x_jal) ? (!ir_valid && !sk_valid && fl_valid) : (ir_valid && f_one_buf)));
      S6: assert (xst != XS_MEM2 || (f_cnt == 2'd1 && x_valid && (x_load || x_store)));
      S7: assert (xst != XS_WAIT || (x_valid && x_wait));
      S8: assert (!f_blk || (xst == XS_RUN && !x_valid && f_cnt == 2'd0));
      S9: assert (xst != XS_HALT || x_valid);
      // one class per instruction in X (what the decoder guarantees)
      S10: assert (!x_valid || ({1'b0, x_load} + x_store + x_branch + x_jalr + x_halt + f_x_jal <= 3'd1));
      S11: assert (!x_valid || !x_wait || !(x_load || x_store || x_branch || x_halt));
      // ---- cheap extras ----
      X0_is_zero:  assert (rf[31:0] == 32'd0);
      POP_VALID:   assert ((rx_pop & ~rx_valid) == 0);
      // the memory port: the core reads the memory's output only in the clock after one of
      // its own requests, so an access by anybody else in a clock without a request
      // (mem_req = 0) can change neither what the core fetches nor what it loads
      M_FETCH:     assert (!fl_valid || f_req_q);
      M_LOAD:      assert (xst != XS_MEM2 || f_req_q);
      M_WRITE:     assert (!mem_we || mem_req);
    end
  end
  // a few reachability checks so that the proof is not vacuous
  always @(posedge clk) begin
    if (rst_n) begin
      C_load:   cover (x_first && x_load);
      C_taken:  cover (x_first && x_branch && cond);
      C_wait2:  cover (xst == XS_WAIT && !w_first && wait_exit);
      C_late:   cover (late_q);
      C_blk:    cover (f_blk);
      C_halt:   cover (xst == XS_HALT);
    end
  end
`endif
endmodule


/*
 * p3_cmp - unsigned "a < b" and "a == b" for 2^LOGW-bit operands as a balanced tree
 * (depth LOGW + 1 instead of one carry stage per bit).
 */
module p3_cmp #(
    parameter LOGW = 5
) (
    input  wire [(1<<LOGW)-1:0] a,
    input  wire [(1<<LOGW)-1:0] b,
    output wire                 ltu,
    output wire                 eq
);
  localparam W = 1 << LOGW;
  // node k of level l covers bits [k*2^l +: 2^l]; level 0 nodes are single bits
  wire [2*W-2:0] l, e;
  genvar i;
  generate
    for (i = 0; i < W; i = i + 1) begin : g_leaf
      assign l[i] = ~a[i] & b[i];
      assign e[i] = ~(a[i] ^ b[i]);
    end
    // internal nodes: node W + j combines nodes 2j (low half) and 2j+1 (high half)
    for (i = 0; i < W - 1; i = i + 1) begin : g_node
      assign l[W + i] = l[2*i + 1] | (e[2*i + 1] & l[2*i]);
      assign e[W + i] = e[2*i + 1] & e[2*i];
    end
  endgenerate
  assign ltu = l[2*W - 2];
  assign eq  = e[2*W - 2];
endmodule
