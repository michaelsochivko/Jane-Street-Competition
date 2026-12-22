/*
 * kairos_lane.v - one Kairos lane (prototype P4): a PIO-compatible state
 * machine plus the Kairos extensions (line coder, timeouts, extended
 * conditions, ADD/SUB in every lane; CRC, Manchester decoder, edge
 * timestamps, timed-write slot and masked match where the parameters say
 * so), fetching from a private synchronous-read program store. The FIFOs
 * are reached by the host and, in one clock, by the RV32E core.
 *
 * Parameters: LH = log2 of the FIFO words per direction (2: 4 + 4 words,
 * 1: 2 + 2 words); HAS_* = 0 removes a unit: its registers keep their
 * reset values for ever and writes to them are ignored.
 *
 * Behaviour is specified by sw/kairos/model.py (classes Lane and Exec) and
 * checked against it cycle by cycle in test/diff/test_diff.py.
 *
 * Fetch: `ir` is the output register of the lane's program store. The lane
 * presents the NEXT program counter on `pm_addr` every cycle, so `ir` always
 * holds the instruction at `pc` (except in a cycle flagged `fetch_busy`, in
 * which the lane holds).
 */
`default_nettype none

module kairos_lane #(
    parameter [1:0] LANE = 2'd0,
    parameter       LH = 1,          // FIFO: 2^LH words each way (2^(LH+1) when joined)
    parameter       HAS_CRC = 1,     // CRC, POLY, CRCCFG, CHECK
    parameter       HAS_EDGE = 1,    // edge unit and its time stamp
    parameter       HAS_SLOT = 1,    // timed-write slot and ALARM
    parameter       HAS_MANRX = 1,   // Manchester decoder
    parameter       HAS_MATCH = 1,   // MASK and MATCH
    parameter       HAS_ADOPT = 0    // shadow monitor: 1-bit OUT to an adopted pin takes its bit from the wire
) (
    input  wire        clk,
    input  wire        rst_n,        // asynchronous, released synchronously
    input  wire        en,
    input  wire        step,
    input  wire        restart,
    input  wire        divrestart,
    input  wire        bp_skip_set,
    input  wire        fetch_busy,   // `ir` is not valid this cycle: hold
    input  wire [31:0] ir,           // program store output: the word at `pc`
    output wire [7:0]  pm_addr,      // next program counter
    input  wire [31:0] pins,         // {virtual pins, synchronised pads}
    input  wire [31:0] n3_bus,       // the same, sampled half a cycle earlier
    input  wire [7:0]  irq,
    input  wire [31:0] time_now,
    input  wire        bus_we,
    input  wire        bus_rack,
    input  wire [4:0]  bus_off,
    input  wire [31:0] bus_wdata,
    output reg  [31:0] bus_rdata,
    output wire [31:0] out_m,
    output wire [31:0] out_v,
    output wire [31:0] out_h,
    output wire [7:0]  oe_m,
    output wire [7:0]  oe_v,
    output wire [7:0]  oe_h,
    output wire [7:0]  irq_set,
    output wire [7:0]  irq_clr,
    output wire        halt,
    output wire        ev_txstall,
    output wire        ev_rxstall,
    output wire        ev_txover,
    output wire        ev_rxunder,
    output wire [3:0]  tx_level,
    output wire [3:0]  rx_level,
    output wire        tx_full,
    output wire        rx_full,
    // FIFO access of the core (one clock each)
    input  wire        c_push,       // the core writes c_wdata to the TX FIFO
    input  wire [31:0] c_wdata,
    input  wire        c_pop,        // the core takes the head of the RX FIFO
    output wire [31:0] rx_head_o,
    output wire        rx_valid,     // RX FIFO not empty
    output wire        tx_afull,     // TX FIFO has exactly one free word
    output wire        tx_empty,
    input  wire        shfail,       // shadow monitor: sticky first-mismatch flag (a register in the core)
    input  wire [15:0] adopt_m,      // shadow monitor: pins whose OUT data bit is taken from the wire
    output wire [7:0]  pc_o          // current program counter (for the shadow monitor's record)
);

  localparam H = 1 << LH;            // FIFO words per direction

  // ------------------------------------------------------------------ helpers
  function [31:0] rotr32;  // 5-stage barrel rotator
    input [31:0] v;
    input [4:0] n;
    reg [31:0] t;
    begin
      t = n[0] ? {v[0], v[31:1]} : v;
      t = n[1] ? {t[1:0], t[31:2]} : t;
      t = n[2] ? {t[3:0], t[31:4]} : t;
      t = n[3] ? {t[7:0], t[31:8]} : t;
      t = n[4] ? {t[15:0], t[31:16]} : t;
      rotr32 = t;
    end
  endfunction

  function [31:0] rotl32;
    input [31:0] v;
    input [4:0] n;
    reg [31:0] t;
    begin
      t = n[0] ? {v[30:0], v[31]} : v;
      t = n[1] ? {t[29:0], t[31:30]} : t;
      t = n[2] ? {t[27:0], t[31:28]} : t;
      t = n[3] ? {t[23:0], t[31:24]} : t;
      t = n[4] ? {t[15:0], t[31:16]} : t;
      rotl32 = t;
    end
  endfunction

  function [31:0] nmask;  // n ones (n = 0..32)
    input [5:0] n;
    begin
      nmask = n[5] ? 32'hFFFF_FFFF : ~(32'hFFFF_FFFF << n[4:0]);
    end
  endfunction

  function [31:0] rev32;
    input [31:0] v;
    integer k;
    begin
      for (k = 0; k < 32; k = k + 1) rev32[k] = v[31-k];
    end
  endfunction

  // ------------------------------------------------------------------ registers
  reg [31:8]  clkdiv;
  // configuration fields (only the bits that have an effect are stored)
  reg         side_en, side_pindir;
  reg [4:0]   jmp_pin;
  reg [7:0]   wrap_top, wrap_bottom;
  reg [1:0]   status_sel;
  reg [4:0]   status_n;
  reg [31:16] shiftctrl;
  reg [2:0]   sscount;
  reg [4:0]   in_base, ss_base, set_base, out_base;
  reg [23:0]  outmask_r, setmask_r, ssmask_r;   // pins 0-15 and 24-31
  reg [7:0]   tmo_vector, break_addr;
  reg         break_en, ddr_en, pc5;
  reg [4:0]   edge_pin;
  reg [1:0]   edge_mode;
  reg [31:0]  crc, poly, check, mask_r, match_r, alarm;
  reg [6:0]   crccfg;
  reg [15:0]  tmo;
  reg [14:0]  coder;
  reg [2:0]   run_cfg;
  reg         stuff_mode, man_pol, man_rx_en;
  reg [7:0]   man_period;

  reg [7:0]   pc;
  reg [31:0]  x, y, isr, osr;
  reg [5:0]   isc, osc;
  reg [4:0]   delay;
  reg         exec_pending;
  reg [28:0]  exec_instr;
  reg         stalled, irq_waiting, tmo_active;
  reg [15:0]  tmo_cnt;
  reg [7:0]   epc;
  reg         f_tmo, f_stuff, f_bp, f_late, f_edge, f_manovf;
  reg         edge_pol, edge_prev;
  reg [31:0]  edge_ts;
  reg         bp_skip;
  reg [16:0]  div_ctr;
  reg [7:0]   div_frac;
  reg         slot_valid, slot_dir, slot_set;
  reg [23:0]  slot_val;
  reg [7:0]   man_t;
  reg         man_prev, man_lock;
  reg [1:0]   man_cnt;
  reg         man_b0, man_b1;

  reg [32*H-1:0] fifo_l, fifo_h;     // 2H words; TX uses the low half, RX the high half
                                     // (or both halves when joined)
  reg [LH:0]  tx_rp, tx_wp, rx_rp, rx_wp;
  reg [3:0]   tx_cnt, rx_cnt;
  integer     kq;                    // loop index of the clocked block only

  // ------------------------------------------------------------------ config fields
  wire       tx8 = shiftctrl[30] && !shiftctrl[31];
  wire       rx8 = shiftctrl[31] && !shiftctrl[30];
  wire [3:0] txcap = tx8 ? (2 * H) : rx8 ? 4'd0 : H;
  wire [3:0] rxcap = rx8 ? (2 * H) : tx8 ? 4'd0 : H;
  wire [5:0] pull_thresh = (shiftctrl[29:25] == 5'd0) ? 6'd32 : {1'b0, shiftctrl[29:25]};
  wire [5:0] push_thresh = (shiftctrl[24:20] == 5'd0) ? 6'd32 : {1'b0, shiftctrl[24:20]};
  wire       out_right = shiftctrl[19];
  wire       in_right  = shiftctrl[18];
  wire       autopull  = shiftctrl[17];
  wire       autopush  = shiftctrl[16];

  wire [31:0] outmask = {outmask_r[23:16], 8'd0, outmask_r[15:0]};
  wire [31:0] setmask = {setmask_r[23:16], 8'd0, setmask_r[15:0]};
  wire [31:0] ssmask  = {ssmask_r[23:16], 8'd0, ssmask_r[15:0]};

  wire [3:0] run_len = (run_cfg == 3'd0) ? 4'd8 : {1'b0, run_cfg};

  wire [31:0] crc_mask = rev32(nmask({1'b0, crccfg[4:0]} + 6'd1));
  wire [31:0] crc_x    = crc ^ (crccfg[6] ? crc_mask : 32'd0);
  wire [31:0] crc_out  = crccfg[5] ? rev32(crc_x) : crc_x;
  wire [7:0]  flags    = {~man_lock, slot_valid, f_late, edge_pol, f_edge, f_bp, f_stuff, f_tmo};

  // index of a word: bit LH = half (0 low, 1 high), bits LH-1:0 = word in the half
  wire [LH:0] one_half   = {1'b0, {LH{1'b1}}};
  wire [LH:0] tx_ri      = tx8 ? tx_rp : (tx_rp & one_half);
  wire [LH:0] rx_ri      = rx8 ? rx_rp : ({1'b1, {LH{1'b0}}} | (rx_rp & one_half));
  // Two read multiplexers, one per half of the storage. Unjoined, TX reads
  // the low half and RX the high half; a joined FIFO reads both.
  wire [LH-1:0] lo_sel   = rx8 ? rx_ri[LH-1:0] : tx_ri[LH-1:0];
  wire [LH-1:0] hi_sel   = tx8 ? tx_ri[LH-1:0] : rx_ri[LH-1:0];
  wire [31:0] fifo_lo    = fifo_l[{lo_sel, 5'd0} +: 32];
  wire [31:0] fifo_hi    = fifo_h[{hi_sel, 5'd0} +: 32];
  wire [31:0] tx_head    = (tx8 && tx_ri[LH]) ? fifo_hi : fifo_lo;
  wire [31:0] rx_head    = (rx8 && !rx_ri[LH]) ? fifo_lo : fifo_hi;
  wire        tx_empty_w = (tx_cnt == 4'd0);
  wire        rx_full_w  = (rx_cnt >= rxcap);
  wire        tx_room    = (tx_cnt < txcap);

  assign tx_level  = tx_cnt;
  assign rx_level  = rx_cnt;
  assign tx_full   = !tx_room;
  assign rx_full   = rx_full_w;
  assign rx_head_o = rx_head;
  assign rx_valid  = (rx_cnt != 4'd0);
  assign tx_afull  = (tx_cnt + 4'd1 == txcap);
  assign tx_empty  = tx_empty_w;

  // ------------------------------------------------------------------ clock divider
  wire [8:0]  frac_sum = {1'b0, div_frac} + {1'b0, clkdiv[15:8]};
  wire [16:0] int_div  = (clkdiv[31:16] == 16'd0) ? 17'h10000 : {1'b0, clkdiv[31:16]};
  wire        live     = !fetch_busy;
  wire        div_tick = en && live && (div_ctr == 17'd0);
  wire        half     = div_tick && ddr_en && div_frac[7];
  wire        run      = live && (div_tick || step || (!en && exec_pending));
  wire        man2     = run && coder[13];
  wire [14:0] coder_c  = man2 ? (coder & 15'h5FFF) : coder;

  // ------------------------------------------------------------------ decode
  wire [28:0] instr = exec_pending ? exec_instr : ir[28:0];
  wire        C2    = instr[28];          // JMP/WAIT: second condition table (1 = shfail)
  wire        F3    = instr[27];          // MOV: second destination table
  wire [2:0]  Fj    = instr[26:24];       // JMP: target bits 7:5
  wire [7:0]  E     = instr[23:16];
  wire [2:0]  op    = instr[15:13];
  wire [4:0]  ds    = instr[12:8];
  wire [7:0]  arg   = instr[7:0];
  wire [2:0]  dest  = arg[7:5];
  wire        eT    = E[7];
  wire        eAT   = E[6];
  wire        inv   = E[5];
  wire [4:0]  code  = E[4:0];
  wire        eC = E[5], eN = E[4], eS = E[3], eM = E[2];

  wire is_jmp  = (op == 3'd0);
  wire is_wait = (op == 3'd1);
  wire is_in   = (op == 3'd2);
  wire is_out  = (op == 3'd3);
  wire is_pp   = (op == 3'd4);
  wire is_mov  = (op == 3'd5);
  wire is_set  = (op == 3'd7);

  wire [5:0]  nbits = (arg[4:0] == 5'd0) ? 6'd32 : {1'b0, arg[4:0]};
  wire        one   = (arg[4:0] == 5'd1);
  wire [31:0] nm    = nmask(nbits);            // n ones
  wire [31:0] nm_c  = ~rev32(nm);              // 32-n ones

  // side-set / delay split
  wire [4:0]  ssf    = ds >> (3'd5 - sscount);
  wire [4:0]  dly    = ds & ((sscount == 3'd0) ? 5'h1F : ((5'd1 << (3'd5 - sscount)) - 5'd1));
  wire [2:0]  nss    = side_en ? (sscount - 3'd1) : sscount;
  wire        ss_on  = (sscount != 3'd0) && (!side_en || ssf[sscount - 3'd1]) && (nss != 3'd0);
  wire [4:0]  ss_val = ssf & ((5'd1 << nss) - 5'd1);
  wire [31:0] ss_v32 = rotl32({27'd0, ss_val}, ss_base);

  // ------------------------------------------------------------------ time comparator
  // One subtraction serves the ALARM condition and the timed-write slot.
  // dt = TIME - ALARM. The slot fires when TIME + 2 - (ALARM & ~1) >= 0 as a
  // signed number, that is when dt >= -2 - ALARM[0] (and dt + 2 + ALARM[0]
  // has not overflowed). TIME is even, so dt[0] == ALARM[0].
  wire [31:0] dt        = time_now - alarm;
  wire        dt_edge   = (&dt[30:2]) && (dt[1] || alarm[0]);
  wire        slot_fire = slot_valid && (dt[31] == dt_edge);
  wire        eATs      = eAT && (HAS_SLOT != 0);      // without the slot `at` is ignored
  wire        slot_now  = dt[31] && (&dt[30:2]) && (dt[1] != alarm[0]);   // exactly on time
  wire        slot_late = slot_fire && !slot_now;

  // ------------------------------------------------------------------ sources
  wire [31:0] rotA, rotB;                      // forward declarations (assigned below)
  wire [31:0] pins_in = rotr32(pins, in_base);
  wire [2:0]  src_sel = is_in ? dest : arg[2:0];

  reg [31:0] ext_v, status_v, src_v;
  always @(*) begin
    case (E[2:0])
      3'd0: ext_v = crc_out;
      3'd1: ext_v = time_now;
      3'd2: ext_v = edge_ts;
      3'd3: ext_v = check;
      3'd4: ext_v = mask_r;
      3'd5: ext_v = match_r;
      3'd6: ext_v = alarm;
      default: ext_v = {24'd0, flags};
    endcase
    case (status_sel)
      2'd0: status_v = {32{({1'b0, tx_cnt} < status_n)}};
      2'd1: status_v = {32{({1'b0, rx_cnt} < status_n)}};
      default: status_v = {32{irq[status_n[2:0]]}};
    endcase
    case (src_sel)
      3'd0: src_v = pins_in;
      3'd1: src_v = x;
      3'd2: src_v = y;
      3'd3: src_v = 32'd0;
      3'd4: src_v = is_in ? time_now : ext_v;
      3'd5: src_v = is_in ? edge_ts : status_v;
      3'd6: src_v = isr;
      default: src_v = osr;
    endcase
  end
  wire [31:0] mov_val = (arg[4:3] == 2'd1) ? ~src_v : (arg[4:3] == 2'd2) ? rev32(src_v) : src_v;

  // ------------------------------------------------------------------ OUT datapath
  wire        refill    = autopull && (osc >= pull_thresh);
  wire [31:0] osr_w     = refill ? tx_head : osr;
  wire [5:0]  osc_w     = refill ? 6'd0 : osc;
  wire [31:0] out_data  = nbits[5] ? osr_w : ((out_right ? osr_w : rotA) & nm);
  wire [31:0] osr_sh    = nbits[5] ? 32'd0 : out_right ? (rotA & nm_c) : (rotA & ~nm);
  wire [6:0]  osc_sum   = {1'b0, osc_w} + {1'b0, nbits};
  wire [5:0]  osc_sh    = (osc_sum > 7'd32) ? 6'd32 : osc_sum[5:0];
  wire        out_stuff = one && eS && (coder_c[7:4] >= run_len);
  // Shadow adoption: a 1-bit OUT to the pins (without the `noadopt` flag, E[1]) whose pin is in
  // ADOPT takes its data bit from the wire (pins = synchronised pad) instead of the OSR.
  wire        adopt_now = (HAS_ADOPT != 0) && is_out && (dest == 3'd0) && one && !E[1] &&
                          (out_base[4:3] == 2'b01) && adopt_m[{1'b1, out_base[2:0]}];   // V1: pins 8-15 only
  wire        adopt_bit = pins[{2'b01, out_base[2:0]}];
  wire        data_bit  = adopt_now ? adopt_bit : out_data[0];
  wire        out_bit   = out_stuff ? (stuff_mode & ~coder_c[2]) : data_bit;
  wire        out_coded = one && (eC || eN || eS || eM);
  wire        man_first = out_bit ^ 1'b1 ^ man_pol;
  wire        nrzi_lvl  = coder_c[0] ^ ~out_bit;
  wire        out_line  = eM ? man_first : eN ? nrzi_lvl : out_bit;
  wire [31:0] out_value = out_coded ? {30'd0, ~out_line, out_line} : {out_data[31:1], data_bit};
  wire [4:0]  out_run_n = stuff_mode ? ((out_bit == coder_c[2]) ? {1'b0, coder_c[7:4]} + 5'd1 : 5'd1)
                                     : (out_bit ? {1'b0, coder_c[7:4]} + 5'd1 : 5'd0);

  // ------------------------------------------------------------------ IN datapath
  wire        in_b0    = (one && eM) ? man_b0 : src_v[0];
  wire        in_bit   = (one && eN) ? (in_b0 == coder_c[1]) : in_b0;
  wire        in_coded = one && (eC || eN || eS || eM);
  wire        in_stuff = one && eS && (coder_c[11:8] >= run_len);
  wire [31:0] v_m      = {src_v[31:1], in_bit} & nm;
  wire        rot_right = is_in ? in_right : out_right;
  assign      rotA     = rotr32(is_in ? isr : osr_w, rot_right ? nbits[4:0] : (5'd0 - nbits[4:0]));
  wire [31:0] isr_sh   = nbits[5] ? v_m :
                         in_right ? ((rotA & nm_c) | rotB) : ((rotA & ~nm) | v_m);
  wire [6:0]  isc_sum  = {1'b0, isc} + {1'b0, nbits};
  wire [5:0]  nisc     = (isc_sum > 7'd32) ? 6'd32 : isc_sum[5:0];
  wire        in_push  = autopush && (nisc >= push_thresh);
  wire [4:0]  in_run_n = stuff_mode ? ((in_bit == coder_c[3]) ? {1'b0, coder_c[11:8]} + 5'd1 : 5'd1)
                                    : (in_bit ? {1'b0, coder_c[11:8]} + 5'd1 : 5'd0);

  // ------------------------------------------------------------------ CRC step
  wire        crc_bit  = is_in ? in_bit : out_bit;
  wire [31:0] crc_step = ({crc[30:0], 1'b0} ^ ((crc[31] ^ crc_bit) ? poly : 32'd0)) & crc_mask;

  // ------------------------------------------------------------------ shared write value
  // OUT -> coded/shifted data; SET -> 5-bit immediate; MOV -> moved value.
  // The pin masks are registers (OUTMASK, SETMASK, SSMASK) written by the host.
  wire [31:0] wr_val  = is_set ? {27'd0, arg[4:0]} : is_out ? out_value : mov_val;
  wire [31:0] wmask   = is_set ? setmask : outmask;
  assign      rotB    = rotl32(is_in ? v_m : wr_val,
                               is_in ? (5'd0 - nbits[4:0]) : is_set ? set_base : out_base);
  wire [31:0] wval    = rotB & wmask;

  // ------------------------------------------------------------------ X / Y adder (shared)
  wire        alu_mov = is_mov && !F3 && (arg[2:0] != 3'd4) && (E[5:3] == 3'd0) &&
                        (E[2:0] == 3'd1 || E[2:0] == 3'd2) && (dest == 3'd1 || dest == 3'd2);
  wire        sub_op  = (is_set && E[5] && E[4]) || (alu_mov && E[2:0] == 3'd2);
  // ADD/SUB operand: X, Y, ISR or OSR as it is (source bits 2 and 0), so the
  // adder does not sit behind the wide source multiplexer.
  wire [31:0] alu_b   = arg[2] ? (arg[0] ? osr : isr) : (arg[0] ? x : y);
  wire [31:0] add_b   = is_jmp ? 32'hFFFF_FFFF : is_set ? {27'd0, arg[4:0]} : alu_b;
  wire [31:0] add_bx  = sub_op ? ~add_b : add_b;
  wire        add_y   = is_jmp ? (dest == 3'd4) : (dest == 3'd2);
  wire [31:0] xy_sum  = (add_y ? y : x) + add_bx + {31'd0, sub_op};

  // ------------------------------------------------------------------ edge unit
  wire e_mid = n3_bus[edge_pin];
  wire e_cur = pins[edge_pin];
  wire e2 = (edge_mode != 2'd0) && (e_mid != e_cur) &&
            (edge_mode == 2'd3 || (edge_mode == 2'd1 && e_cur) || (edge_mode == 2'd2 && !e_cur));
  wire e1 = (edge_mode != 2'd0) && (edge_prev != e_mid) &&
            (edge_mode == 2'd3 || (edge_mode == 2'd1 && e_mid) || (edge_mode == 2'd2 && !e_mid));
  wire [31:0] edge_ts_n = time_now - {30'd0, 1'b1, ~e2};  // T-2 (rising sample) or T-3

  // ------------------------------------------------------------------ conditions
  reg cond_v;
  always @(*) begin
    case (code)
      5'd1:  cond_v = (x == y);
      5'd2:  cond_v = (x < y);
      5'd3:  cond_v = ((isr & mask_r) == match_r);
      5'd4:  cond_v = (crc == check);
      5'd5:  cond_v = out_right ? osr[0] : osr[31];
      5'd6:  cond_v = tx_empty_w;
      5'd7:  cond_v = rx_full_w;
      5'd8:  cond_v = (isc >= push_thresh);
      5'd9:  cond_v = (coder_c[7:4] >= run_len) | (coder_c[11:8] >= run_len);
      5'd10: cond_v = !dt[31];
      5'd11: cond_v = f_tmo;
      5'd12: cond_v = f_stuff;
      5'd13: cond_v = (coder[12] != pins_in[0]);
      5'd14: cond_v = !man_lock;
      5'd15: cond_v = f_edge;
      default: cond_v = code[4] && (code[3] ? pins_in[{2'b00, code[2:0]}] : irq[code[2:0]]);
    endcase
  end
  // second condition table (word bit 28): code 1 = shfail (registered flag), others false
  wire       cond_f   = C2 ? ((code == 5'd1) && shfail) : cond_v;
  wire [2:0] clr_req  = {3{!C2}} & {code == 5'd15 && f_edge, code == 5'd12 && f_stuff, code == 5'd11 && f_tmo};
  wire [4:0] gpio_idx = (is_wait && arg[6:5] == 2'd0) ? arg[4:0] :
                        is_wait ? (jmp_pin + {3'd0, arg[1:0]}) : jmp_pin;
  wire       gpio_bit = pins[gpio_idx];
  wire [2:0] irq_idx  = (arg[4:3] == 2'b10) ? {arg[2], arg[1:0] + LANE} : arg[2:0];
  wire [7:0] irq_bit  = 8'd1 << irq_idx;

  // ------------------------------------------------------------------ execute: control only
  reg        stall, jump_en, jump_val, exec_new, pw_en, pw_dir;
  reg        x_we, y_we, xy_sum_sel;
  reg        isr_we, osr_we, crc_we, coder_we;
  reg [1:0]  isr_sel;   // 0: zero, 1: shifted, 2: write value
  reg [1:0]  isc_sel;   // 0: zero, 1: nisc, 2: nbits
  reg [1:0]  osr_sel;   // 0: shifted, 1: FIFO head, 2: X, 3: write value
  reg        osc_zero;
  reg        crc_mov;
  reg [14:0] coder_n;
  reg        check_we, mask_we, match_we, tmo_we, alarm_we;
  reg        push_en, pop_en, man_pop, stuff_set, irqw_clear, irqw_start;
  reg        txstall_ev, rxstall_ev, slot_load;
  reg [7:0]  iset, iclr, iset_stall;
  reg [2:0]  clr_flags;
  reg        t;

  always @(*) begin
    stall = 1'b0; jump_en = 1'b0; jump_val = 1'b0; exec_new = 1'b0; pw_en = 1'b0; pw_dir = 1'b0;
    x_we = 1'b0; y_we = 1'b0; xy_sum_sel = 1'b0;
    isr_we = 1'b0; osr_we = 1'b0; crc_we = 1'b0; coder_we = 1'b0;
    isr_sel = 2'd0; isc_sel = 2'd0; osr_sel = 2'd0; osc_zero = 1'b0; crc_mov = 1'b0;
    coder_n = coder_c;
    check_we = 1'b0; mask_we = 1'b0; match_we = 1'b0; tmo_we = 1'b0; alarm_we = 1'b0;
    push_en = 1'b0; pop_en = 1'b0; man_pop = 1'b0; stuff_set = 1'b0;
    irqw_clear = 1'b0; irqw_start = 1'b0; txstall_ev = 1'b0; rxstall_ev = 1'b0; slot_load = 1'b0;
    iset = 8'd0; iclr = 8'd0; iset_stall = 8'd0; clr_flags = 3'd0; t = 1'b0;

    case (op)
      3'd0: begin  // JMP
        if (code == 5'd0) begin
          case (dest)
            3'd0: t = 1'b1;
            3'd1: t = (x == 32'd0);
            3'd2: begin t = (x != 32'd0); x_we = 1'b1; xy_sum_sel = 1'b1; end
            3'd3: t = (y == 32'd0);
            3'd4: begin t = (y != 32'd0); y_we = 1'b1; xy_sum_sel = 1'b1; end
            3'd5: t = (x != y);
            3'd6: t = gpio_bit;
            default: t = (osc < pull_thresh);
          endcase
        end else begin
          t = cond_f;
          clr_flags = clr_req;
        end
        jump_en = t ^ inv;
      end

      3'd1: begin  // WAIT
        if (code != 5'd0) begin
          stall = !(cond_f ^ inv);
          clr_flags = clr_req;
        end else begin
          case (arg[6:5])
            2'd1: stall = (pins_in[arg[4:0]] != arg[7]);
            2'd2: begin
              stall = (irq[irq_idx] != arg[7]);
              if (arg[7]) iclr = irq_bit;
            end
            default: stall = (gpio_bit != arg[7]);
          endcase
        end
      end

      3'd2: begin  // IN
        if (one && eM && man_cnt == 2'd0) begin
          stall = 1'b1;
        end else if (in_stuff) begin
          if (in_bit != (stuff_mode & ~coder_c[3])) stuff_set = 1'b1;
          if (eN) coder_n[1] = in_b0;
          coder_n[11:8] = {3'd0, stuff_mode};
          coder_n[3] = in_bit;
          coder_we = 1'b1;
          man_pop = eM;
        end else if (in_push && rx_full_w) begin
          stall = 1'b1;
          rxstall_ev = 1'b1;
        end else begin
          if (one && eN) coder_n[1] = in_b0;
          if (one && eS) begin
            coder_n[11:8] = in_run_n[4] ? 4'd15 : in_run_n[3:0];
            coder_n[3] = in_bit;
          end
          coder_we = in_coded;
          crc_we = in_coded && eC;
          man_pop = one && eM;
          isr_we = 1'b1;
          push_en = in_push;
          isr_sel = in_push ? 2'd0 : 2'd1;
          isc_sel = in_push ? 2'd0 : 2'd1;
        end
      end

      3'd3: begin  // OUT
        if (!out_stuff && refill && tx_empty_w) begin
          stall = 1'b1;
          txstall_ev = 1'b1;
        end else begin
          if (out_stuff) begin
            coder_n[7:4] = {3'd0, stuff_mode};
            coder_n[2] = out_bit;
          end else begin
            osr_we = 1'b1;
            osr_sel = 2'd0;
            pop_en = refill;
            if (one && eS) begin
              coder_n[7:4] = out_run_n[4] ? 4'd15 : out_run_n[3:0];
              coder_n[2] = out_bit;
            end
            crc_we = out_coded && eC;
          end
          if (out_coded) begin
            if (eM) begin
              coder_n[13] = 1'b1;
              coder_n[14] = ~man_first;
            end else if (eN) begin
              coder_n[0] = nrzi_lvl;
            end
            coder_n[12] = out_line;
          end
          coder_we = out_coded;
          case (dest)
            3'd0: pw_en = 1'b1;
            3'd1: x_we = 1'b1;
            3'd2: y_we = 1'b1;
            3'd4: begin pw_en = 1'b1; pw_dir = 1'b1; end
            3'd5: begin jump_en = 1'b1; jump_val = 1'b1; end
            3'd6: begin isr_we = 1'b1; isr_sel = 2'd2; isc_sel = 2'd2; end
            3'd7: exec_new = 1'b1;
            default: ;
          endcase
        end
      end

      3'd4: begin  // PUSH / PULL
        if (arg[4:0] == 5'd0) begin
          if (arg[7]) begin
            // RP2040: with autopull on, PULL is a no-op while the OSR is full.
            if (!(arg[6] && osc < pull_thresh) && !(autopull && osc == 6'd0)) begin
              if (tx_empty_w && arg[5]) begin
                stall = 1'b1;
                txstall_ev = 1'b1;
              end else begin
                osr_we = 1'b1;
                osr_sel = tx_empty_w ? 2'd2 : 2'd1;
                osc_zero = 1'b1;
                pop_en = !tx_empty_w;
              end
            end
          end else begin
            if (!(arg[6] && isc < push_thresh)) begin
              if (rx_full_w && arg[5]) begin
                stall = 1'b1;
                rxstall_ev = 1'b1;
              end else begin
                isr_we = 1'b1;
                push_en = !rx_full_w;
              end
            end
          end
        end
      end

      3'd5: begin  // MOV
        if (F3) begin
          // second destination table: empty in this chip, the instruction does nothing
        end else if (E[5:3] != 3'd0) begin
          case (E[5:3])
            3'd1: begin crc_we = 1'b1; crc_mov = 1'b1; end
            3'd2: check_we = 1'b1;
            3'd3: mask_we = 1'b1;
            3'd4: match_we = 1'b1;
            3'd5: tmo_we = 1'b1;
            3'd6: begin alarm_we = 1'b1; stall = slot_valid; end
            default: begin coder_n = mov_val[14:0]; coder_we = 1'b1; end
          endcase
        end else if (alu_mov) begin
          if (dest == 3'd1) begin x_we = 1'b1; xy_sum_sel = 1'b1; end
          else begin y_we = 1'b1; xy_sum_sel = 1'b1; end
        end else begin
          case (dest)
            3'd0: pw_en = 1'b1;
            3'd1: x_we = 1'b1;
            3'd2: y_we = 1'b1;
            3'd3: begin pw_en = 1'b1; pw_dir = 1'b1; end
            3'd4: exec_new = 1'b1;
            3'd5: begin jump_en = 1'b1; jump_val = 1'b1; end
            3'd6: begin isr_we = 1'b1; isr_sel = 2'd2; isc_sel = 2'd0; end
            default: begin osr_we = 1'b1; osr_sel = 2'd3; osc_zero = 1'b1; end
          endcase
        end
      end

      3'd6: begin  // IRQ
        if (arg[6]) begin
          iclr = irq_bit;
        end else if (arg[5]) begin
          if (!irq_waiting) begin
            iset_stall = irq_bit;
            irqw_start = 1'b1;
            stall = 1'b1;
          end else if (irq[irq_idx]) begin
            stall = 1'b1;
          end else begin
            irqw_clear = 1'b1;
          end
        end else begin
          iset = irq_bit;
        end
      end

      default: begin  // SET
        if (E[5]) begin
          if (dest == 3'd1) begin x_we = 1'b1; xy_sum_sel = 1'b1; end
          if (dest == 3'd2) begin y_we = 1'b1; xy_sum_sel = 1'b1; end
        end else begin
          case (dest)
            3'd0: pw_en = 1'b1;
            3'd1: x_we = 1'b1;
            3'd2: y_we = 1'b1;
            3'd4: begin pw_en = 1'b1; pw_dir = 1'b1; end
            default: ;
          endcase
        end
      end
    endcase

    if (pw_en && eATs) begin
      if (slot_valid) stall = 1'b1;
      else slot_load = 1'b1;
    end
  end

  // ------------------------------------------------------------------ tick control
  wire in_delay  = (delay != 5'd0);
  wire bp_hit    = !in_delay && !exec_pending && break_en && (pc == break_addr) && !bp_skip && !step;
  wire issue     = run && !in_delay && !bp_hit;
  wire commit    = issue && !stall;
  wire stalling  = issue && stall;
  wire tmo_arm   = stalling && !is_jmp && !is_set && eT;
  wire [15:0] tmo_cnt_n = tmo_active ? (tmo_cnt - 16'd1) : tmo;
  wire tmo_fire  = tmo_arm && (tmo_cnt_n == 16'd0);
  // RP2040 autopull: ticks that do not execute OUT, PULL or MOV OSR refill an
  // empty OSR from the TX FIFO in the background.
  wire touches_osr = is_out || (is_pp && arg[7]) || (is_mov && !F3 && E[5:3] == 3'd0 && dest == 3'd7);
  wire bg_refill   = run && !bp_hit && !(issue && touches_osr) && autopull &&
                     (osc >= pull_thresh) && !tx_empty_w;

  assign halt = run && bp_hit;

  // ------------------------------------------------------------------ datapath next values
  wire [31:0] x_d   = xy_sum_sel ? xy_sum : wr_val;
  wire [31:0] isr_d = (isr_sel == 2'd1) ? isr_sh : (isr_sel == 2'd2) ? wr_val : 32'd0;
  wire [5:0]  isc_d = (isc_sel == 2'd1) ? nisc : (isc_sel == 2'd2) ? nbits : 6'd0;
  wire [31:0] osr_d = (osr_sel == 2'd0) ? osr_sh : (osr_sel == 2'd1) ? tx_head :
                      (osr_sel == 2'd2) ? x : mov_val;
  wire [5:0]  osc_d = osc_zero ? 6'd0 : osc_sh;
  wire [31:0] crc_d = crc_mov ? (mov_val & crc_mask) : crc_step;
  wire [31:0] push_d = is_in ? isr_sh : isr;
  wire [7:0]  jump_addr = jump_val ? wr_val[7:0] : {Fj, arg[4:0]};
  wire [14:0] coder_tick = (commit && coder_we) ? coder_n : coder_c;
  wire [14:0] coder_next = restart ? (coder_tick & 15'h5FFF) : coder_tick;

  // ------------------------------------------------------------------ program counter and fetch
  wire        hw = bus_we;
  wire [7:0]  pc_inc = pc5 ? {pc[7:5], pc[4:0] + 5'd1} : (pc + 8'd1);
  wire [7:0]  pc_seq = (pc == wrap_top) ? wrap_bottom : pc_inc;
  // The next PC is built so that `stall`, the latest signal, only steers the
  // last multiplexers: one candidate for "the instruction stalls" (the timeout
  // vector if this stalled tick uses the timeout up) and one for "it commits".
  wire        tmo_ok   = !is_jmp && !is_set && eT && (tmo_cnt_n == 16'd0);
  wire [7:0]  pc_stall = tmo_ok ? tmo_vector : pc;
  wire [7:0]  pc_go    = jump_en ? jump_addr : exec_pending ? pc : pc_seq;
  wire [7:0]  pc_n     = (hw && bus_off == 5'h05) ? bus_wdata[7:0] :
                         !issue ? pc : stall ? pc_stall : pc_go;
  assign pm_addr = pc_n;
  assign pc_o    = pc;

  // ------------------------------------------------------------------ pin effects
  // priority inside the lane: slot < Manchester half < instruction < side-set
  wire        imm_w  = commit && pw_en && !eATs;
  wire [31:0] man_m  = man2 ? outmask : 32'd0;
  wire [31:0] man_v  = rotl32({30'd0, ~coder[14], coder[14]}, out_base);
  wire [31:0] ssm    = (issue && ss_on) ? ssmask : 32'd0;
  wire [31:0] v_ss   = side_pindir ? 32'd0 : ssm;
  wire [31:0] d_ss   = side_pindir ? ssm : 32'd0;
  wire [31:0] v_ins  = (imm_w && !pw_dir) ? wmask : 32'd0;
  wire [31:0] d_ins  = (imm_w && pw_dir) ? wmask : 32'd0;
  wire [31:0] smask  = slot_set ? setmask : outmask;
  wire [31:0] sval   = {slot_val[23:16], 8'd0, slot_val[15:0]};
  wire [31:0] v_slot = (slot_fire && !slot_dir) ? smask : 32'd0;
  wire [31:0] d_slot = (slot_fire && slot_dir) ? smask : 32'd0;

  wire [31:0] v_hi = v_ss | v_ins | man_m;
  assign out_m = v_hi | v_slot;
  assign out_v = (v_ss & ss_v32) | (~v_ss & v_ins & wval) | (~v_ss & ~v_ins & man_m & man_v) |
                 (~v_hi & v_slot & sval);
  assign out_h = (v_hi & {32{half}}) | (~v_hi & v_slot & {32{alarm[0]}});

  wire [31:0] d_hi  = d_ss | d_ins;
  wire [31:0] oe_mw = d_hi | d_slot;
  wire [31:0] oe_vw = (d_ss & ss_v32) | (~d_ss & d_ins & wval) | (~d_hi & d_slot & sval);
  wire [31:0] oe_hw = (d_hi & {32{half}}) | (~d_hi & d_slot & {32{alarm[0]}});
  assign oe_m = oe_mw[7:0];
  assign oe_v = oe_vw[7:0];
  assign oe_h = oe_hw[7:0];

  assign irq_set    = (commit ? iset : 8'd0) | ((stalling && !tmo_fire) ? iset_stall : 8'd0);
  assign irq_clr    = commit ? iclr : 8'd0;
  assign ev_txstall = stalling && txstall_ev;
  assign ev_rxstall = stalling && rxstall_ev;

  // ------------------------------------------------------------------ host and core access to the FIFOs
  // A push by the core has priority over a push by the host in the same clock
  // (the host's word is dropped and TXOVER is set). A pop by both pops one word.
  wire host_push  = bus_we && (bus_off == 5'h00);
  wire host_pop   = bus_rack && (bus_off == 5'h01);

  wire tx_push_ok = (c_push || host_push) && tx_room;
  wire rx_pop_ok  = (c_pop || host_pop) && (rx_cnt != 4'd0);
  assign ev_txover  = (host_push && (!tx_room || c_push)) || (c_push && !tx_room);
  assign ev_rxunder = host_pop && (rx_cnt == 4'd0);

  wire lane_pop  = (commit && pop_en) || bg_refill;
  wire lane_push = commit && push_en;

  always @(*) begin
    case (bus_off)
      5'h01: bus_rdata = (rx_cnt == 4'd0) ? 32'd0 : rx_head;
      5'h05: bus_rdata = {16'd0, epc, pc};
      5'h06: bus_rdata = exec_pending ? {3'd0, exec_instr} : ir;
      5'h09: bus_rdata = {2'd0, osc, 2'd0, isc, 4'd0, fetch_busy, 1'b0, f_manovf, slot_valid, edge_pol,
                          f_edge, f_late, exec_pending, f_bp, f_stuff, f_tmo, stalled};
      5'h0A: bus_rdata = x;
      5'h0B: bus_rdata = y;
      5'h0C: bus_rdata = isr;
      5'h0D: bus_rdata = osr;
      5'h0E: bus_rdata = edge_ts;
      5'h10: bus_rdata = crc;
      default: bus_rdata = 32'd0;
    endcase
  end

  // ------------------------------------------------------------------ Manchester decoder
  wire [7:0] man_thr  = man_period - {2'd0, man_period[7:2]};
  wire [8:0] man_idle = {1'b0, man_period} + {2'd0, man_period[7:1]};
  wire       ms0 = n3_bus[in_base];
  wire       ms1 = pins[in_base];
  reg  [7:0] mt;
  reg        mp, ml, movf, mb0, mb1;
  reg  [1:0] mc;
  always @(*) begin
    mt = man_t; mp = man_prev; ml = man_lock; movf = 1'b0;
    mc = man_cnt; mb0 = man_b0; mb1 = man_b1;
    if (commit && man_pop) begin
      mc = man_cnt - 2'd1;
      mb0 = man_b1;
    end
    mt = (mt == 8'hFF) ? 8'hFF : mt + 8'd1;            // falling-edge sample
    if (ms0 != mp && (!ml || mt >= man_thr)) begin
      if (mc == 2'd0) begin mb0 = ms0 ^ man_pol; mc = 2'd1; end
      else if (mc == 2'd1) begin mb1 = ms0 ^ man_pol; mc = 2'd2; end
      else movf = 1'b1;
      mt = 8'd0;
      ml = 1'b1;
    end
    mp = ms0;
    if (ml && {1'b0, mt} > man_idle) ml = 1'b0;
    mt = (mt == 8'hFF) ? 8'hFF : mt + 8'd1;            // rising-edge sample
    if (ms1 != mp && (!ml || mt >= man_thr)) begin
      if (mc == 2'd0) begin mb0 = ms1 ^ man_pol; mc = 2'd1; end
      else if (mc == 2'd1) begin mb1 = ms1 ^ man_pol; mc = 2'd2; end
      else movf = 1'b1;
      mt = 8'd0;
      ml = 1'b1;
    end
    mp = ms1;
    if (ml && {1'b0, mt} > man_idle) ml = 1'b0;
  end

  // ------------------------------------------------------------------ state update
  wire [LH:0] tx_wr_idx = tx8 ? tx_wp : (tx_wp & one_half);
  wire [LH:0] rx_wr_idx = rx8 ? rx_wp : ({1'b1, {LH{1'b0}}} | (rx_wp & one_half));
  wire [31:0] tx_wd = c_push ? c_wdata : bus_wdata;
  wire        tx_lo = tx_push_ok && !tx_wr_idx[LH];
  wire        tx_hi = tx_push_ok && tx_wr_idx[LH];
  wire        rx_lo = lane_push && !rx_wr_idx[LH];
  wire        rx_hi = lane_push && rx_wr_idx[LH];
  wire [31:0] lo_d  = rx_lo ? push_d : tx_wd;
  wire [31:0] hi_d  = tx_hi ? tx_wd : push_d;
  wire [LH-1:0] lo_wi = rx_lo ? rx_wr_idx[LH-1:0] : tx_wr_idx[LH-1:0];
  wire [LH-1:0] hi_wi = tx_hi ? tx_wr_idx[LH-1:0] : rx_wr_idx[LH-1:0];
  wire [H-1:0] lo_we = (tx_lo || rx_lo) ? ({{(H-1){1'b0}}, 1'b1} << lo_wi) : {H{1'b0}};
  wire [H-1:0] hi_we = (tx_hi || rx_hi) ? ({{(H-1){1'b0}}, 1'b1} << hi_wi) : {H{1'b0}};
  wire       join_change = bus_we && (bus_off == 5'h04) && (bus_wdata[31:30] != shiftctrl[31:30]);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      clkdiv <= 24'h000100; shiftctrl <= 16'h000C;
      side_en <= 1'b0; side_pindir <= 1'b0; jmp_pin <= 5'd0; wrap_top <= 8'd31; wrap_bottom <= 8'd0;
      status_sel <= 2'd0; status_n <= 5'd0;
      sscount <= 3'd0; in_base <= 5'd0; ss_base <= 5'd0; set_base <= 5'd0; out_base <= 5'd0;
      outmask_r <= 24'd0; setmask_r <= 24'd0; ssmask_r <= 24'd0;
      tmo_vector <= 8'd0; break_addr <= 8'd0; break_en <= 1'b0; ddr_en <= 1'b0; pc5 <= 1'b0;
      edge_pin <= 5'd0; edge_mode <= 2'd0;
      crc <= 32'd0; poly <= 32'd0; crccfg <= 7'd31; check <= 32'd0;
      mask_r <= 32'hFFFF_FFFF; match_r <= 32'd0; tmo <= 16'd0; alarm <= 32'd0;
      coder <= 15'd0; run_cfg <= 3'd6; stuff_mode <= 1'b0; man_pol <= 1'b0; man_rx_en <= 1'b0;
      man_period <= 8'd0;
      pc <= 8'd0; x <= 32'd0; y <= 32'd0; isr <= 32'd0; osr <= 32'd0; isc <= 6'd0; osc <= 6'd32;
      delay <= 5'd0; exec_pending <= 1'b0; exec_instr <= 29'd0; stalled <= 1'b0;
      irq_waiting <= 1'b0; tmo_active <= 1'b0; tmo_cnt <= 16'd0; epc <= 8'd0;
      f_tmo <= 1'b0; f_stuff <= 1'b0; f_bp <= 1'b0; f_late <= 1'b0; f_edge <= 1'b0; f_manovf <= 1'b0;
      edge_pol <= 1'b0; edge_prev <= 1'b0; edge_ts <= 32'd0; bp_skip <= 1'b0;
      div_ctr <= 17'd0; div_frac <= 8'd0;
      slot_valid <= 1'b0; slot_dir <= 1'b0; slot_set <= 1'b0; slot_val <= 24'd0;
      man_t <= 8'd0; man_prev <= 1'b0; man_lock <= 1'b0; man_cnt <= 2'd0; man_b0 <= 1'b0; man_b1 <= 1'b0;
      tx_rp <= {(LH+1){1'b0}}; tx_wp <= {(LH+1){1'b0}}; rx_rp <= {(LH+1){1'b0}}; rx_wp <= {(LH+1){1'b0}};
      tx_cnt <= 4'd0; rx_cnt <= 4'd0;
      fifo_l <= {(32*H){1'b0}}; fifo_h <= {(32*H){1'b0}};
    end else begin
      // clock divider (holds while the program store is being written)
      if (en && live) begin
        if (div_ctr == 17'd0) begin
          div_frac <= frac_sum[7:0];
          div_ctr  <= int_div - 17'd1 + {16'd0, frac_sum[8]};
        end else begin
          div_ctr <= div_ctr - 17'd1;
        end
      end
      if (divrestart) begin
        div_ctr <= 17'd0;
        div_frac <= 8'd0;
      end

      // ---- registers written by the tick or by the host (host wins)
      if (hw && bus_off == 5'h0A) x <= bus_wdata;
      else if (commit && x_we) x <= x_d;
      if (hw && bus_off == 5'h0B) y <= bus_wdata;
      else if (commit && y_we) y <= x_d;
      if (restart) isr <= 32'd0;
      else if (hw && bus_off == 5'h0C) isr <= bus_wdata;
      else if (commit && isr_we) isr <= isr_d;
      if (restart) isc <= 6'd0;
      else if (commit && isr_we) isc <= isc_d;
      if (restart) osr <= 32'd0;
      else if (hw && bus_off == 5'h0D) osr <= bus_wdata;
      else if (commit && osr_we) osr <= osr_d;
      else if (bg_refill) osr <= tx_head;
      if (restart) osc <= 6'd32;
      else if (commit && osr_we) osc <= osc_d;
      else if (bg_refill) osc <= 6'd0;
      if (HAS_CRC != 0) begin
        if (hw && bus_off == 5'h10) crc <= bus_wdata & crc_mask;
        else if (commit && crc_we) crc <= crc_d;
        if (hw && bus_off == 5'h13) check <= bus_wdata;
        else if (commit && check_we) check <= mov_val;
      end
      if (HAS_MATCH != 0) begin
        if (hw && bus_off == 5'h14) mask_r <= bus_wdata;
        else if (commit && mask_we) mask_r <= mov_val;
        if (hw && bus_off == 5'h15) match_r <= bus_wdata;
        else if (commit && match_we) match_r <= mov_val;
      end
      if (hw && bus_off == 5'h16) tmo <= bus_wdata[15:0];
      else if (commit && tmo_we) tmo <= mov_val[15:0];
      if (HAS_SLOT != 0) begin
        if (hw && bus_off == 5'h17) alarm <= bus_wdata;
        else if (commit && alarm_we) alarm <= mov_val;
      end
      if (hw && bus_off == 5'h18) coder <= bus_wdata[14:0];
      else coder <= coder_next;

      // ---- control state of the tick
      pc <= pc_n;
      if (run && in_delay) delay <= delay - 5'd1;
      if (halt) f_bp <= 1'b1;
      if (stalling) begin
        stalled <= 1'b1;
        if (irqw_start && !tmo_fire) irq_waiting <= 1'b1;
        if (tmo_arm) begin
          tmo_active <= 1'b1;
          tmo_cnt <= tmo_cnt_n;
          if (tmo_fire) begin
            f_tmo <= 1'b1;
            epc <= pc;
            tmo_active <= 1'b0;
            stalled <= 1'b0;
            exec_pending <= 1'b0;
            irq_waiting <= 1'b0;
            bp_skip <= 1'b0;
          end
        end
      end
      if (commit) begin
        stalled <= 1'b0; tmo_active <= 1'b0; bp_skip <= 1'b0;
        if (stuff_set) f_stuff <= 1'b1;
        if (irqw_clear) irq_waiting <= 1'b0;
        if (clr_flags[0]) f_tmo <= 1'b0;
        if (clr_flags[1]) f_stuff <= 1'b0;
        if (slot_load) begin
          slot_valid <= 1'b1; slot_set <= is_set; slot_dir <= pw_dir;
          slot_val <= {rotB[31:24], rotB[15:0]};
        end
        if (exec_new) begin
          exec_pending <= 1'b1;
          exec_instr <= {13'd0, wr_val[15:0]};
        end else begin
          exec_pending <= 1'b0;
          delay <= dly;
        end
      end

      // ---- every-cycle units
      if (slot_fire) slot_valid <= 1'b0;
      if (slot_late) f_late <= 1'b1;

      if (commit && clr_flags[2]) f_edge <= 1'b0;
      if ((HAS_EDGE != 0) && (e2 || e1)) begin
        edge_ts <= edge_ts_n;
        edge_pol <= e2 ? e_cur : e_mid;
        f_edge <= 1'b1;
      end
      if (HAS_EDGE != 0) edge_prev <= e_cur;

      if (HAS_MANRX == 0) begin
        // no decoder: its state keeps the reset values
      end else if (!man_rx_en) begin
        man_lock <= 1'b0; man_t <= 8'd0; man_cnt <= 2'd0; man_prev <= ms1;
      end else begin
        man_t <= mt; man_prev <= mp; man_lock <= ml; man_cnt <= mc; man_b0 <= mb0; man_b1 <= mb1;
        if (movf) f_manovf <= 1'b1;
      end

      // ---- FIFOs
      // the low half takes TX data (RX data only when the FIFO is joined for RX), the high half the reverse
      for (kq = 0; kq < H; kq = kq + 1) begin
        if (lo_we[kq]) fifo_l[32*kq +: 32] <= lo_d;
        if (hi_we[kq]) fifo_h[32*kq +: 32] <= hi_d;
      end
      if (join_change) begin
        tx_rp <= {(LH+1){1'b0}}; tx_wp <= {(LH+1){1'b0}}; rx_rp <= {(LH+1){1'b0}}; rx_wp <= {(LH+1){1'b0}};
        tx_cnt <= 4'd0; rx_cnt <= 4'd0;
      end else begin
        if (lane_pop) tx_rp <= tx_rp + 1'b1;
        if (tx_push_ok) tx_wp <= tx_wp + 1'b1;
        tx_cnt <= tx_cnt + {3'd0, tx_push_ok} - {3'd0, lane_pop};
        if (lane_push) rx_wp <= rx_wp + 1'b1;
        if (rx_pop_ok) rx_rp <= rx_rp + 1'b1;
        rx_cnt <= rx_cnt + {3'd0, lane_push} - {3'd0, rx_pop_ok};
      end

      // ---- restart and other host writes win over the tick
      if (restart) begin
        delay <= 5'd0; exec_pending <= 1'b0; stalled <= 1'b0; irq_waiting <= 1'b0;
        tmo_active <= 1'b0; slot_valid <= 1'b0;
      end
      if (bp_skip_set) bp_skip <= 1'b1;
      if (hw) begin
        case (bus_off)
          5'h02: clkdiv <= bus_wdata[31:8];
          5'h03: begin
            side_en <= bus_wdata[30]; side_pindir <= bus_wdata[29]; jmp_pin <= bus_wdata[28:24];
            wrap_top <= {bus_wdata[22:20], bus_wdata[16:12]};
            wrap_bottom <= {bus_wdata[19:17], bus_wdata[11:7]};
            status_sel <= bus_wdata[6:5]; status_n <= bus_wdata[4:0];
          end
          5'h04: shiftctrl <= bus_wdata[31:16];
          5'h06: begin exec_pending <= 1'b1; exec_instr <= bus_wdata[28:0]; end
          5'h07: begin
            sscount <= bus_wdata[31:29]; in_base <= bus_wdata[19:15]; ss_base <= bus_wdata[14:10];
            set_base <= bus_wdata[9:5]; out_base <= bus_wdata[4:0];
          end
          5'h08: begin
            tmo_vector <= bus_wdata[7:0]; break_addr <= bus_wdata[15:8]; break_en <= bus_wdata[16];
            ddr_en <= bus_wdata[17];
            if (HAS_EDGE != 0) begin edge_pin <= bus_wdata[22:18]; edge_mode <= bus_wdata[24:23]; end
            pc5 <= bus_wdata[25];
          end
          5'h09: begin
            if (bus_wdata[1]) f_tmo <= 1'b0;
            if (bus_wdata[2]) f_stuff <= 1'b0;
            if (bus_wdata[3]) f_bp <= 1'b0;
            if (bus_wdata[5]) f_late <= 1'b0;
            if (bus_wdata[6]) f_edge <= 1'b0;
            if (bus_wdata[9]) f_manovf <= 1'b0;
          end
          5'h11: if (HAS_CRC != 0) poly <= bus_wdata;
          5'h12: if (HAS_CRC != 0) crccfg <= bus_wdata[6:0];
          5'h19: begin
            run_cfg <= bus_wdata[2:0]; stuff_mode <= bus_wdata[3]; man_pol <= bus_wdata[4];
            if (HAS_MANRX != 0) begin man_rx_en <= bus_wdata[5]; man_period <= bus_wdata[15:8]; end
          end
          5'h1A: outmask_r <= {bus_wdata[31:24], bus_wdata[15:0]};
          5'h1B: setmask_r <= {bus_wdata[31:24], bus_wdata[15:0]};
          5'h1C: ssmask_r  <= {bus_wdata[31:24], bus_wdata[15:0]};
          default: ;
        endcase
      end
    end
  end

`ifdef FORMAL_LANE
  // ---- Formal properties, proved with SymbiYosys (formal/lane.sby). -------------------
  // TIME runs as it does in the chip: even, and +2 every cycle (no host write to TIME).
  reg f_init = 1'b1;
  always @(posedge clk) f_init <= 1'b0;
  always @(*) if (f_init) assume(!rst_n);
  always @(*) assume(!time_now[0]);
  always @(posedge clk) if (!f_init) assume(time_now == $past(time_now) + 32'd2);

  always @(*) if (!f_init && rst_n) begin
    // The FIFO levels never exceed the capacity the join setting gives.
    assert(tx_cnt <= txcap);
    assert(rx_cnt <= rxcap);
    // The lane pops only a non-empty TX FIFO and pushes only into a non-full RX FIFO.
    if (lane_pop) assert(tx_cnt != 4'd0);
    if (lane_push) assert(!rx_full_w);
    // The host and the core pop only a non-empty RX FIFO and push only into a non-full TX FIFO.
    if (rx_pop_ok) assert(rx_cnt != 4'd0);
    if (tx_push_ok) assert(tx_cnt < txcap);
    // The time left before a timed write fires is always a whole number of cycles
    // (TIME - ALARM has the parity of ALARM)...
    assert(dt[0] == alarm[0]);
    // ...and a lane never issues an instruction during a delay,
    if (delay != 5'd0) assert(!issue);
    // nor in a cycle in which its program store output is not valid.
    if (fetch_busy) assert(!issue && pm_addr == ((bus_we && bus_off == 5'h05) ? bus_wdata[7:0] : pc));
  end
  // So a timed write that had to wait fires exactly at its time, never late.
  always @(posedge clk) if (!f_init && $past(rst_n) && rst_n && !$past(restart) && alarm == $past(alarm))
    if (slot_fire && $past(slot_valid) && !$past(slot_fire)) assert(slot_now);
`endif

endmodule
