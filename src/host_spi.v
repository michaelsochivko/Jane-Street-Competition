// Kairos P5, chip A (layout feasibility trial). Host bridge, unchanged from P4.
// Made by lean_lane_rtl/scripts/mk_chip.py from entry_p4/src; edit those, not this file.
/*
 * host_spi.v - SPI target that bridges the host (the demo board's RP2350)
 * to the chip's 32-bit register bus.
 *
 * SPI mode 0, MSB first, CS active low. SCK is oversampled by the system
 * clock: keep SCK <= clk/4 for writes and SCK <= clk/8 for reads
 * (e.g. 7.5 MHz with a 60 MHz clock).
 *
 * Transaction format (all bytes MSB first):
 *   CS low
 *   byte 0: command   0x02 write, 0x03 read   (+0x10 = do not auto-increment)
 *   byte 1: address[15:8]   (only [11:0] are used: 32-bit word address)
 *   byte 2: address[7:0]
 *   write:  data words, 4 bytes each, big endian. Each completed word is written.
 *   read:   1 dummy byte, then data words, 4 bytes each, big endian.
 *   CS high
 * While the command byte is clocked in, MISO returns status_byte.
 * After each word has been read out, bus_rack pulses (FIFO registers pop on it).
 * One cycle before a read word is sampled, bus_rreq pulses with the address
 * valid.
 * Read-ahead for memory that cannot answer at once (prototype P4): bus_pre
 * pulses with bus_pre_addr = the address of a word that will be sampled
 * later: the first word of a read 8 SCK periods before it is sampled (during
 * the dummy byte), every further word 24 SCK periods before (while the
 * second byte of the word before it is shifted out).
 */
`default_nettype none

module host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sck_i,
    input  wire        cs_n_i,
    input  wire        mosi_i,
    output wire        miso_o,
    input  wire [7:0]  status_byte,
    output reg  [11:0] bus_addr,
    output reg  [31:0] bus_wdata,
    output reg         bus_we,
    input  wire [31:0] bus_rdata,
    output reg         bus_rack,
    output wire        bus_rreq,
    output reg         bus_pre,
    output wire [11:0] bus_pre_addr,
    output wire        busy
);

  localparam [2:0] S_CMD = 3'd0, S_AH = 3'd1, S_AL = 3'd2, S_DUMMY = 3'd3,
                   S_WR = 3'd4, S_RD = 3'd5, S_IGNORE = 3'd6;

  // Synchronisers (2 flops) plus one extra flop for edge detection.
  reg [2:0] sck_q;
  reg [2:0] cs_q;
  reg [1:0] mosi_q;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sck_q  <= 3'b000;
      cs_q   <= 3'b111;
      mosi_q <= 2'b00;
    end else begin
      sck_q  <= {sck_q[1:0], sck_i};
      cs_q   <= {cs_q[1:0], cs_n_i};
      mosi_q <= {mosi_q[0], mosi_i};
    end
  end

  wire sck_rise = sck_q[1] & ~sck_q[2];
  wire active   = ~cs_q[1];
  wire cs_fall  = ~cs_q[1] & cs_q[2];
  assign busy = active;

  reg [2:0]  state;
  reg [2:0]  bitcnt;
  reg [6:0]  rx_sh;
  reg [7:0]  tx_sh;
  reg        is_read;
  reg        no_inc;
  reg [1:0]  byte_idx;     // byte index within the current 32-bit word
  reg [23:0] wr_acc;
  reg [23:0] rd_hold;
  reg [1:0]  load_cnt;     // counts down to loading the next read word
  reg        inc_pending;  // increment the address on the next cycle
  reg        pre_next;     // the read-ahead is for the word after the current one

  assign miso_o = tx_sh[7];

  wire [7:0] rx_byte   = {rx_sh, mosi_q[1]};
  wire       byte_done = sck_rise && (bitcnt == 3'd7);

  assign bus_rreq = (load_cnt == 2'd2);
  assign bus_pre_addr = bus_addr + {11'd0, pre_next & ~no_inc};

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state       <= S_CMD;
      bitcnt      <= 3'd0;
      rx_sh       <= 7'd0;
      tx_sh       <= 8'd0;
      is_read     <= 1'b0;
      no_inc      <= 1'b0;
      byte_idx    <= 2'd0;
      wr_acc      <= 24'd0;
      rd_hold     <= 24'd0;
      load_cnt    <= 2'd0;
      inc_pending <= 1'b0;
      bus_addr    <= 12'd0;
      bus_wdata   <= 32'd0;
      bus_we      <= 1'b0;
      bus_rack    <= 1'b0;
      bus_pre     <= 1'b0;
      pre_next    <= 1'b0;
    end else begin
      bus_we   <= 1'b0;
      bus_rack <= 1'b0;
      bus_pre  <= 1'b0;

      if (inc_pending) begin
        inc_pending <= 1'b0;
        bus_addr    <= bus_addr + 12'd1;
      end

      // A read word is loaded three cycles after it is requested: one for a
      // FIFO pop and an address increment to take effect, one for the read
      // request (bus_rreq), and the data is sampled in the third.
      if (load_cnt != 2'd0) begin
        load_cnt <= load_cnt - 2'd1;
        if (load_cnt == 2'd1) begin
          tx_sh   <= bus_rdata[31:24];
          rd_hold <= bus_rdata[23:0];
        end
      end

      if (!active) begin
        state    <= S_CMD;
        bitcnt   <= 3'd0;
        byte_idx <= 2'd0;
        load_cnt <= 2'd0;
        tx_sh    <= 8'd0;
      end else if (cs_fall) begin
        tx_sh  <= status_byte;   // returned while the command byte is clocked in
        bitcnt <= 3'd0;
        state  <= S_CMD;
      end else if (sck_rise) begin
        bitcnt <= bitcnt + 3'd1;
        rx_sh  <= rx_byte[6:0];
        if (!byte_done) begin
          tx_sh <= {tx_sh[6:0], 1'b0};
        end else begin
          tx_sh <= 8'd0;
          case (state)
            S_CMD: begin
              is_read <= rx_byte[0];
              no_inc  <= rx_byte[4];
              if (rx_byte[7:5] == 3'b000 && rx_byte[3:1] == 3'b001)
                state <= S_AH;
              else
                state <= S_IGNORE;
            end
            S_AH: begin
              bus_addr[11:8] <= rx_byte[3:0];
              state <= S_AL;
            end
            S_AL: begin
              bus_addr[7:0] <= rx_byte;
              byte_idx <= 2'd0;
              state <= is_read ? S_DUMMY : S_WR;
              bus_pre  <= is_read;          // read ahead: the first word
              pre_next <= 1'b0;
            end
            S_DUMMY: begin
              state    <= S_RD;
              byte_idx <= 2'd0;
              load_cnt <= 2'd3;
            end
            S_WR: begin
              wr_acc   <= {wr_acc[15:0], rx_byte};
              byte_idx <= byte_idx + 2'd1;
              if (byte_idx == 2'd3) begin
                bus_wdata   <= {wr_acc, rx_byte};
                bus_we      <= 1'b1;
                inc_pending <= ~no_inc;
              end
            end
            S_RD: begin
              byte_idx <= byte_idx + 2'd1;
              case (byte_idx)
                2'd0: begin
                  tx_sh <= rd_hold[23:16];
                  bus_pre  <= 1'b1;         // read ahead: the next word
                  pre_next <= 1'b1;
                end
                2'd1: tx_sh <= rd_hold[15:8];
                2'd2: tx_sh <= rd_hold[7:0];
                default: begin
                  bus_rack    <= 1'b1;
                  inc_pending <= ~no_inc;
                  load_cnt    <= 2'd3;
                end
              endcase
            end
            default: ;  // S_IGNORE: wait for CS to go high
          endcase
        end
      end
    end
  end

endmodule
