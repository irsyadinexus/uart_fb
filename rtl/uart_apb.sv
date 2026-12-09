//==============================================================================
// uart_apb.sv
// APB4 slave wrapper for the BMC UART controller
//
// Register map (32-bit word accesses, 4 KB window):
//   0x000  RXDATA      RO  [7:0] received byte. A read consumes the byte.
//   0x004  TXDATA      WO  [7:0] transmit byte. The access waits for tx_ready.
//   0x008  STATUS      RO  [0] tx_ready   [1] tx_busy
//                          [2] rx_valid   [3] rx_busy
//                          [4] framing    [5] parity
//                          [6] overrun    [7] break
//                          [8] irq
//                          [9] tx_fifo_full   [10] tx_fifo_empty
//                          [11] rx_fifo_full  [12] rx_fifo_empty
//                          [13] tx_wmark_hit  [14] rx_wmark_hit
//   0x00C  INT_EN      RW  [0] rx   [1] tx   [2] err
//   0x010  BAUD_DIV    RW  [15:0] baud divisor
//   0x014  FORMAT      RW  [2:0] data bits (0=5 ... 3=8)
//                          [4:3] parity (0=none, 1=even, 2=odd)
//                          [6:5] stop bits (0=1, 1=1.5, 2=2)
//   0x018  ERROR_CLR   W1C [0] framing [1] parity [2] overrun [3] break
//                          A read returns the error flags. A write clears the
//                          flag selected by each 1 bit; a 0 bit has no effect.
//   0x01C  ID          RO  0x55415254 ("UART")
//   0x020  FIFO_WMARK  RW  [4:0] tx watermark (IRQ at/below) [12:8] rx (at/above)
//   0x024  FIFO_STATUS RO  [4:0] tx fill count        [16:12] rx fill count
//
// PSTRB is honored for the writable registers. PPROT is accepted and ignored.
// Unmapped or misaligned accesses complete with PSLVERR asserted.
// TXDATA writes complete without a wait state (PREADY high in the access
// phase) until the 16-byte TX FIFO is full.
//==============================================================================

`timescale 1ns / 1ps

/* verilator lint_off IMPORTSTAR */
import uart_pkg::*;
/* verilator lint_on IMPORTSTAR */

module uart_apb #(
  parameter int CLK_FREQ = 50_000_000
) (
  // ---------------------------------------------------------------------------
  // APB4 Slave Interface
  // ---------------------------------------------------------------------------
  input  logic        PCLK,
  input  logic        PRESETn,
  input  logic        PSEL,
  input  logic        PENABLE,
  input  logic        PWRITE,
  input  logic [11:0] PADDR,
  /* verilator lint_off UNUSEDSIGNAL */
  input  logic [31:0] PWDATA,
  input  logic [3:0]  PSTRB,
  input  logic [2:0]  PPROT,
  /* verilator lint_on UNUSEDSIGNAL */
  output logic        PREADY,
  output logic [31:0] PRDATA,
  output logic        PSLVERR,

  // ---------------------------------------------------------------------------
  // UART Serial Interface
  // ---------------------------------------------------------------------------
  output logic        txd,
  input  logic        rxd
);

  // ---------------------------------------------------------------------------
  // APB Access Decode
  // Register word indices and UART_ID come from uart_pkg (imported above).
  // ---------------------------------------------------------------------------
  wire [9:0] word_addr       = PADDR[11:2];
  wire       apb_access      = PSEL && PENABLE;
  wire       apb_write       = apb_access && PWRITE;
  wire       apb_read        = apb_access && !PWRITE;
  wire       addr_aligned    = (PADDR[1:0] == 2'b00);
  wire       addr_mapped     = addr_aligned && (word_addr <= REG_FIFO_STATUS);
  wire       access_mapped   = apb_access && addr_mapped;

  // ---------------------------------------------------------------------------
  // UART Signals
  // ---------------------------------------------------------------------------
  logic [7:0] rx_data;
  logic       rx_valid;
  logic       rx_ready;
  logic       rx_busy;

  logic [7:0] tx_data;
  logic       tx_valid;
  logic       tx_ready;
  logic       tx_busy;

  logic       framing_error;
  logic       parity_error;
  logic       overrun_error;
  logic       break_detect;
  logic       irq;
  logic [3:0] clr_errors;

  logic [FIFO_COUNT_W-1:0] tx_fifo_count;
  logic [FIFO_COUNT_W-1:0] rx_fifo_count;

  // ---------------------------------------------------------------------------
  // Configuration Registers
  // ---------------------------------------------------------------------------
  logic [15:0] cfg_baud_div_reg;
  logic [2:0]  cfg_data_bits_reg;
  logic [1:0]  cfg_parity_reg;
  logic [1:0]  cfg_stop_bits_reg;
  logic [2:0]  int_en_reg;
  logic [FIFO_COUNT_W-1:0] cfg_tx_wmark_reg;
  logic [FIFO_COUNT_W-1:0] cfg_rx_wmark_reg;

  // ---------------------------------------------------------------------------
  // FIFO Status (derived from the core fill counts and watermark settings)
  // ---------------------------------------------------------------------------
  wire tx_fifo_full  = (tx_fifo_count == FIFO_COUNT_W'(FIFO_DEPTH));
  wire tx_fifo_empty = (tx_fifo_count == '0);
  wire rx_fifo_full  = (rx_fifo_count == FIFO_COUNT_W'(FIFO_DEPTH));
  wire rx_fifo_empty = (rx_fifo_count == '0);
  wire tx_wmark_hit  = (tx_fifo_count <= cfg_tx_wmark_reg);
  wire rx_wmark_hit  = (rx_fifo_count >= cfg_rx_wmark_reg);

  // ---------------------------------------------------------------------------
  // TXDATA Access
  // ---------------------------------------------------------------------------
  // A write to TXDATA holds PREADY low until the transmitter is ready.
  // tx_valid is a one-cycle pulse on the completing APB access cycle.
  wire tx_write = access_mapped && PWRITE &&
                  (word_addr == REG_TXDATA) && PSTRB[0];

  assign tx_data  = PWDATA[7:0];
  assign tx_valid = tx_write && tx_ready;
  assign PREADY   = apb_access ? (tx_write ? tx_ready : 1'b1) : 1'b0;

  // ---------------------------------------------------------------------------
  // RXDATA Access
  // ---------------------------------------------------------------------------
  // A read of RXDATA consumes the byte by asserting rx_ready for the
  // completing APB access cycle.
  assign rx_ready = access_mapped && !PWRITE &&
                    (word_addr == REG_RXDATA) && rx_valid;

  // ---------------------------------------------------------------------------
  // Error Clear
  // ---------------------------------------------------------------------------
  // A write to ERROR_CLR drives the UART's per-bit W1C strobe: bit 0 framing,
  // bit 1 parity, bit 2 overrun, bit 3 break. A 0 bit has no effect.
  assign clr_errors = (access_mapped && PWRITE &&
                       (word_addr == REG_ERROR) && PSTRB[0])
                      ? PWDATA[3:0] : 4'b0;

  // ---------------------------------------------------------------------------
  // PSLVERR
  // ---------------------------------------------------------------------------
  assign PSLVERR = apb_access && PREADY && !addr_mapped;

  // ---------------------------------------------------------------------------
  // Read Data Mux
  // ---------------------------------------------------------------------------
  always_comb begin
    PRDATA = 32'b0;
    if (apb_read && addr_mapped) begin
      case (word_addr)
        REG_RXDATA:   PRDATA = rx_valid ? {24'b0, rx_data} : 32'b0;
        REG_TXDATA:   PRDATA = 32'b0;
        REG_STATUS:   PRDATA = {17'b0, rx_wmark_hit, tx_wmark_hit,
                                rx_fifo_empty, rx_fifo_full,
                                tx_fifo_empty, tx_fifo_full, irq,
                                break_detect, overrun_error, parity_error,
                                framing_error, rx_busy, rx_valid, tx_busy,
                                tx_ready};
        REG_INT_EN:   PRDATA = {29'b0, int_en_reg};
        REG_BAUD_DIV: PRDATA = {16'b0, cfg_baud_div_reg};
        REG_FORMAT:   PRDATA = {25'b0, cfg_stop_bits_reg, cfg_parity_reg,
                                cfg_data_bits_reg};
        REG_ERROR:    PRDATA = {28'b0, break_detect, overrun_error,
                                parity_error, framing_error};
        REG_ID:       PRDATA = UART_ID;
        REG_FIFO_WMARK:  PRDATA = {19'b0, cfg_rx_wmark_reg, 3'b0,
                                   cfg_tx_wmark_reg};
        REG_FIFO_STATUS: PRDATA = {15'b0, rx_fifo_count, 7'b0,
                                   tx_fifo_count};
        default:      PRDATA = 32'b0;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Writable Register Updates
  // ---------------------------------------------------------------------------
  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) begin
      cfg_baud_div_reg  <= 16'd434;  // 115200 baud at 50 MHz
      cfg_data_bits_reg <= 3'd3;     // 8 data bits
      cfg_parity_reg    <= 2'd0;     // none
      cfg_stop_bits_reg <= 2'd0;     // 1 stop bit
      int_en_reg        <= 3'd0;     // all interrupts disabled
      cfg_tx_wmark_reg  <= '0;       // IRQ when TX FIFO empty
      cfg_rx_wmark_reg  <= 5'd1;     // IRQ when RX FIFO not empty
    end else if (apb_write && addr_mapped && PREADY) begin
      case (word_addr)
        REG_BAUD_DIV: begin
          if (PSTRB[0]) cfg_baud_div_reg[7:0]  <= PWDATA[7:0];
          if (PSTRB[1]) cfg_baud_div_reg[15:8] <= PWDATA[15:8];
        end
        REG_FORMAT: begin
          if (PSTRB[0]) begin
            cfg_data_bits_reg <= (PWDATA[2:0] > 3'd3) ? 3'd3 : PWDATA[2:0];
            cfg_parity_reg    <= (PWDATA[4:3] == 2'd3) ? 2'd0 : PWDATA[4:3];
            cfg_stop_bits_reg <= (PWDATA[6:5] == 2'd3) ? 2'd0 : PWDATA[6:5];
          end
        end
        REG_INT_EN: begin
          if (PSTRB[0]) int_en_reg <= PWDATA[2:0];
        end
        REG_FIFO_WMARK: begin
          if (PSTRB[0])
            cfg_tx_wmark_reg <= (PWDATA[4:0] > FIFO_COUNT_W'(FIFO_DEPTH))
                                ? FIFO_COUNT_W'(FIFO_DEPTH) : PWDATA[4:0];
          if (PSTRB[1])
            cfg_rx_wmark_reg <= (PWDATA[12:8] < 5'd1) ? 5'd1
                                : ((PWDATA[12:8] > FIFO_COUNT_W'(FIFO_DEPTH))
                                   ? FIFO_COUNT_W'(FIFO_DEPTH) : PWDATA[12:8]);
        end
        default: ;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // UART Core
  // ---------------------------------------------------------------------------
  uart_top #(
    .CLK_FREQ (CLK_FREQ)
  ) u_uart_top (
    .clk             (PCLK),
    .rst_n           (PRESETn),
    .cfg_baud_div    (cfg_baud_div_reg),
    .cfg_data_bits   (cfg_data_bits_reg),
    .cfg_parity      (cfg_parity_reg),
    .cfg_stop_bits   (cfg_stop_bits_reg),
    .tx_data         (tx_data),
    .tx_valid        (tx_valid),
    .tx_ready        (tx_ready),
    .tx_busy         (tx_busy),
    .rx_data         (rx_data),
    .rx_valid        (rx_valid),
    .rx_ready        (rx_ready),
    .rx_busy         (rx_busy),
    .framing_error   (framing_error),
    .parity_error    (parity_error),
    .overrun_error   (overrun_error),
    .break_detect    (break_detect),
    .irq             (irq),
    .int_en_rx       (int_en_reg[0]),
    .int_en_tx       (int_en_reg[1]),
    .int_en_err      (int_en_reg[2]),
    .clr_errors      (clr_errors),
    .cfg_tx_wmark    (cfg_tx_wmark_reg),
    .cfg_rx_wmark    (cfg_rx_wmark_reg),
    .tx_fifo_count   (tx_fifo_count),
    .rx_fifo_count   (rx_fifo_count),
    .txd             (txd),
    .rxd             (rxd)
  );

endmodule : uart_apb
