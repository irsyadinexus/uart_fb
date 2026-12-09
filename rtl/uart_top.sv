//==============================================================================
// uart_top.sv
// Top-Level UART Controller for BMC
//
// Features:
//   - Fully synthesizable UART for BMC (Baseboard Management Controller)
//   - Runtime-configurable frame format (via control signals):
//       - Baud rate:   up to CLK_FREQ / 16 (cfg_baud_div = CLK_FREQ / BAUD_RATE)
//       - Data bits:   5, 6, 7, 8
//       - Parity:      None, Even, Odd
//       - Stop bits:   1, 1.5, 2
//   - Full-duplex operation
//   - 16-byte TX and RX FIFOs with watermark interrupts and live fill counts
//   - Frame-coherent configuration: BAUD_DIV/FORMAT writes are shadowed and
//     take effect only at the next frame boundary, so a config write can
//     never corrupt a frame already on the wire
//   - Status outputs: framing error, parity error, overrun error, break detect
//
// Architecture:
//   - uart_baud_gen:  Generates baud_tick (1x) and baud_x16_tick (16x)
//   - uart_fifo:      First-word-fall-through byte queues (TX and RX)
//   - uart_tx:        Transmitter FSM with configurable frame format
//   - uart_rx:        Receiver FSM with 16x oversampling
//
// Host Interface (for BMC firmware):
//   - Configuration via dedicated control signals (like memory-mapped regs)
//   - TX: tx_data/tx_valid push into a 16-byte FIFO; tx_ready means space
//   - RX: rx_data/rx_valid pop from a 16-byte FIFO; assert rx_ready to consume
//   - Status: framing_error, parity_error, overrun_error, break_detect
//==============================================================================

`timescale 1ns / 1ps

/* verilator lint_off IMPORTSTAR */
import uart_pkg::*;
/* verilator lint_on IMPORTSTAR */

module uart_top #(
  /* verilator lint_off UNUSEDPARAM */
  // System clock frequency in Hz (for simulation timing reference)
  parameter int CLK_FREQ = 50_000_000
  /* verilator lint_on UNUSEDPARAM */
) (
  // ---------------------------------------------------------------------------
  // System Interface
  // ---------------------------------------------------------------------------
  input  logic       clk,
  input  logic       rst_n,

  // ---------------------------------------------------------------------------
  // Configuration Interface (runtime programmable)
  // ---------------------------------------------------------------------------
  // These inputs are shadowed. A change is latched at the next frame boundary
  // (transmitter and receiver idle, both FIFOs empty), so writes are safe at
  // any time and the new format applies from the next frame onward.
  //
  // Baud rate divisor: should be set to CLK_FREQ / BAUD_RATE
  // Examples for 50 MHz:
  //   9600    → 50_000_000 / 9600    = 5208 (0x1458)
  //   19200   → 50_000_000 / 19200   = 2604 (0x0A2C)
  //   38400   → 50_000_000 / 38400   = 1302 (0x0516)
  //   57600   → 50_000_000 / 57600   = 868  (0x0364)
  //   115200  → 50_000_000 / 115200  = 434  (0x01B2)
  //   230400  → 50_000_000 / 230400  = 217  (0x00D9)
  //   460800  → 50_000_000 / 460800  = 108  (0x006C)
  //   921600  → 50_000_000 / 921600  = 54   (0x0036)
  //   3M      → 50_000_000 / 3000000 = 16   (0x0010)
  input  logic [15:0] cfg_baud_div,    // Baud rate divisor

  // Data bits:    000=5, 001=6, 010=7, 011=8 (>3 clamped to 8)
  input  logic [2:0]  cfg_data_bits,

  // Parity:       00=None, 01=Even, 10=Odd, 11=None
  input  logic [1:0]  cfg_parity,

  // Stop bits:    00=1, 01=1.5, 10=2, 11=1
  input  logic [1:0]  cfg_stop_bits,

  // ---------------------------------------------------------------------------
  // Transmit Interface
  // ---------------------------------------------------------------------------
  // tx_data is pushed into the TX FIFO whenever tx_valid && tx_ready. tx_ready
  // is high while the FIFO has room, so back-to-back bytes are accepted
  // without waiting for the line. A write when tx_ready is low is dropped.
  input  logic [7:0]  tx_data,
  input  logic        tx_valid,
  output logic        tx_ready,        // FIFO has room for another byte
  output logic        tx_busy,         // Transmitter active or bytes queued

  // ---------------------------------------------------------------------------
  // Receive Interface
  // ---------------------------------------------------------------------------
  // rx_valid is high while the RX FIFO is not empty; rx_data always shows the
  // head of the FIFO. Assert rx_ready for one cycle to consume the byte.
  output logic [7:0]  rx_data,
  output logic        rx_valid,
  input  logic        rx_ready,
  output logic        rx_busy,         // Receiver active

  // ---------------------------------------------------------------------------
  // Error Status (sticky, per-bit W1C via clr_errors)
  // Once asserted, error flags remain high until the matching clr_errors bit
  // is pulsed. This allows software to poll the status reliably.
  //   clr_errors[0] -> framing_error
  //   clr_errors[1] -> parity_error
  //   clr_errors[2] -> overrun_error
  //   clr_errors[3] -> break_detect
  // ---------------------------------------------------------------------------
  output logic        framing_error,   // Stop bit not detected
  output logic        parity_error,    // Parity mismatch
  output logic        overrun_error,   // Previous RX data not read
  output logic        break_detect,    // RX line low > full frame duration

  // ---------------------------------------------------------------------------
  // Interrupt
  // ---------------------------------------------------------------------------
  // irq is asserted when any enabled interrupt event occurs.
  // int_en_* signals act as enable-bits (like a memory-mapped int_en register):
  //   int_en_rx  = 1 → irq when the RX FIFO fill reaches cfg_rx_wmark
  //   int_en_tx  = 1 → irq when the TX FIFO fill falls to cfg_tx_wmark
  //   int_en_err = 1 → irq on any error flag (framing/parity/overrun/break)
  // ---------------------------------------------------------------------------
  output logic        irq,             // Interrupt request (OR of enabled events)
  input  logic        int_en_rx,       // Enable interrupt on RX watermark
  input  logic        int_en_tx,       // Enable interrupt on TX watermark
  input  logic        int_en_err,      // Enable interrupt on any error flag

  // ---------------------------------------------------------------------------
  // Error Clear (W1C - Write-1-to-Clear, one bit per flag)
  // ---------------------------------------------------------------------------
  input  logic [3:0]  clr_errors,

  // ---------------------------------------------------------------------------
  // FIFO Watermarks and Fill Counts
  // ---------------------------------------------------------------------------
  input  logic [FIFO_COUNT_W-1:0] cfg_tx_wmark,   // IRQ below this fill level
  input  logic [FIFO_COUNT_W-1:0] cfg_rx_wmark,   // IRQ at/above this fill level
  output logic [FIFO_COUNT_W-1:0] tx_fifo_count,  // Bytes queued for TX
  output logic [FIFO_COUNT_W-1:0] rx_fifo_count,  // Bytes queued in RX

  // ---------------------------------------------------------------------------
  // UART Serial Interface
  // ---------------------------------------------------------------------------
  output logic        txd,             // Serial transmit data
  input  logic        rxd              // Serial receive data
);

  // ---------------------------------------------------------------------------
  // Internal Signals
  // ---------------------------------------------------------------------------
  /* verilator lint_off UNUSEDSIGNAL */
  logic baud_tick;
  /* verilator lint_on UNUSEDSIGNAL */
  logic baud_x16_tick;

  // TX core (uart_tx) side
  logic [7:0]             tx_fifo_dout;
  logic                   tx_fifo_push, tx_fifo_pop;
  logic                   tx_fifo_full, tx_fifo_empty;
  logic [FIFO_COUNT_W-1:0] tx_fifo_count_i;
  logic                   tx_ready_core, tx_valid_core, tx_busy_core;
  logic                   tx_launch_d;

  // RX core (uart_rx) side
  logic [7:0]             rx_fifo_dout;
  logic                   rx_fifo_push, rx_fifo_pop;
  logic                   rx_fifo_full, rx_fifo_empty;
  logic [FIFO_COUNT_W-1:0] rx_fifo_count_i;
  logic [7:0]             rx_data_core;
  logic                   rx_valid_core, rx_ready_core, rx_busy_core;

  // Core error flags (sticky, W1C in uart_rx)
  logic framing_error_core, parity_error_core, overrun_error_core, break_detect_core;

  // Watermark comparators
  logic tx_wmark_hit, rx_wmark_hit;

  // ---------------------------------------------------------------------------
  // Configuration Shadows
  // ---------------------------------------------------------------------------
  // The raw config inputs are sampled into these registers only when the core
  // is completely idle, so a frame always completes with the format and rate
  // it started with. Writes that arrive mid-frame simply wait for the
  // boundary.
  logic [15:0] cfg_baud_div_q;
  logic [2:0]  cfg_data_bits_q;
  logic [1:0]  cfg_parity_q;
  logic [1:0]  cfg_stop_bits_q;

  wire cfg_update = !tx_busy_core && !rx_busy_core &&
                    tx_fifo_empty && rx_fifo_empty;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cfg_baud_div_q  <= 16'd434;  // 115200 baud at 50 MHz
      cfg_data_bits_q <= 3'd3;     // 8 data bits
      cfg_parity_q    <= 2'd0;     // none
      cfg_stop_bits_q <= 2'd0;     // 1 stop bit
    end else if (cfg_update) begin
      cfg_baud_div_q  <= cfg_baud_div;
      cfg_data_bits_q <= cfg_data_bits;
      cfg_parity_q    <= cfg_parity;
      cfg_stop_bits_q <= cfg_stop_bits;
    end
  end

  // ---------------------------------------------------------------------------
  // Baud Rate Generator
  // ---------------------------------------------------------------------------
  uart_baud_gen u_baud_gen (
    .clk            (clk),
    .rst_n          (rst_n),
    .cfg_baud_div   (cfg_baud_div_q),
    .baud_tick      (baud_tick),
    .baud_x16_tick  (baud_x16_tick)
  );

  // ---------------------------------------------------------------------------
  // TX FIFO
  // ---------------------------------------------------------------------------
  uart_fifo #(
    .DEPTH (FIFO_DEPTH),
    .DW    (8)
  ) u_txf (
    .clk   (clk),
    .rst_n (rst_n),
    .push  (tx_fifo_push),
    .pop   (tx_fifo_pop),
    .din   (tx_data),
    .dout  (tx_fifo_dout),
    .full  (tx_fifo_full),
    .empty (tx_fifo_empty),
    .count (tx_fifo_count_i)
  );

  // ---------------------------------------------------------------------------
  // TX FIFO <-> Transmitter Glue
  // ---------------------------------------------------------------------------
  // tx_accept is a one-cycle pulse. A held tx_valid_core would pop twice:
  // uart_tx registers tx_ready, so it stays high for one cycle after the first
  // accept. tx_launch_d inhibits the following cycle for exactly that reason.
  wire tx_accept = !tx_fifo_empty && tx_ready_core && !tx_launch_d;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) tx_launch_d <= 1'b0;
    else        tx_launch_d <= tx_accept;
  end

  assign tx_fifo_push  = tx_valid && !tx_fifo_full;
  assign tx_ready      = !tx_fifo_full;
  assign tx_valid_core = tx_accept;
  assign tx_fifo_pop   = tx_accept;
  assign tx_busy       = tx_busy_core || !tx_fifo_empty;

  // ---------------------------------------------------------------------------
  // UART Transmitter
  // ---------------------------------------------------------------------------
  // Timing uses baud_x16_tick only (internal bit_timer provides deterministic
  // bit-period measurement).  The baud_tick signal from the baud gen is not
  // used by the TX; it remains available for other potential consumers.
  uart_tx u_tx (
    .clk            (clk),
    .rst_n          (rst_n),
    .cfg_data_bits  (cfg_data_bits_q),
    .cfg_parity     (cfg_parity_q),
    .cfg_stop_bits  (cfg_stop_bits_q),
    .baud_x16_tick  (baud_x16_tick),
    .tx_data        (tx_fifo_dout),
    .tx_valid       (tx_valid_core),
    .tx_ready       (tx_ready_core),
    .tx_busy        (tx_busy_core),
    .txd            (txd)
  );

  // ---------------------------------------------------------------------------
  // RX FIFO
  // ---------------------------------------------------------------------------
  uart_fifo #(
    .DEPTH (FIFO_DEPTH),
    .DW    (8)
  ) u_rxf (
    .clk   (clk),
    .rst_n (rst_n),
    .push  (rx_fifo_push),
    .pop   (rx_fifo_pop),
    .din   (rx_data_core),
    .dout  (rx_fifo_dout),
    .full  (rx_fifo_full),
    .empty (rx_fifo_empty),
    .count (rx_fifo_count_i)
  );

  // ---------------------------------------------------------------------------
  // RX FIFO <-> Receiver Glue
  // ---------------------------------------------------------------------------
  // When the FIFO is full rx_ready_core stays low, so uart_rx holds rx_valid
  // and its existing RX_DONE overrun condition fires — no extra sticky flag.
  assign rx_fifo_push  = rx_valid_core && !rx_fifo_full;
  assign rx_ready_core = rx_fifo_push;
  assign rx_fifo_pop   = rx_ready && !rx_fifo_empty;
  assign rx_valid      = !rx_fifo_empty;
  assign rx_data       = rx_fifo_dout;
  assign rx_busy       = rx_busy_core;

  // ---------------------------------------------------------------------------
  // UART Receiver
  // ---------------------------------------------------------------------------
  uart_rx u_rx (
    .clk            (clk),
    .rst_n          (rst_n),
    .cfg_data_bits  (cfg_data_bits_q),
    .cfg_parity     (cfg_parity_q),
    .cfg_stop_bits  (cfg_stop_bits_q),
    .baud_x16_tick  (baud_x16_tick),
    .rx_data        (rx_data_core),
    .rx_valid       (rx_valid_core),
    .rx_ready       (rx_ready_core),
    .rx_busy        (rx_busy_core),
    .framing_error  (framing_error_core),
    .parity_error   (parity_error_core),
    .overrun_error  (overrun_error_core),
    .break_detect   (break_detect_core),
    .clr_errors     (clr_errors),
    .rxd            (rxd)
  );

  // ---------------------------------------------------------------------------
  // Error Flag Outputs
  // ---------------------------------------------------------------------------
  assign framing_error = framing_error_core;
  assign parity_error  = parity_error_core;
  assign overrun_error = overrun_error_core;
  assign break_detect  = break_detect_core;

  // ---------------------------------------------------------------------------
  // FIFO Fill Counts and Watermarks
  // ---------------------------------------------------------------------------
  // Defaults of cfg_tx_wmark = 0 and cfg_rx_wmark = 1 reproduce the historical
  // "TX empty" / "RX not empty" interrupt behaviour.
  assign tx_fifo_count = tx_fifo_count_i;
  assign rx_fifo_count = rx_fifo_count_i;

  assign tx_wmark_hit = (tx_fifo_count_i <= cfg_tx_wmark);
  assign rx_wmark_hit = (rx_fifo_count_i >= cfg_rx_wmark);

  // ---------------------------------------------------------------------------
  // Interrupt Generation
  // ---------------------------------------------------------------------------
  // Combinatorial OR of enabled interrupt sources:
  //   RX:   FIFO fill reached the RX watermark
  //   TX:   FIFO fill fell to the TX watermark
  //   ERR:  Any error flag asserted (framing, parity, overrun, break)
  // ---------------------------------------------------------------------------
  assign irq = (int_en_rx  && rx_wmark_hit)
             || (int_en_tx  && tx_wmark_hit)
             || (int_en_err && (framing_error_core || parity_error_core ||
                                overrun_error_core || break_detect_core));

endmodule : uart_top
