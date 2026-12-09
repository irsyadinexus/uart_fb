//==============================================================================
// uart_baud_gen.sv
// UART Baud Rate Generator
//
// Generates two tick signals from the system clock:
//   - baud_tick:     One-cycle pulse at the configured baud rate
//   - baud_x16_tick: One-cycle pulse at 16x the baud rate (for RX oversampling)
//
// cfg_baud_div should be set to CLK_FREQ / BAUD_RATE by the user. One bit
// period is then exactly `max(cfg_baud_div, OVERSAMPLE_RATIO)` clocks.
//
// The x16 tick is produced by a Bresenham phase accumulator (see below), so
// the realised bit rate has no systematic rounding offset — only the
// integer-divisor quantisation of cfg_baud_div itself remains.
//==============================================================================

`timescale 1ns / 1ps

/* verilator lint_off IMPORTSTAR */
import uart_pkg::*;
/* verilator lint_on IMPORTSTAR */

module uart_baud_gen (
  // ---------------------------------------------------------------------------
  // System Interface
  // ---------------------------------------------------------------------------
  input  logic       clk,
  input  logic       rst_n,

  // ---------------------------------------------------------------------------
  // Configuration
  // ---------------------------------------------------------------------------
  input  logic [15:0] cfg_baud_div,   // Baud rate divisor = CLK_FREQ / BAUD_RATE

  // ---------------------------------------------------------------------------
  // Outputs
  // ---------------------------------------------------------------------------
  output logic       baud_tick,       // One-cycle pulse at baud rate
  output logic       baud_x16_tick    // One-cycle pulse at 16x baud rate
);

  // ---------------------------------------------------------------------------
  // 16x Oversample Phase Accumulator (Bresenham)
  // ---------------------------------------------------------------------------
  // Instead of dividing the clock by ceil(cfg_baud_div / 16) — which rounds
  // every tick period up and therefore rounds the baud rate down — a phase
  // accumulator tracks the fractional position:
  //
  //   step    = OVERSAMPLE_RATIO                     (16)
  //   modulus = max(cfg_baud_div, OVERSAMPLE_RATIO)
  //
  // Each clock adds `step` to the accumulator. When the accumulator reaches
  // `modulus`, the remainder is kept and one x16 tick is emitted. Because the
  // remainder is preserved, any sixteen consecutive tick intervals span
  // exactly `modulus` clocks (not merely on average), so a bit period built
  // from 16 intervals is exactly the programmed divisor, with no systematic
  // error. Individual tick intervals alternate between floor(modulus/16) and
  // ceil(modulus/16) clocks, i.e. at most one clock of jitter.
  // ---------------------------------------------------------------------------

  // Sized casts keep the arithmetic width explicit and avoid width-expansion
  // warnings. 16 is OVERSAMPLE_RATIO.
  localparam logic [16:0] ACC_STEP = 17'(OVERSAMPLE_RATIO);
  localparam logic [16:0] MIN_DIV  = 17'(OVERSAMPLE_RATIO);

  // A divisor below OVERSAMPLE_RATIO would request more than one x16 tick per
  // clock, which is impossible; clamp it. 16 = OVERSAMPLE_RATIO.
  wire [16:0] div_eff = ({1'b0, cfg_baud_div} < MIN_DIV)
                        ? MIN_DIV : {1'b0, cfg_baud_div};

  logic [16:0] baud_acc;
  wire  [16:0] acc_next = baud_acc + ACC_STEP;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      baud_acc      <= '0;
      baud_x16_tick <= 1'b0;
    end else begin
      baud_x16_tick <= 1'b0;  // Default: no tick

      if (acc_next >= div_eff) begin
        baud_acc      <= acc_next - div_eff;  // Keep the phase remainder
        baud_x16_tick <= 1'b1;
      end else begin
        baud_acc <= acc_next;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Baud Rate (1x) Clock Divider
  // ---------------------------------------------------------------------------
  // Counts 16 x16 ticks to produce one baud tick. This ensures the baud_tick
  // is synchronized with the x16 tick for consistent timing.
  // ---------------------------------------------------------------------------

  logic [3:0] bit_tick_cnt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bit_tick_cnt <= '0;
      baud_tick    <= 1'b0;
    end else begin
      baud_tick <= 1'b0;  // Default: no tick

      if (baud_x16_tick) begin
        if (32'(bit_tick_cnt) >= OVERSAMPLE_RATIO - 1) begin
          bit_tick_cnt <= '0;
          baud_tick    <= 1'b1;  // One baud tick per 16 x16 ticks
        end else begin
          bit_tick_cnt <= bit_tick_cnt + 1;
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Debug (runtime-enabled with +DEBUG via $test$plusargs)
  // ---------------------------------------------------------------------------
  // Debug: compile with +define+VERILATOR_DEBUG and run with +DEBUG

endmodule : uart_baud_gen
