//==============================================================================
// tb_uart_rates.sv — Baud-rate and frame-format regression
//
// Covers all nine documented divisors at 50 MHz:
//   9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 3M
//
// Each rate runs 3 parity modes x 3 stop-bit modes x 3 byte values
// (0x00, 0xFF, 0x55) = 243 loopback transfers.
//
// This test exists because the original suite covered only 9600, 57600,
// and 115200. The 460800 and 921600 configurations exposed the short
// start-bit bug that the slower rates did not.
//==============================================================================

`timescale 1ns / 1ps

import uart_pkg::*;

module tb_uart_rates();

  parameter CLK_PERIOD = 20;
  parameter CLK_FREQ   = 50_000_000;

  logic clk, rst_n;
  logic [15:0] cfg_baud_div;
  logic [2:0]  cfg_data_bits;
  logic [1:0]  cfg_parity, cfg_stop_bits;
  logic [7:0]  tx_data, rx_data;
  logic tx_valid, tx_ready, tx_busy;
  logic rx_valid, rx_ready, rx_busy;
  logic framing_error, parity_error, overrun_error, break_detect;
  logic irq;
  logic int_en_rx, int_en_tx, int_en_err;
  logic clr_errors;
  logic txd, rxd;

  uart_top #(.CLK_FREQ(CLK_FREQ)) u_uart (
    .clk, .rst_n,
    .cfg_baud_div, .cfg_data_bits, .cfg_parity, .cfg_stop_bits,
    .tx_data, .tx_valid, .tx_ready, .tx_busy,
    .rx_data, .rx_valid, .rx_ready, .rx_busy,
    .framing_error, .parity_error, .overrun_error, .break_detect,
    .irq, .int_en_rx, .int_en_tx, .int_en_err,
    .clr_errors, .txd, .rxd
  );

  assign rxd = txd;

  initial clk = 1'b0;
  always #(CLK_PERIOD / 2) clk = ~clk;

  task wait_clks(input int n);
    repeat (n) @(posedge clk);
  endtask

  task reset_dut();
    rst_n      = 1'b0;
    tx_valid   = 1'b0;
    rx_ready   = 1'b1;
    clr_errors = 1'b0;
    int_en_rx  = 1'b0;
    int_en_tx  = 1'b0;
    int_en_err = 1'b0;
    wait_clks(10);
    rst_n = 1'b1;
    wait_clks(10);
  endtask

  // Send one byte and compare the full right-aligned value.
  task automatic send_check(input logic [7:0] val, output logic ok);
    int timeout;
    ok = 1'b0;

    // Clear stale rx_valid and sticky error flags before the frame.
    rx_ready   = 1'b1;
    clr_errors = 1'b1;
    @(posedge clk);
    clr_errors = 1'b0;
    rx_ready   = 1'b0;

    timeout = 200000;
    while (!tx_ready && timeout > 0) begin
      @(posedge clk);
      timeout = timeout - 1;
    end
    if (timeout == 0) begin
      $display("  TIMEOUT tx_ready: div=%0d val=0x%02x", cfg_baud_div, val);
      return;
    end

    tx_data  = val;
    tx_valid = 1'b1;
    @(posedge clk);
    tx_valid = 1'b0;

    timeout = 2000000;
    while (!rx_valid && timeout > 0) begin
      @(posedge clk);
      timeout = timeout - 1;
    end
    if (timeout == 0) begin
      $display("  TIMEOUT rx_valid: div=%0d par=%0d stop=%0d val=0x%02x",
               cfg_baud_div, cfg_parity, cfg_stop_bits, val);
      return;
    end

    if ((rx_data !== val) || framing_error || parity_error) begin
      $display("  FAIL: div=%0d par=%0d stop=%0d sent=0x%02x got=0x%02x fe=%b pe=%b",
               cfg_baud_div, cfg_parity, cfg_stop_bits, val, rx_data,
               framing_error, parity_error);
      return;
    end

    ok = 1'b1;
    rx_ready = 1'b1;
    @(posedge clk);
    rx_ready = 1'b0;
    wait_clks(2);
  endtask

  integer rates[9];
  logic [7:0] values[3];
  integer r, p, s, i;
  integer pass_cnt, fail_cnt;
  logic ok;

  initial begin
    rates[0]  = 5208;  // 9600
    rates[1]  = 2604;  // 19200
    rates[2]  = 1302;  // 38400
    rates[3]  = 868;   // 57600
    rates[4]  = 434;   // 115200
    rates[5]  = 217;   // 230400
    rates[6]  = 108;   // 460800
    rates[7]  = 54;    // 921600
    rates[8]  = 16;    // 3M

    values[0] = 8'h00;
    values[1] = 8'hFF;
    values[2] = 8'h55;

    pass_cnt = 0;
    fail_cnt = 0;

    $display("=== UART RATE REGRESSION (9 rates x 3 parity x 3 stop x 3 values) ===");

    reset_dut();

    for (r = 0; r < 9; r = r + 1) begin
      for (p = 0; p < 3; p = p + 1) begin
        for (s = 0; s < 3; s = s + 1) begin
          cfg_baud_div  = rates[r];
          cfg_data_bits = 3'd3;  // 8 data bits
          cfg_parity    = p[1:0];
          cfg_stop_bits = s[1:0];
          reset_dut();
          wait_clks(100);

          for (i = 0; i < 3; i = i + 1) begin
            send_check(values[i], ok);
            if (ok) pass_cnt = pass_cnt + 1;
            else    fail_cnt = fail_cnt + 1;
          end
        end
      end
      $display("  rate %0d: cumulative pass=%0d fail=%0d",
               rates[r], pass_cnt, fail_cnt);
    end

    $display("=== RATE TEST RESULTS: %0d PASS, %0d FAIL ===", pass_cnt, fail_cnt);
    if (fail_cnt > 0)
      $fatal(1, "tb_uart_rates: %0d failures", fail_cnt);
    $finish;
  end

  initial begin
    #1_000_000_000;
    $fatal(1, "tb_uart_rates: simulation timeout");
  end

endmodule : tb_uart_rates
