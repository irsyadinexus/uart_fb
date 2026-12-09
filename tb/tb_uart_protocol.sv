//==============================================================================
// tb_uart_protocol.sv — Absolute timing and protocol conformance
//
// The other testbenches are loopback tests: they prove the RX understands what
// the TX produced, even if both share the same (wrong) bit period. This one
// measures the wire directly:
//
//   Group A  Absolute TX bit period for all nine documented divisors. The
//            start bit is the only low bit of 0xFF, so its low width is one
//            bit period, checked in nanoseconds against cfg_baud_div * 20 ns.
//   Group B  Stop-bit duration: start-to-start spacing of two back-to-back
//            frames is (9 + stop_bits) bit periods.
//   Group C  False-start rejection: a 6-clock low glitch followed by idle must
//            not produce a byte and must not set a framing error.
//   Group D  True-rate RX injection: frames generated with a bit period of
//            exactly `div` clocks must decode correctly at ds 54 and 16.
//
// 21 checks total.
//==============================================================================

`timescale 1ns / 1ps

import uart_pkg::*;

module tb_uart_protocol();

  parameter CLK_PERIOD = 20;
  parameter CLK_FREQ   = 50_000_000;

  // ---------------------------------------------------------------------------
  // DUT signals
  // ---------------------------------------------------------------------------
  logic        clk;
  logic        rst_n;

  logic [15:0] cfg_baud_div;
  logic [2:0]  cfg_data_bits;
  logic [1:0]  cfg_parity;
  logic [1:0]  cfg_stop_bits;

  logic [7:0]  tx_data;
  logic        tx_valid;
  logic        tx_ready;
  logic        tx_busy;

  logic [7:0]  rx_data;
  logic        rx_valid;
  logic        rx_ready;
  logic        rx_busy;

  logic        framing_error;
  logic        parity_error;
  logic        overrun_error;
  logic        break_detect;
  logic        irq;

  logic [3:0]  clr_errors;
  logic        txd;
  logic        rxd;

  // RX FIFO status
  logic [4:0]  tx_fifo_count;
  logic [4:0]  rx_fifo_count;

  // Interrupts are not under test here.
  logic int_en_rx  = 1'b0;
  logic int_en_tx  = 1'b0;
  logic int_en_err = 1'b0;

  // ---------------------------------------------------------------------------
  // DUT
  // ---------------------------------------------------------------------------
  uart_top #(.CLK_FREQ(CLK_FREQ)) u_uart (
    .clk            (clk),
    .rst_n          (rst_n),
    .cfg_baud_div   (cfg_baud_div),
    .cfg_data_bits  (cfg_data_bits),
    .cfg_parity     (cfg_parity),
    .cfg_stop_bits  (cfg_stop_bits),
    .tx_data        (tx_data),
    .tx_valid       (tx_valid),
    .tx_ready       (tx_ready),
    .tx_busy        (tx_busy),
    .rx_data        (rx_data),
    .rx_valid       (rx_valid),
    .rx_ready       (rx_ready),
    .rx_busy        (rx_busy),
    .framing_error  (framing_error),
    .parity_error   (parity_error),
    .overrun_error  (overrun_error),
    .break_detect   (break_detect),
    .irq            (irq),
    .int_en_rx      (int_en_rx),
    .int_en_tx      (int_en_tx),
    .int_en_err     (int_en_err),
    .clr_errors     (clr_errors),
    .cfg_tx_wmark   (5'd0),
    .cfg_rx_wmark   (5'd1),
    .tx_fifo_count  (tx_fifo_count),
    .rx_fifo_count  (rx_fifo_count),
    .txd            (txd),
    .rxd            (rxd)
  );

  // ---------------------------------------------------------------------------
  // RX stimulus: drive the serial line directly, consume bytes immediately.
  // rx_ready high means the RX FIFO head is popped every cycle it is present,
  // so a received byte shows up as a one-cycle rx_valid pulse.
  // ---------------------------------------------------------------------------
  logic rxd_drv = 1'b1;
  assign rxd       = rxd_drv;
  assign rx_ready  = 1'b1;
  assign clr_errors = 4'b0;

  // With rx_ready held high the FIFO head is popped every cycle it is present,
  // so a received byte is a one-cycle pulse. A continuous monitor at the
  // negedge (all registered state settled mid-cycle) catches every byte
  // without depending on where the stimulus task happens to return.
  logic       mon_valid;
  logic [7:0] mon_data;

  always @(negedge clk) begin
    if (rx_valid) begin
      mon_valid = 1'b1;
      mon_data  = rx_data;
    end
  end

  // ---------------------------------------------------------------------------
  // Clock
  // ---------------------------------------------------------------------------
  initial clk = 1'b0;
  always #(CLK_PERIOD / 2) clk = ~clk;

  initial begin
    $dumpfile("tb_uart_protocol.vcd");
    $dumpvars(0, tb_uart_protocol);
  end

  // ---------------------------------------------------------------------------
  // Bookkeeping
  // ---------------------------------------------------------------------------
  integer pass_cnt, fail_cnt;

  task check(input logic cond, input string what);
    if (cond) begin
      pass_cnt = pass_cnt + 1;
    end else begin
      fail_cnt = fail_cnt + 1;
      $display("  FAIL: %s", what);
    end
  endtask

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  task wait_clks(input int n);
    repeat (n) @(posedge clk);
  endtask

  // Pulse reset and let the configuration shadows settle.
  task do_reset();
    rst_n = 1'b0;
    wait_clks(10);
    rst_n = 1'b1;
    wait_clks(100);
  endtask

  task wait_tx_ready(output logic ok);
    integer n;
    ok = 1'b0;
    for (n = 0; n < 100000; n = n + 1) begin
      @(negedge clk);
      if (tx_ready) begin ok = 1'b1; n = 100000; end
    end
  endtask

  // Width of the next low pulse on txd. The real edge times are captured, so
  // the measurement is exact rather than sample-grid quantised.
  task measure_low_pulse(input int max_clks, output logic ok, output realtime width);
    realtime t_fall, t_rise;
    ok = 1'b0;
    fork
      begin
        @(negedge txd); t_fall = $realtime;
        @(posedge txd); t_rise = $realtime;
        width = t_rise - t_fall;
        ok    = 1'b1;
      end
      begin
        repeat (max_clks) @(posedge clk);
      end
    join_any
    disable fork;
  endtask

  // Time from one start-bit falling edge to the next.
  task measure_start_period(input int max_clks, output logic ok, output realtime period);
    realtime t_a, t_b;
    ok = 1'b0;
    fork
      begin
        @(negedge txd); t_a = $realtime;
        @(posedge txd);
        @(negedge txd); t_b = $realtime;
        period = t_b - t_a;
        ok     = 1'b1;
      end
      begin
        repeat (max_clks) @(posedge clk);
      end
    join_any
    disable fork;
  endtask

  // Inject a frame whose bit period is exactly `div` clocks.
  task send_true_rate_frame(input logic [7:0] d, input int div);
    integer i;
    rxd_drv = 1'b0;
    repeat (div) @(posedge clk);
    for (i = 0; i < 8; i = i + 1) begin
      rxd_drv = d[i];
      repeat (div) @(posedge clk);
    end
    rxd_drv = 1'b1;
    repeat (div) @(posedge clk);
  endtask

  // ---------------------------------------------------------------------------
  // Main test
  // ---------------------------------------------------------------------------
  integer divs[9];
  integer k, i;
  logic       got;
  logic [7:0] got_data;
  logic       mok;
  logic       rok;
  realtime    width, period, expect_ns;
  realtime    tol;
  logic [7:0] inj_data[4];

  initial begin
    pass_cnt = 0;
    fail_cnt = 0;

    $display("=== UART PROTOCOL / ABSOLUTE-TIMING TEST ===");

    divs[0] = 5208;  // 9600
    divs[1] = 2604;  // 19200
    divs[2] = 1302;  // 38400
    divs[3] = 868;   // 57600
    divs[4] = 434;   // 115200
    divs[5] = 217;   // 230400
    divs[6] = 108;   // 460800
    divs[7] = 54;    // 921600
    divs[8] = 16;    // 3M

    inj_data[0] = 8'h55;
    inj_data[1] = 8'hA5;
    inj_data[2] = 8'h00;
    inj_data[3] = 8'hFF;

    tx_data   = 8'h00;
    tx_valid  = 1'b0;

    // =========================================================================
    // Group A: absolute TX bit period, all nine divisors
    // =========================================================================
    $display("  Group A: absolute TX bit period");
    for (k = 0; k < 9; k = k + 1) begin
      cfg_baud_div  = divs[k][15:0];
      cfg_data_bits = 3'd3;   // 8 data bits
      cfg_parity    = PARITY_NONE;
      cfg_stop_bits = STOP_1;
      do_reset();

      wait_tx_ready(rok);
      // 0xFF has a single low bit (the start bit).
      tx_data  = 8'hFF;
      tx_valid = 1'b1;
      @(posedge clk);
      tx_valid = 1'b0;

      measure_low_pulse(2000000, mok, width);
      expect_ns = divs[k] * 1.0 * CLK_PERIOD;
      $display("    div=%0d expect=%0.1f ns measured=%0.1f ns",
               divs[k], expect_ns, width);
      check(rok && mok && (width >= expect_ns - 40.0) &&
            (width <= expect_ns + 40.0), "absolute TX bit period");
    end

    // =========================================================================
    // Group B: stop-bit duration via start-to-start spacing
    // =========================================================================
    $display("  Group B: stop-bit duration");
    for (k = 0; k < 3; k = k + 1) begin
      cfg_baud_div  = 16'd434;
      cfg_data_bits = 3'd3;
      cfg_parity    = PARITY_NONE;
      cfg_stop_bits = k[1:0];          // 0 = 1, 1 = 1.5, 2 = 2 stop bits
      do_reset();

      // Two bytes on consecutive clocks: the FIFO accepts both.
      wait_tx_ready(rok);
      tx_data  = 8'hFF;
      tx_valid = 1'b1;
      @(posedge clk);
      tx_data  = 8'hFF;
      @(posedge clk);
      tx_valid = 1'b0;

      measure_start_period(2000000, mok, period);
      // 1 start + 8 data + (no parity) + stop bits
      expect_ns = (9.0 + ((k == 1) ? 1.5 : ((k == 2) ? 2.0 : 1.0)))
                  * 434.0 * CLK_PERIOD;
      $display("    stop=%0d expect=%0.1f ns measured=%0.1f ns",
               k, expect_ns, period);
      // The next frame can only re-enter the start bit on an oversample tick
      // (that is what makes every bit exactly cfg_baud_div clocks), so the
      // resume gap after the stop bit is one tick interval, div/16 clocks,
      // plus the 100 ns slack for the edge sampling.
      tol = (CLK_PERIOD * 434.0) / (1.0 * OVERSAMPLE_RATIO) + 100.0;
      check(rok && mok && (period >= expect_ns - tol) &&
            (period <= expect_ns + tol), "stop-bit duration");
    end

    // =========================================================================
    // Group C: false-start rejection
    // =========================================================================
    $display("  Group C: false-start rejection");
    cfg_baud_div  = 16'd434;
    cfg_data_bits = 3'd3;
    cfg_parity    = PARITY_NONE;
    cfg_stop_bits = STOP_1;
    do_reset();

    rxd_drv = 1'b1;
    repeat (100) @(posedge clk);

    // A 6-clock low glitch passes the 3-of-4 sample filter but is gone long
    // before the start-bit centre, so the receiver must abort.
    rxd_drv = 1'b0;
    repeat (6) @(posedge clk);
    rxd_drv = 1'b1;

    got = 1'b0;
    for (i = 0; i < 3 * 434; i = i + 1) begin
      @(negedge clk);
      if (rx_valid) got = 1'b1;
    end
    $display("    rx_valid=%b fe=%b pe=%b rx_busy=%b",
             got, framing_error, parity_error, rx_busy);
    check(!got && !framing_error && !parity_error && !rx_busy,
          "false start rejected");

    // =========================================================================
    // Group D: true-rate RX injection at the two fastest divisors
    // =========================================================================
    $display("  Group D: true-rate RX injection");
    for (k = 0; k < 2; k = k + 1) begin
      for (i = 0; i < 4; i = i + 1) begin
        integer div;
        div = (k == 0) ? 54 : 16;

        cfg_baud_div  = div[15:0];
        cfg_data_bits = 3'd3;
        cfg_parity    = PARITY_NONE;
        cfg_stop_bits = STOP_1;
        do_reset();

        mon_valid = 1'b0;
        mon_data  = 8'h00;
        send_true_rate_frame(inj_data[i], div);

        begin : wait_byte
          integer n;
          for (n = 0; n < 100000 && !mon_valid; n = n + 1) @(negedge clk);
        end
        got      = mon_valid;
        got_data = mon_data;
        $display("    div=%0d sent=0x%02x got=%b/0x%02x fe=%b pe=%b oe=%b brk=%b rxv=%b",
                 div, inj_data[i], got, got_data, framing_error, parity_error,
                 overrun_error, break_detect, rx_valid);
        check(got && (got_data === inj_data[i]) &&
              !framing_error && !parity_error && !overrun_error,
              "true-rate RX injection");
      end
    end

    // =========================================================================
    // Results
    // =========================================================================
    $display("=== PROTOCOL TEST RESULTS: %0d PASS, %0d FAIL ===",
             pass_cnt, fail_cnt);
    if (fail_cnt > 0)
      $fatal(1, "tb_uart_protocol: %0d failures", fail_cnt);
    $finish;
  end

  // ---------------------------------------------------------------------------
  // Watchdog
  // ---------------------------------------------------------------------------
  initial begin
    #1_000_000_000;
    $display("[%0t] TIMEOUT", $time);
    $fatal(1, "tb_uart_protocol: simulation timeout");
  end

endmodule : tb_uart_protocol
