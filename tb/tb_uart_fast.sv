//==============================================================================
// tb_uart_fast.sv - Fast UART Verification (115200 baud only = 36 configs)
//==============================================================================

`timescale 1ns / 1ps
import uart_pkg::*;

module tb_uart_fast();

  parameter CLK_PERIOD = 20;
  parameter CLK_FREQ   = 50_000_000;

  logic clk, rst_n;
  logic [15:0] cfg_baud_div;
  logic [2:0] cfg_data_bits;
  logic [1:0] cfg_parity, cfg_stop_bits;
  logic [7:0] tx_data, rx_data;
  logic tx_valid, tx_ready, tx_busy, rx_valid, rx_ready, rx_busy;
  logic framing_error, parity_error, overrun_error, break_detect, txd, rxd;
  logic irq;
  logic int_en_rx, int_en_tx, int_en_err;
  logic [3:0] clr_errors;  // W1C: pulse high to clear sticky error flags
  logic [4:0] cfg_tx_wmark = 5'd0, cfg_rx_wmark = 5'd1;
  logic [4:0] tx_fifo_count, rx_fifo_count;

  uart_top #(.CLK_FREQ(CLK_FREQ)) u_uart (.*);
  assign rxd = txd;
  assign clr_errors = 4'b0;

  initial begin
    $dumpfile("tb_uart_fast.vcd");
    $dumpvars(0, tb_uart_fast);
  end

  initial clk = 0;
  always #(CLK_PERIOD/2) clk = ~clk;

  task wait_clks(input int n);
    repeat (n) @(posedge clk);
  endtask

  task automatic send_check(
    input logic [7:0] val,
    input int         data_bits,
    output logic      ok
  );
    int timeout;
    ok = 1'b1;

    // Clear any stale rx_valid from the previous frame. The previous
    // call leaves rx_ready low, so rx_valid would otherwise stay high.
    rx_ready = 1'b1;
    @(posedge clk);

    timeout = 100000;
    while (!tx_ready && timeout > 0) begin @(posedge clk); timeout = timeout - 1; end
    if (timeout > 0) begin
      tx_data = val; tx_valid = 1'b1; @(posedge clk); tx_valid = 1'b0;

      timeout = 200000;
      while (!rx_valid && timeout > 0) begin @(posedge clk); timeout = timeout - 1; end
      if (timeout > 0) begin
        if (framing_error) begin $display("  FRAMING ERROR"); ok = 1'b0; end
        if (parity_error)  begin $display("  PARITY ERROR");  ok = 1'b0; end

        // rx_data is right-aligned and val is already masked by the caller,
        // so compare the full value directly.
        if (rx_data !== val) ok = 1'b0;

        rx_ready = 1'b0; @(posedge clk);
        wait_clks(3);
      end else begin
        $display("  TIMEOUT rx_valid (data_bits=%d val=0x%02x)", data_bits, val);
        ok = 1'b0;
      end
    end else begin
      $display("  TIMEOUT tx_ready (data_bits=%d val=0x%02x)", data_bits, val);
      ok = 1'b0;
    end
  endtask

  // LFSR
  logic [31:0] lfsr_state = 32'hABCD_0001;
  function automatic logic [31:0] lfsr_update(input logic [31:0] s);
    for (int i = 0; i < 8; i++) begin
      s = {s[30:0], s[31] ^ s[29] ^ s[27] ^ s[24]};
    end
    return s;
  endfunction

  initial begin
    integer da, pa, st, i;
    integer total, pass, fail;
    logic ok;
    logic [7:0] tx_val, max_val;

    total = 0;
    pass  = 0;
    fail  = 0;

    $display("=== UART FAST VERIFICATION (115200 baud only) ===");
    $display("Configs: 4 data × 3 parity × 3 stop = 36 configs");
    $display("Each: 1×All-0s + 1×All-1s + 8×Random = 10 bytes");

    rst_n = 0; tx_valid = 0; rx_ready = 1;
    int_en_rx = 0; int_en_tx = 0; int_en_err = 0;
    cfg_baud_div = CLK_FREQ/115200; cfg_data_bits = 0;
    cfg_parity = 0; cfg_stop_bits = 0;
    wait_clks(10); rst_n = 1; wait_clks(10);
    $display("[%0t] Reset complete, tx_ready=%b", $time, tx_ready);

    for (da = 0; da < 4; da++) begin
      int cur_data;
      cur_data = da + 5;
      for (pa = 0; pa < 3; pa++) begin
        for (st = 0; st < 3; st++) begin
          cfg_data_bits = da; cfg_parity = pa; cfg_stop_bits = st;
          wait_clks(5);
          total++;
          max_val = (cur_data < 8) ? ((1 << cur_data) - 1) : 8'hFF;

          // All-0s: 1 byte
          send_check(8'h00, cur_data, ok);
          if (ok) pass++; else fail++;

          // All-1s: 1 byte
          send_check(max_val, cur_data, ok);
          if (ok) pass++; else fail++;

          // Random: 8 bytes
          lfsr_state = 32'hABCD_0001 + (da << 8) + (pa << 4) + st;
          for (i = 0; i < 8; i++) begin
            lfsr_state = lfsr_update(lfsr_state);
            tx_val = lfsr_state[7:0] & ((cur_data < 8) ? ((1 << cur_data) - 1) : 8'hFF);
            send_check(tx_val, cur_data, ok);
            if (ok) pass++; else fail++;
          end

          $write(".");
          if ((total % 6) == 0) $write(" %0d/%d\n", total, 36);
        end
      end
    end

    $display("\n");
    $display("=== RESULTS: %d pass, %d fail (out of %d) ===", pass, fail, total*10);
    $display("Simulation time: %0t ns", $time);
    $display("Waveform: tb_uart_fast.vcd");

    #5000;
    $finish;
  end

  initial begin
    #10_000_000_000; // 10s timeout
    $display("[%0t] GLOBAL TIMEOUT", $time);
    $finish;
  end

endmodule
