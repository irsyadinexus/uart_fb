//==============================================================================
// tb_uart_apb.sv — APB4 wrapper testbench
//
// Checks the APB4 register map, byte strobes, wait states, read side effects,
// interrupt status, parity error handling, and PSLVERR behavior.
// A small protocol monitor checks the APB4 response rules.
//==============================================================================

`timescale 1ns / 1ps

module tb_uart_apb();

  parameter CLK_PERIOD = 20;
  parameter CLK_FREQ   = 50_000_000;

  // APB4 master signals
  logic        PCLK;
  logic        PRESETn;
  logic        PSEL;
  logic        PENABLE;
  logic        PWRITE;
  logic [11:0] PADDR;
  logic [31:0] PWDATA;
  logic [3:0]  PSTRB;
  logic [2:0]  PPROT;
  logic        PREADY;
  logic [31:0] PRDATA;
  logic        PSLVERR;

  // UART serial signals
  logic txd;
  logic rxd;
  logic drive_rx;
  logic rxd_drive;

  // Register addresses (byte addresses)
  localparam logic [11:0] RXDATA   = 12'h000;
  localparam logic [11:0] TXDATA   = 12'h004;
  localparam logic [11:0] STATUS   = 12'h008;
  localparam logic [11:0] INT_EN   = 12'h00C;
  localparam logic [11:0] BAUD_DIV = 12'h010;
  localparam logic [11:0] FORMAT   = 12'h014;
  localparam logic [11:0] ERROR    = 12'h018;
  localparam logic [11:0] ID       = 12'h01C;
  localparam logic [11:0] FIFO_WMARK  = 12'h020;
  localparam logic [11:0] FIFO_STATUS = 12'h024;

  uart_apb #(
    .CLK_FREQ (CLK_FREQ)
  ) dut (
    .PCLK, .PRESETn, .PSEL, .PENABLE, .PWRITE, .PADDR, .PWDATA, .PSTRB,
    .PPROT, .PREADY, .PRDATA, .PSLVERR, .txd, .rxd
  );

  // Normal operation uses the internal loopback. The error test drives rxd
  // directly with a deliberately wrong parity bit.
  assign rxd = drive_rx ? rxd_drive : txd;

  initial PCLK = 1'b0;
  always #(CLK_PERIOD / 2) PCLK = ~PCLK;

  // Test bookkeeping
  integer pass_cnt, fail_cnt, test_num, protocol_errors;
  logic [31:0] rd;
  logic [31:0] st;
  logic        err;
  logic        found;
  logic        ok;
  realtime     t0, t1, t2;

  task check(input logic cond);
    if (cond) begin
      pass_cnt = pass_cnt + 1;
      $display("  TEST %0d PASS", test_num);
    end else begin
      fail_cnt = fail_cnt + 1;
      $display("  TEST %0d FAIL: rd=0x%08x st=0x%08x err=%b",
               test_num, rd, st, err);
    end
    test_num = test_num + 1;
  endtask

  // One complete APB4 transfer. Drives the setup phase on a negedge, enters
  // the access phase, waits for PREADY, and samples PRDATA/PSLVERR on the
  // negedge before the completing posedge.
  task apb_access(
    input logic        wr,
    input logic [11:0] addr,
    input logic [31:0] wdata,
    input logic [3:0]  strb
  );
    @(negedge PCLK);
    PSEL    = 1'b1;
    PWRITE  = wr;
    PADDR   = addr;
    PWDATA  = wdata;
    PSTRB   = wr ? strb : 4'b0000;
    PENABLE = 1'b0;

    @(negedge PCLK);
    PENABLE = 1'b1;

    // Sample PRDATA/PSLVERR on the negedge before the completing posedge.
    // Sampling after the posedge would read post-access state (for example,
    // RXDATA would already be cleared by the read side effect).
    forever begin
      #1;
      if (PREADY) begin
        rd  = PRDATA;
        err = PSLVERR;
        @(posedge PCLK);   // completing edge
        @(negedge PCLK);   // hold PSEL/PENABLE through the edge
        break;
      end
      @(posedge PCLK);     // wait state, no completion
      @(negedge PCLK);
    end

    PSEL    = 1'b0;
    PENABLE = 1'b0;
    PWRITE  = 1'b0;
    PSTRB   = 4'b0000;
    @(negedge PCLK);
  endtask

  task apb_read(input logic [11:0] addr);
    apb_access(1'b0, addr, 32'b0, 4'b0000);
  endtask

  task apb_write(input logic [11:0] addr, input logic [31:0] data,
                 input logic [3:0] strb);
    apb_access(1'b1, addr, data, strb);
  endtask

  task reset_apb();
    PRESETn  = 1'b0;
    PSEL     = 1'b0;
    PENABLE  = 1'b0;
    PWRITE   = 1'b0;
    PADDR    = 12'b0;
    PWDATA   = 32'b0;
    PSTRB    = 4'b0;
    PPROT    = 3'b0;
    drive_rx = 1'b0;
    rxd_drive = 1'b1;
    repeat (10) @(posedge PCLK);
    PRESETn = 1'b1;
    repeat (20) @(posedge PCLK);
  endtask

  task poll_rx(output logic got_rx);
    integer timeout;
    got_rx = 1'b0;
    timeout = 200000;
    st = 32'b0;
    while (timeout > 0 && !got_rx) begin
      apb_read(STATUS);
      st = rd;
      if (st[2]) got_rx = 1'b1;
      else timeout = timeout - 1;
    end
  endtask

  // Drive a valid 8E1 frame on rxd with a caller-supplied parity bit.
  // The bit period matches cfg_baud_div = 434 (one bit = 434 clocks).
  task send_rx_frame(input logic [7:0] data, input logic parity_bit);
    integer i;
    drive_rx  = 1'b1;
    rxd_drive = 1'b0;
    repeat (434) @(posedge PCLK);

    for (i = 0; i < 8; i = i + 1) begin
      rxd_drive = data[i];
      repeat (434) @(posedge PCLK);
    end

    rxd_drive = parity_bit;
    repeat (434) @(posedge PCLK);
    rxd_drive = 1'b1;
    repeat (434) @(posedge PCLK);

    drive_rx  = 1'b0;
    rxd_drive = 1'b1;
  endtask

  // Same frame as send_rx_frame, but the stop bit is held low for one bit
  // period so the receiver reports a framing error.
  task send_rx_bad_stop(input logic [7:0] data, input logic parity_bit);
    integer i;
    drive_rx  = 1'b1;
    rxd_drive = 1'b0;
    repeat (434) @(posedge PCLK);
    for (i = 0; i < 8; i = i + 1) begin
      rxd_drive = data[i];
      repeat (434) @(posedge PCLK);
    end
    rxd_drive = parity_bit;
    repeat (434) @(posedge PCLK);
    rxd_drive = 1'b0;
    repeat (434) @(posedge PCLK);
    drive_rx  = 1'b0;
    rxd_drive = 1'b1;
  endtask

  // APB4 response-rule monitor
  always @(posedge PCLK) begin
    if (PRESETn) begin
      if (PSLVERR && !(PSEL && PENABLE && PREADY)) begin
        $display("APB PROTOCOL ERROR: PSLVERR without completion at %0t", $time);
        protocol_errors = protocol_errors + 1;
      end
      if (PENABLE && !PSEL) begin
        $display("APB PROTOCOL ERROR: PENABLE without PSEL at %0t", $time);
        protocol_errors = protocol_errors + 1;
      end
      if (PSEL && !PWRITE && (PSTRB !== 4'b0000)) begin
        $display("APB PROTOCOL ERROR: PSTRB nonzero on read at %0t", $time);
        protocol_errors = protocol_errors + 1;
      end
      if (PREADY !== 1'b0 && PREADY !== 1'b1) begin
        $display("APB PROTOCOL ERROR: PREADY is not 0 or 1 at %0t", $time);
        protocol_errors = protocol_errors + 1;
      end
    end
  end

  initial begin
    $dumpfile("tb_uart_apb.vcd");
    $dumpvars(0, tb_uart_apb);
  end

  initial begin
    pass_cnt = 0;
    fail_cnt = 0;
    test_num = 1;
    protocol_errors = 0;

    $display("=== APB4 UART WRAPPER TEST ===");
    reset_apb();

    // --- ID and reset values ---
    apb_read(ID);
    check((rd == 32'h5541_5254) && !err);
    apb_read(BAUD_DIV);
    check((rd[15:0] == 16'd434) && !err);
    apb_read(FORMAT);
    check((rd[6:0] == 7'h03) && !err);
    apb_read(INT_EN);
    check((rd[2:0] == 3'd0) && !err);

    // --- PSTRB byte writes to BAUD_DIV ---
    apb_write(BAUD_DIV, 32'h0000_0034, 4'b0001);
    check(!err);
    apb_read(BAUD_DIV);
    check(rd[15:0] == 16'h0134);

    apb_write(BAUD_DIV, 32'h0000_0200, 4'b0010);
    check(!err);
    apb_read(BAUD_DIV);
    check(rd[15:0] == 16'h0234);

    apb_write(BAUD_DIV, 32'h0000_01B2, 4'b1111);
    check(!err);
    apb_read(BAUD_DIV);
    check(rd[15:0] == 16'd434);

    // --- FORMAT: 8 data, even parity, 1 stop ---
    apb_write(FORMAT, 32'h0000_000B, 4'b1111);
    check(!err);
    apb_read(FORMAT);
    check(rd[6:0] == 7'h0B);

    // --- Normal 8E1 loopback ---
    apb_write(TXDATA, 32'h0000_0055, 4'b1111);
    check(!err);
    poll_rx(found);
    check(found && st[2]);
    check(!st[4] && !st[5] && !st[6] && !st[7]);
    apb_read(STATUS);
    check(rd[2] == 1'b1);
    apb_read(RXDATA);
    check(rd[7:0] == 8'h55);
    apb_read(STATUS);
    check(rd[2] == 1'b0);

    // --- 5-bit data path ---
    apb_write(FORMAT, 32'h0000_0000, 4'b1111);
    check(!err);
    apb_write(TXDATA, 32'h0000_001F, 4'b1111);
    check(!err);
    poll_rx(found);
    check(found);
    check(!st[4] && !st[5]);
    apb_read(RXDATA);
    check(rd[7:0] == 8'h1F);

    // --- Back-to-back TX writes: the FIFO absorbs the second byte, so the
    //     second access completes without a wait state ---
    apb_write(FORMAT, 32'h0000_000B, 4'b1111);
    check(!err);
    t0 = $realtime;
    apb_write(TXDATA, 32'h0000_0000, 4'b1111);
    check(!err);
    t1 = $realtime;
    apb_write(TXDATA, 32'h0000_00FF, 4'b1111);
    check(!err);
    t2 = $realtime;
    check((t2 - t1) < 1000.0);

    poll_rx(found);
    check(found);
    apb_read(RXDATA);
    check(rd[7:0] == 8'h00);
    poll_rx(found);
    check(found);
    apb_read(RXDATA);
    check(rd[7:0] == 8'hFF);
    apb_read(STATUS);
    check(rd[6] == 1'b0);

    // --- FIFO burst: queued bytes without stalling the APB bus ---
    // A slow line rate makes the FIFO visibly fill while the bus keeps moving.
    apb_write(BAUD_DIV, 32'd5208, 4'b1111);
    apb_write(TXDATA, 32'h0000_00A1, 4'b1111);
    apb_write(TXDATA, 32'h0000_00B2, 4'b1111);
    apb_write(TXDATA, 32'h0000_00C3, 4'b1111);
    apb_write(TXDATA, 32'h0000_00D4, 4'b1111);
    apb_read(FIFO_STATUS);
    check(rd[4:0] >= 5'd2);          // bytes still queued for the wire

    poll_rx(found);
    apb_read(RXDATA);
    check(found && (rd[7:0] == 8'hA1));
    poll_rx(found);
    apb_read(RXDATA);
    check(found && (rd[7:0] == 8'hB2));
    poll_rx(found);
    apb_read(RXDATA);
    check(found && (rd[7:0] == 8'hC3));
    poll_rx(found);
    apb_read(RXDATA);
    check(found && (rd[7:0] == 8'hD4));

    // Watermark register readback (both halves written with 4'b0011).
    apb_write(FIFO_WMARK, 32'h0000_0201, 4'b0011);
    apb_read(FIFO_WMARK);
    check(rd == 32'h0000_0201);

    // Restore the default line rate and watermarks for the remaining tests.
    apb_write(BAUD_DIV, 32'd434, 4'b1111);
    apb_write(FIFO_WMARK, 32'h0000_0100, 4'b0011);
    repeat (10) @(posedge PCLK);

    // --- RX interrupt through INT_EN ---
    apb_write(INT_EN, 32'h0000_0001, 4'b1111);
    check(!err);
    apb_write(TXDATA, 32'h0000_005A, 4'b1111);
    check(!err);
    poll_rx(found);
    check(found);
    check(st[8] == 1'b1);
    apb_read(RXDATA);
    check(rd[7:0] == 8'h5A);
    apb_read(STATUS);
    check(rd[8] == 1'b0);

    // --- Parity error, W1C clear, and error interrupt ---
    apb_write(INT_EN, 32'h0000_0004, 4'b1111);
    check(!err);
    apb_write(FORMAT, 32'h0000_000B, 4'b1111);
    check(!err);
    apb_write(ERROR, 32'h0000_000F, 4'b1111);
    check(!err);

    send_rx_frame(8'h55, 1'b1);  // 0x55 has even parity 0; send 1
    poll_rx(found);
    check(found);
    check(st[5] == 1'b1);
    check(st[8] == 1'b1);
    apb_read(RXDATA);
    check(rd[7:0] == 8'h55);
    apb_read(ERROR);
    check(rd[1] == 1'b1);
    apb_write(ERROR, 32'h0000_0002, 4'b1111);
    check(!err);
    apb_read(ERROR);
    check(rd[7:0] == 8'h00);
    apb_read(STATUS);
    check(rd[8] == 1'b0);

    // --- PSLVERR for unmapped and misaligned accesses ---
    apb_read(12'h100);
    check(err && (rd == 32'h0));
    apb_write(12'h100, 32'h0000_0001, 4'b1111);
    check(err);
    apb_read(12'h001);
    check(err);
    apb_write(12'h001, 32'h0000_0001, 4'b1111);
    check(err);

    // --- Per-bit W1C error clearing ---
    // A parity error and a framing error accumulate independently.
    send_rx_frame(8'h55, 1'b1);       // wrong parity -> parity error
    repeat (20) @(posedge PCLK);
    send_rx_bad_stop(8'h55, 1'b0);    // correct parity, low stop -> framing
    repeat (20) @(posedge PCLK);
    apb_read(ERROR);
    check(rd[3:0] == 4'b0011);
    apb_read(RXDATA);                 // drain the parity-error byte
    apb_read(RXDATA);                 // drain the framing-error byte
    apb_write(ERROR, 32'h0000_0001, 4'b0001);
    apb_read(ERROR);
    check(rd[3:0] == 4'b0010);        // clearing framing leaves parity set
    apb_write(ERROR, 32'h0000_0002, 4'b0001);
    apb_read(ERROR);
    check(rd[3:0] == 4'b0000);

    // --- Protocol monitor ---
    check(protocol_errors == 0);

    $display("=== APB4 TEST RESULTS: %0d PASS, %0d FAIL ===",
             pass_cnt, fail_cnt);
    if (fail_cnt > 0)
      $fatal(1, "tb_uart_apb: %0d failures", fail_cnt);
    $finish;
  end

  initial begin
    #10_000_000;
    $fatal(1, "tb_uart_apb: simulation timeout");
  end

endmodule : tb_uart_apb
