//==============================================================================
// tb_uart_axi.sv — AXI4-Lite wrapper testbench
//
// Checks the register map, WSTRB byte writes, write wait states, read side
// effects, interrupts, parity errors, SLVERR responses, AW/W channel ordering,
// and AXI4-Lite response rules.
//==============================================================================

`timescale 1ns / 1ps

module tb_uart_axi();

  parameter CLK_PERIOD = 20;
  parameter CLK_FREQ   = 50_000_000;

  // AXI4-Lite global signals
  logic        ACLK;
  logic        ARESETn;

  // Write address channel
  logic [11:0] AWADDR;
  logic [2:0]  AWPROT;
  logic        AWVALID;
  logic        AWREADY;

  // Write data channel
  logic [31:0] WDATA;
  logic [3:0]  WSTRB;
  logic        WVALID;
  logic        WREADY;

  // Write response channel
  logic [1:0]  BRESP;
  logic        BVALID;
  logic        BREADY;

  // Read address channel
  logic [11:0] ARADDR;
  logic [2:0]  ARPROT;
  logic        ARVALID;
  logic        ARREADY;

  // Read data channel
  logic [31:0] RDATA;
  logic [1:0]  RRESP;
  logic        RVALID;
  logic        RREADY;

  // UART serial signals
  logic txd;
  logic rxd;
  logic drive_rx;
  logic rxd_drive;

  localparam logic [1:0] OKAY   = 2'b00;
  localparam logic [1:0] SLVERR = 2'b10;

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

  uart_axi #(
    .CLK_FREQ (CLK_FREQ)
  ) dut (
    .ACLK, .ARESETn,
    .AWADDR, .AWPROT, .AWVALID, .AWREADY,
    .WDATA, .WSTRB, .WVALID, .WREADY,
    .BRESP, .BVALID, .BREADY,
    .ARADDR, .ARPROT, .ARVALID, .ARREADY,
    .RDATA, .RRESP, .RVALID, .RREADY,
    .txd, .rxd
  );

  assign rxd = drive_rx ? rxd_drive : txd;

  initial ACLK = 1'b0;
  always #(CLK_PERIOD / 2) ACLK = ~ACLK;

  integer pass_cnt, fail_cnt, test_num, axi_errors;
  integer wait_timeout;
  logic [31:0] rd;
  logic [31:0] st;
  logic [1:0]  rd_resp;
  logic [1:0]  wr_resp;
  logic        found;
  logic        ok;
  logic        held_ok;
  logic        aw_done, w_done, b_done;
  logic        ar_done, r_done;
  logic        aw_hold, w_hold, b_hold, ar_hold, r_hold;
  realtime     t0, t1, t2;

  task check(input logic cond);
    if (cond) begin
      pass_cnt = pass_cnt + 1;
      $display("  TEST %0d PASS", test_num);
    end else begin
      fail_cnt = fail_cnt + 1;
      $display("  TEST %0d FAIL: rd=0x%08x st=0x%08x rresp=%b bresp=%b",
               test_num, rd, st, rd_resp, wr_resp);
    end
    test_num = test_num + 1;
  endtask

  // Write with AW and W driven together. READY is observed at the negedge so
  // the VALID signal is held through the following posedge handshake.
  task axi_write(
    input logic [11:0] addr,
    input logic [31:0] data,
    input logic [3:0]  strb,
    output logic [1:0] resp
  );
    @(negedge ACLK);
    AWADDR  = addr;
    AWPROT  = 3'b0;
    AWVALID = 1'b1;
    WDATA   = data;
    WSTRB   = strb;
    WVALID  = 1'b1;
    BREADY  = 1'b1;
    aw_done = 1'b0;
    w_done  = 1'b0;
    b_done  = 1'b0;
    aw_hold = 1'b0;
    w_hold  = 1'b0;
    b_hold  = 1'b0;
    #1;
    if (AWVALID && AWREADY) aw_hold = 1'b1;
    if (WVALID && WREADY)   w_hold  = 1'b1;

    while (!b_done) begin
      @(negedge ACLK);
      if (aw_hold) begin AWVALID = 1'b0; aw_hold = 1'b0; aw_done = 1'b1; end
      if (w_hold)  begin WVALID  = 1'b0; w_hold  = 1'b0; w_done  = 1'b1; end
      if (b_hold)  begin BREADY  = 1'b0; b_hold  = 1'b0; b_done  = 1'b1; end
      if (AWVALID && AWREADY) aw_hold = 1'b1;
      if (WVALID && WREADY)   w_hold  = 1'b1;
      if (BVALID && BREADY) begin
        resp   = BRESP;
        b_hold = 1'b1;
      end
    end

    BREADY = 1'b0;
    @(negedge ACLK);
  endtask

  // Write with AW and W arriving in a caller-selected order.
  task axi_write_order(
    input logic        aw_first,
    input logic [11:0] addr,
    input logic [31:0] data,
    input logic [3:0]  strb,
    output logic [1:0] resp
  );
    @(negedge ACLK);
    AWADDR  = addr;
    AWPROT  = 3'b0;
    AWVALID = aw_first;
    WDATA   = data;
    WSTRB   = strb;
    WVALID  = !aw_first;
    BREADY  = 1'b1;
    aw_done = 1'b0;
    w_done  = 1'b0;
    b_done  = 1'b0;
    aw_hold = 1'b0;
    w_hold  = 1'b0;
    b_hold  = 1'b0;
    #1;
    if (AWVALID && AWREADY) aw_hold = 1'b1;
    if (WVALID && WREADY)   w_hold  = 1'b1;

    while (!b_done) begin
      @(negedge ACLK);
      if (aw_hold) begin AWVALID = 1'b0; aw_hold = 1'b0; aw_done = 1'b1; end
      if (w_hold)  begin WVALID  = 1'b0; w_hold  = 1'b0; w_done  = 1'b1; end
      if (b_hold)  begin BREADY  = 1'b0; b_hold  = 1'b0; b_done  = 1'b1; end

      if (aw_first && aw_done && !w_done && !WVALID) WVALID = 1'b1;
      if (!aw_first && w_done && !aw_done && !AWVALID) AWVALID = 1'b1;

      if (AWVALID && AWREADY) aw_hold = 1'b1;
      if (WVALID && WREADY)   w_hold  = 1'b1;
      if (BVALID && BREADY) begin
        resp   = BRESP;
        b_hold = 1'b1;
      end
    end

    BREADY = 1'b0;
    @(negedge ACLK);
  endtask

  // Write with the response backpressured: BREADY stays low for four cycles
  // after BVALID appears, so the slave must hold BVALID and BRESP stable.
  task axi_write_bp(
    input  logic [11:0] addr,
    input  logic [31:0] data,
    input  logic [3:0]  strb,
    output logic [1:0]  resp,
    output logic        held_ok
  );
    integer n;
    @(negedge ACLK);
    AWADDR  = addr;
    AWPROT  = 3'b0;
    AWVALID = 1'b1;
    WDATA   = data;
    WSTRB   = strb;
    WVALID  = 1'b1;
    BREADY  = 1'b0;              // backpressure from the master side
    aw_hold = 1'b0;
    w_hold  = 1'b0;
    held_ok = 1'b1;
    #1;
    if (AWVALID && AWREADY) aw_hold = 1'b1;
    if (WVALID && WREADY)   w_hold  = 1'b1;

    while (!BVALID) begin
      @(negedge ACLK);
      if (aw_hold) begin AWVALID = 1'b0; aw_hold = 1'b0; end
      if (w_hold)  begin WVALID  = 1'b0; w_hold  = 1'b0; end
      if (AWVALID && AWREADY) aw_hold = 1'b1;
      if (WVALID && WREADY)   w_hold  = 1'b1;
    end

    resp = BRESP;
    for (n = 0; n < 4; n = n + 1) begin
      @(negedge ACLK);
      if (!BVALID || (BRESP !== resp)) held_ok = 1'b0;
    end

    BREADY = 1'b1;
    @(negedge ACLK);             // response completes on the edge in between
    BREADY  = 1'b0;
    AWVALID = 1'b0;
    WVALID  = 1'b0;
    @(negedge ACLK);
  endtask

  // Read with the response backpressured: RREADY stays low for four cycles
  // after RVALID appears, so RDATA and RRESP must stay stable.
  task axi_read_bp(
    input  logic [11:0] addr,
    output logic [31:0] data,
    output logic [1:0]  resp,
    output logic        held_ok
  );
    integer n;
    @(negedge ACLK);
    ARADDR  = addr;
    ARPROT  = 3'b0;
    ARVALID = 1'b1;
    RREADY  = 1'b0;
    ar_hold = 1'b0;
    held_ok = 1'b1;
    #1;
    if (ARVALID && ARREADY) ar_hold = 1'b1;

    while (!RVALID) begin
      @(negedge ACLK);
      if (ar_hold) begin ARVALID = 1'b0; ar_hold = 1'b0; end
      if (ARVALID && ARREADY) ar_hold = 1'b1;
    end

    data = RDATA;
    resp = RRESP;
    for (n = 0; n < 4; n = n + 1) begin
      @(negedge ACLK);
      if (!RVALID || (RDATA !== data) || (RRESP !== resp)) held_ok = 1'b0;
    end

    RREADY  = 1'b1;
    @(negedge ACLK);
    RREADY  = 1'b0;
    ARVALID = 1'b0;
    @(negedge ACLK);
  endtask

  // Read and write issued together: the slave must accept both and return one
  // response on each channel, in either order.
  task axi_concurrent(
    output logic [1:0]  bresp_o,
    output logic [1:0]  rresp_o,
    output logic [31:0] rdata_o
  );
    logic [1:0]  bs, rs;
    logic [31:0] rdv;
    logic        b_done_c, r_done_c;
    @(negedge ACLK);
    ARADDR  = ID;
    ARPROT  = 3'b0;
    ARVALID = 1'b1;
    AWADDR  = INT_EN;
    AWPROT  = 3'b0;
    AWVALID = 1'b1;
    WDATA   = 32'h0;
    WSTRB   = 4'b1111;
    WVALID  = 1'b1;
    BREADY  = 1'b1;
    RREADY  = 1'b1;
    aw_hold = 1'b0;
    w_hold  = 1'b0;
    ar_hold = 1'b0;
    b_done_c = 1'b0;
    r_done_c = 1'b0;
    bs = OKAY;
    rs = OKAY;
    #1;
    if (AWVALID && AWREADY) aw_hold = 1'b1;
    if (WVALID && WREADY)   w_hold  = 1'b1;
    if (ARVALID && ARREADY) ar_hold = 1'b1;

    while (!(b_done_c && r_done_c)) begin
      @(negedge ACLK);
      if (aw_hold) begin AWVALID = 1'b0; aw_hold = 1'b0; end
      if (w_hold)  begin WVALID  = 1'b0; w_hold  = 1'b0; end
      if (ar_hold) begin ARVALID = 1'b0; ar_hold = 1'b0; end
      if (AWVALID && AWREADY) aw_hold = 1'b1;
      if (WVALID && WREADY)   w_hold  = 1'b1;
      if (ARVALID && ARREADY) ar_hold = 1'b1;
      if (!b_done_c && BVALID && BREADY) begin
        bs = BRESP; b_done_c = 1'b1;
      end
      if (!r_done_c && RVALID && RREADY) begin
        rs = RRESP; rdv = RDATA; r_done_c = 1'b1;
      end
    end

    BREADY = 1'b0;
    RREADY = 1'b0;
    @(negedge ACLK);
    bresp_o = bs;
    rresp_o = rs;
    rdata_o = rdv;
  endtask

  task axi_read(
    input logic [11:0] addr,
    output logic [31:0] data,
    output logic [1:0]  resp
  );
    @(negedge ACLK);
    ARADDR  = addr;
    ARPROT  = 3'b0;
    ARVALID = 1'b1;
    RREADY  = 1'b1;
    ar_done = 1'b0;
    r_done  = 1'b0;
    ar_hold = 1'b0;
    r_hold  = 1'b0;
    #1;
    if (ARVALID && ARREADY) ar_hold = 1'b1;

    while (!r_done) begin
      @(negedge ACLK);
      if (ar_hold) begin ARVALID = 1'b0; ar_hold = 1'b0; ar_done = 1'b1; end
      if (r_hold)  begin RREADY  = 1'b0; r_hold  = 1'b0; r_done  = 1'b1; end
      if (ARVALID && ARREADY) ar_hold = 1'b1;
      if (RVALID && RREADY) begin
        data   = RDATA;
        resp   = RRESP;
        r_hold = 1'b1;
      end
    end

    RREADY = 1'b0;
    @(negedge ACLK);
  endtask

  task reset_axi();
    ARESETn = 1'b0;
    AWVALID = 1'b0;
    WVALID  = 1'b0;
    BREADY  = 1'b0;
    ARVALID = 1'b0;
    RREADY  = 1'b0;
    AWADDR  = 12'b0;
    WDATA   = 32'b0;
    WSTRB   = 4'b0;
    ARADDR  = 12'b0;
    AWPROT  = 3'b0;
    ARPROT  = 3'b0;
    drive_rx  = 1'b0;
    rxd_drive = 1'b1;
    repeat (10) @(posedge ACLK);
    ARESETn = 1'b1;
    repeat (20) @(posedge ACLK);
  endtask

  task poll_rx(output logic got_rx);
    wait_timeout = 200000;
    got_rx = 1'b0;
    st = 32'b0;
    while (wait_timeout > 0 && !got_rx) begin
      axi_read(STATUS, rd, rd_resp);
      st = rd;
      if (st[2]) got_rx = 1'b1;
      else wait_timeout = wait_timeout - 1;
    end
  endtask

  // Wait for the transmitter to become idle before changing configuration
  // or starting a new frame. The UART configuration is semi-static.
  task wait_tx_ready();
    wait_timeout = 200000;
    while (wait_timeout > 0) begin
      axi_read(STATUS, rd, rd_resp);
      if (rd[0]) wait_timeout = 0;
      else wait_timeout = wait_timeout - 1;
    end
  endtask

  // Drive a valid 8E1 frame on rxd with a caller-supplied parity bit.
  task send_rx_frame(input logic [7:0] data, input logic parity_bit);
    integer i;
    drive_rx  = 1'b1;
    rxd_drive = 1'b0;
    repeat (434) @(posedge ACLK);
    for (i = 0; i < 8; i = i + 1) begin
      rxd_drive = data[i];
      repeat (434) @(posedge ACLK);
    end
    rxd_drive = parity_bit;
    repeat (434) @(posedge ACLK);
    rxd_drive = 1'b1;
    repeat (434) @(posedge ACLK);
    drive_rx  = 1'b0;
    rxd_drive = 1'b1;
  endtask

  // Same frame as send_rx_frame, but the stop bit is held low for one bit
  // period so the receiver reports a framing error.
  task send_rx_bad_stop(input logic [7:0] data, input logic parity_bit);
    integer i;
    drive_rx  = 1'b1;
    rxd_drive = 1'b0;
    repeat (434) @(posedge ACLK);
    for (i = 0; i < 8; i = i + 1) begin
      rxd_drive = data[i];
      repeat (434) @(posedge ACLK);
    end
    rxd_drive = parity_bit;
    repeat (434) @(posedge ACLK);
    rxd_drive = 1'b0;
    repeat (434) @(posedge ACLK);
    drive_rx  = 1'b0;
    rxd_drive = 1'b1;
  endtask

  // ---------------------------------------------------------------------------
  // AXI4-Lite protocol monitor
  // ---------------------------------------------------------------------------
  logic        aw_seen, w_seen, ar_seen;
  logic        bvalid_d, bready_d, rvalid_d, rready_d;
  logic [31:0] rdata_d;
  logic [1:0]  bresp_d, rresp_d;

  always @(posedge ACLK) begin
    if (!ARESETn) begin
      aw_seen  <= 1'b0;
      w_seen   <= 1'b0;
      ar_seen  <= 1'b0;
      bvalid_d <= 1'b0;
      bready_d <= 1'b0;
      rvalid_d <= 1'b0;
      rready_d <= 1'b0;
      rdata_d  <= 32'b0;
      bresp_d  <= OKAY;
      rresp_d  <= OKAY;
    end else begin
      if (bvalid_d && !bready_d && !BVALID) begin
        $display("AXI PROTOCOL ERROR: BVALID dropped without BREADY at %0t", $time);
        axi_errors = axi_errors + 1;
      end
      if (rvalid_d && !rready_d && !RVALID) begin
        $display("AXI PROTOCOL ERROR: RVALID dropped without RREADY at %0t", $time);
        axi_errors = axi_errors + 1;
      end
      if (BVALID && !(aw_seen && w_seen)) begin
        $display("AXI PROTOCOL ERROR: BVALID before AW and W at %0t", $time);
        axi_errors = axi_errors + 1;
      end
      if (RVALID && !ar_seen) begin
        $display("AXI PROTOCOL ERROR: RVALID before AR at %0t", $time);
        axi_errors = axi_errors + 1;
      end
      if (BVALID && (BRESP !== OKAY) && (BRESP !== SLVERR)) begin
        $display("AXI PROTOCOL ERROR: bad BRESP at %0t", $time);
        axi_errors = axi_errors + 1;
      end
      if (RVALID && (RRESP !== OKAY) && (RRESP !== SLVERR)) begin
        $display("AXI PROTOCOL ERROR: bad RRESP at %0t", $time);
        axi_errors = axi_errors + 1;
      end
      if (rvalid_d && !rready_d && RVALID &&
          ((RDATA !== rdata_d) || (RRESP !== rresp_d))) begin
        $display("AXI PROTOCOL ERROR: read data changed while waiting at %0t", $time);
        axi_errors = axi_errors + 1;
      end
      if ((AWREADY !== 1'b0 && AWREADY !== 1'b1) ||
          (WREADY  !== 1'b0 && WREADY  !== 1'b1) ||
          (ARREADY !== 1'b0 && ARREADY !== 1'b1) ||
          (BVALID  !== 1'b0 && BVALID  !== 1'b1) ||
          (RVALID  !== 1'b0 && RVALID  !== 1'b1)) begin
        $display("AXI PROTOCOL ERROR: unknown READY/VALID at %0t", $time);
        axi_errors = axi_errors + 1;
      end

      if (AWVALID && AWREADY) aw_seen <= 1'b1;
      if (WVALID && WREADY)   w_seen  <= 1'b1;
      if (BVALID && BREADY) begin
        aw_seen <= 1'b0;
        w_seen  <= 1'b0;
      end
      if (ARVALID && ARREADY) ar_seen <= 1'b1;
      if (RVALID && RREADY)   ar_seen <= 1'b0;

      bvalid_d <= BVALID;
      bready_d <= BREADY;
      rvalid_d <= RVALID;
      rready_d <= RREADY;
      rdata_d  <= RDATA;
      bresp_d  <= BRESP;
      rresp_d  <= RRESP;
    end
  end

  initial begin
    $dumpfile("tb_uart_axi.vcd");
    $dumpvars(0, tb_uart_axi);
  end

  initial begin
    pass_cnt = 0;
    fail_cnt = 0;
    test_num = 1;
    axi_errors = 0;

    $display("=== AXI4-LITE UART WRAPPER TEST ===");
    reset_axi();

    // --- ID and reset values ---
    axi_read(ID, rd, rd_resp);
    check((rd == 32'h5541_5254) && (rd_resp == OKAY));
    axi_read(BAUD_DIV, rd, rd_resp);
    check((rd[15:0] == 16'd434) && (rd_resp == OKAY));
    axi_read(FORMAT, rd, rd_resp);
    check((rd[6:0] == 7'h03) && (rd_resp == OKAY));
    axi_read(INT_EN, rd, rd_resp);
    check((rd[2:0] == 3'd0) && (rd_resp == OKAY));

    // --- WSTRB byte writes to BAUD_DIV ---
    axi_write(BAUD_DIV, 32'h0000_0034, 4'b0001, wr_resp);
    check(wr_resp == OKAY);
    axi_read(BAUD_DIV, rd, rd_resp);
    check((rd[15:0] == 16'h0134) && (rd_resp == OKAY));

    axi_write(BAUD_DIV, 32'h0000_0200, 4'b0010, wr_resp);
    check(wr_resp == OKAY);
    axi_read(BAUD_DIV, rd, rd_resp);
    check((rd[15:0] == 16'h0234) && (rd_resp == OKAY));

    axi_write(BAUD_DIV, 32'h0000_01B2, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    axi_read(BAUD_DIV, rd, rd_resp);
    check(rd[15:0] == 16'd434);

    // --- FORMAT: 8 data, even parity, 1 stop ---
    axi_write(FORMAT, 32'h0000_000B, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    axi_read(FORMAT, rd, rd_resp);
    check(rd[6:0] == 7'h0B);

    // --- Normal 8E1 loopback ---
    axi_write(TXDATA, 32'h0000_0055, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    poll_rx(found);
    check(found && st[2]);
    check(!st[4] && !st[5] && !st[6] && !st[7]);
    axi_read(STATUS, rd, rd_resp);
    check(rd[2] == 1'b1);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'h55);
    axi_read(STATUS, rd, rd_resp);
    check(rd[2] == 1'b0);

    wait_tx_ready();

    // --- 5-bit data path ---
    axi_write(FORMAT, 32'h0000_0000, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    axi_write(TXDATA, 32'h0000_001F, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    poll_rx(found);
    check(found);
    check(!st[4] && !st[5]);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'h1F);

    wait_tx_ready();

    // --- Back-to-back TX writes: the FIFO absorbs the second byte, so the
    //     second response completes without waiting for the line ---
    axi_write(FORMAT, 32'h0000_000B, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    t0 = $realtime;
    axi_write(TXDATA, 32'h0000_0000, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    t1 = $realtime;
    axi_write(TXDATA, 32'h0000_00FF, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    t2 = $realtime;
    check((t2 - t1) < 1000.0);

    poll_rx(found);
    check(found);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'h00);
    poll_rx(found);
    check(found);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'hFF);
    axi_read(STATUS, rd, rd_resp);
    check(rd[6] == 1'b0);

    wait_tx_ready();

    // --- FIFO burst: queued bytes without stalling the AXI bus ---
    // A slow line rate makes the FIFO visibly fill while the bus keeps moving.
    axi_write(BAUD_DIV, 32'd5208, 4'b1111, wr_resp);
    axi_write(TXDATA, 32'h0000_00A1, 4'b1111, wr_resp);
    axi_write(TXDATA, 32'h0000_00B2, 4'b1111, wr_resp);
    axi_write(TXDATA, 32'h0000_00C3, 4'b1111, wr_resp);
    axi_write(TXDATA, 32'h0000_00D4, 4'b1111, wr_resp);
    axi_read(FIFO_STATUS, rd, rd_resp);
    check(rd[4:0] >= 5'd2);          // bytes still queued for the wire

    poll_rx(found);
    axi_read(RXDATA, rd, rd_resp);
    check(found && (rd[7:0] == 8'hA1));
    poll_rx(found);
    axi_read(RXDATA, rd, rd_resp);
    check(found && (rd[7:0] == 8'hB2));
    poll_rx(found);
    axi_read(RXDATA, rd, rd_resp);
    check(found && (rd[7:0] == 8'hC3));
    poll_rx(found);
    axi_read(RXDATA, rd, rd_resp);
    check(found && (rd[7:0] == 8'hD4));

    // Watermark register readback (both halves written with 4'b0011).
    axi_write(FIFO_WMARK, 32'h0000_0201, 4'b0011, wr_resp);
    axi_read(FIFO_WMARK, rd, rd_resp);
    check(rd == 32'h0000_0201);

    // Restore the default line rate and watermarks for the remaining tests.
    axi_write(BAUD_DIV, 32'd434, 4'b1111, wr_resp);
    axi_write(FIFO_WMARK, 32'h0000_0100, 4'b0011, wr_resp);
    repeat (10) @(posedge ACLK);

    // --- RX interrupt through INT_EN ---
    axi_write(INT_EN, 32'h0000_0001, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    axi_write(TXDATA, 32'h0000_005A, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    poll_rx(found);
    check(found);
    check(st[8] == 1'b1);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'h5A);
    axi_read(STATUS, rd, rd_resp);
    check(rd[8] == 1'b0);

    wait_tx_ready();

    // --- Parity error, W1C clear, and error interrupt ---
    axi_write(INT_EN, 32'h0000_0004, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    axi_write(FORMAT, 32'h0000_000B, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    axi_write(ERROR, 32'h0000_000F, 4'b1111, wr_resp);
    check(wr_resp == OKAY);

    send_rx_frame(8'h55, 1'b1);  // 0x55 has even parity 0; send 1
    poll_rx(found);
    check(found);
    check(st[5] == 1'b1);
    check(st[8] == 1'b1);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'h55);
    axi_read(ERROR, rd, rd_resp);
    check(rd[1] == 1'b1);
    axi_write(ERROR, 32'h0000_0002, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    axi_read(ERROR, rd, rd_resp);
    check(rd[7:0] == 8'h00);
    axi_read(STATUS, rd, rd_resp);
    check(rd[8] == 1'b0);

    // --- SLVERR for unmapped and misaligned accesses ---
    axi_read(12'h100, rd, rd_resp);
    check((rd_resp == SLVERR) && (rd == 32'h0));
    axi_write(12'h100, 32'h0000_0001, 4'b1111, wr_resp);
    check(wr_resp == SLVERR);
    axi_read(12'h001, rd, rd_resp);
    check(rd_resp == SLVERR);
    axi_write(12'h001, 32'h0000_0001, 4'b1111, wr_resp);
    check(wr_resp == SLVERR);

    // --- AW-before-W and W-before-AW ordering ---
    wait_tx_ready();
    axi_write_order(1'b1, TXDATA, 32'h0000_00A5, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    poll_rx(found);
    check(found);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'hA5);

    axi_write_order(1'b0, TXDATA, 32'h0000_005A, 4'b1111, wr_resp);
    check(wr_resp == OKAY);
    poll_rx(found);
    check(found);
    axi_read(RXDATA, rd, rd_resp);
    check(rd[7:0] == 8'h5A);

    // --- Per-bit W1C error clearing ---
    // A parity error and a framing error accumulate independently.
    send_rx_frame(8'h55, 1'b1);       // wrong parity -> parity error
    repeat (20) @(posedge ACLK);
    send_rx_bad_stop(8'h55, 1'b0);    // correct parity, low stop -> framing
    repeat (20) @(posedge ACLK);
    axi_read(ERROR, rd, rd_resp);
    check(rd[3:0] == 4'b0011);
    axi_read(RXDATA, rd, rd_resp);    // drain the parity-error byte
    axi_read(RXDATA, rd, rd_resp);    // drain the framing-error byte
    axi_write(ERROR, 32'h0000_0001, 4'b0001, wr_resp);
    axi_read(ERROR, rd, rd_resp);
    check(rd[3:0] == 4'b0010);        // clearing framing leaves parity set
    axi_write(ERROR, 32'h0000_0002, 4'b0001, wr_resp);
    axi_read(ERROR, rd, rd_resp);
    check(rd[3:0] == 4'b0000);

    // --- Response backpressure and concurrent read/write ---
    axi_write_bp(INT_EN, 32'h0000_0000, 4'b1111, wr_resp, held_ok);
    check(held_ok && (wr_resp == OKAY));
    axi_read_bp(ID, rd, rd_resp, held_ok);
    check(held_ok && (rd_resp == OKAY) && (rd == 32'h5541_5254));
    axi_concurrent(wr_resp, rd_resp, rd);
    check((wr_resp == OKAY) && (rd_resp == OKAY) && (rd == 32'h5541_5254));

    // --- Protocol monitor ---
    check(axi_errors == 0);

    $display("=== AXI4-LITE TEST RESULTS: %0d PASS, %0d FAIL ===",
             pass_cnt, fail_cnt);
    if (fail_cnt > 0)
      $fatal(1, "tb_uart_axi: %0d failures", fail_cnt);
    $finish;
  end

  initial begin
    #10_000_000;
    $fatal(1, "tb_uart_axi: simulation timeout");
  end

endmodule : tb_uart_axi
