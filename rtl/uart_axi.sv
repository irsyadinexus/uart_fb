//==============================================================================
// uart_axi.sv
// AXI4-Lite slave wrapper for the BMC UART controller
//
// Register map (32-bit word accesses, 4 KB window):
//   0x000  RXDATA      RO  [7:0] received byte. A read consumes the byte.
//   0x004  TXDATA      WO  [7:0] transmit byte. The write response waits for
//                          tx_ready.
//   0x008  STATUS      RO  [0] tx_ready   [1] tx_busy
//                          [2] rx_valid   [3] rx_busy
//                          [4] framing    [5] parity
//                          [6] overrun    [7] break
//                          [8] irq
//   0x00C  INT_EN      RW  [0] rx   [1] tx   [2] err
//   0x010  BAUD_DIV    RW  [15:0] baud divisor
//   0x014  FORMAT      RW  [2:0] data bits (0=5 ... 3=8)
//                          [4:3] parity (0=none, 1=even, 2=odd)
//                          [6:5] stop bits (0=1, 1=1.5, 2=2)
//   0x018  ERROR_CLR   W1C [3:0] framing/parity/overrun/break
//                          A read returns the error flags. A write with any
//                          error bit set clears all UART error flags.
//   0x01C  ID          RO  0x55415254 ("UART")
//
// AXI4-Lite behavior:
//   - One outstanding write and one outstanding read.
//   - AW and W are accepted independently and in any order.
//   - AWREADY, WREADY, and ARREADY do not depend combinationally on VALID.
//   - BVALID and RVALID do not depend combinationally on BREADY and RREADY.
//   - WSTRB is honored. AWPROT and ARPROT are accepted and ignored.
//   - Unmapped or misaligned accesses return SLVERR.
//==============================================================================

`timescale 1ns / 1ps

/* verilator lint_off IMPORTSTAR */
import uart_pkg::*;
/* verilator lint_on IMPORTSTAR */

module uart_axi #(
  parameter int CLK_FREQ = 50_000_000
) (
  // ---------------------------------------------------------------------------
  // AXI4-Lite Global Signals
  // ---------------------------------------------------------------------------
  input  logic        ACLK,
  input  logic        ARESETn,

  // ---------------------------------------------------------------------------
  // Write Address Channel
  // ---------------------------------------------------------------------------
  input  logic [11:0] AWADDR,
  /* verilator lint_off UNUSEDSIGNAL */
  input  logic [2:0]  AWPROT,
  /* verilator lint_on UNUSEDSIGNAL */
  input  logic        AWVALID,
  output logic        AWREADY,

  // ---------------------------------------------------------------------------
  // Write Data Channel
  // ---------------------------------------------------------------------------
  /* verilator lint_off UNUSEDSIGNAL */
  input  logic [31:0] WDATA,
  input  logic [3:0]  WSTRB,
  /* verilator lint_on UNUSEDSIGNAL */
  input  logic        WVALID,
  output logic        WREADY,

  // ---------------------------------------------------------------------------
  // Write Response Channel
  // ---------------------------------------------------------------------------
  output logic [1:0]  BRESP,
  output logic        BVALID,
  input  logic        BREADY,

  // ---------------------------------------------------------------------------
  // Read Address Channel
  // ---------------------------------------------------------------------------
  input  logic [11:0] ARADDR,
  /* verilator lint_off UNUSEDSIGNAL */
  input  logic [2:0]  ARPROT,
  /* verilator lint_on UNUSEDSIGNAL */
  input  logic        ARVALID,
  output logic        ARREADY,

  // ---------------------------------------------------------------------------
  // Read Data Channel
  // ---------------------------------------------------------------------------
  output logic [31:0] RDATA,
  output logic [1:0]  RRESP,
  output logic        RVALID,
  input  logic        RREADY,

  // ---------------------------------------------------------------------------
  // UART Serial Interface
  // ---------------------------------------------------------------------------
  output logic        txd,
  input  logic        rxd
);

  localparam logic [1:0] RESP_OKAY   = 2'b00;
  localparam logic [1:0] RESP_SLVERR = 2'b10;

  localparam logic [9:0] REG_RXDATA   = 10'h000;
  localparam logic [9:0] REG_TXDATA   = 10'h001;
  localparam logic [9:0] REG_STATUS   = 10'h002;
  localparam logic [9:0] REG_INT_EN   = 10'h003;
  localparam logic [9:0] REG_BAUD_DIV = 10'h004;
  localparam logic [9:0] REG_FORMAT   = 10'h005;
  localparam logic [9:0] REG_ERROR    = 10'h006;
  localparam logic [9:0] REG_ID       = 10'h007;

  localparam logic [31:0] UART_ID = 32'h5541_5254;  // "UART"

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
  logic       clr_errors;

  // ---------------------------------------------------------------------------
  // Configuration Registers
  // ---------------------------------------------------------------------------
  logic [15:0] cfg_baud_div_reg;
  logic [2:0]  cfg_data_bits_reg;
  logic [1:0]  cfg_parity_reg;
  logic [1:0]  cfg_stop_bits_reg;
  logic [2:0]  int_en_reg;

  // ---------------------------------------------------------------------------
  // AXI Write State
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    WR_IDLE = 2'b00,
    WR_EXEC = 2'b01,
    WR_RESP = 2'b10
  } wr_state_t;

  wr_state_t wr_state;

  logic        aw_pending;
  logic        w_pending;
  logic [11:0] awaddr_reg;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [31:0] wdata_reg;
  logic [3:0]  wstrb_reg;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [1:0]  bresp_reg;

  // ---------------------------------------------------------------------------
  // AXI Read State
  // ---------------------------------------------------------------------------
  typedef enum logic {
    RD_IDLE = 1'b0,
    RD_RESP = 1'b1
  } rd_state_t;

  rd_state_t   rd_state;
  logic [31:0] rdata_reg;
  logic [1:0]  rresp_reg;

  // ---------------------------------------------------------------------------
  // Read/Write Address Decode
  // ---------------------------------------------------------------------------
  wire [9:0] wr_word     = awaddr_reg[11:2];
  wire       wr_addr_ok  = (awaddr_reg[1:0] == 2'b00) && (wr_word <= REG_ID);
  wire [9:0] rd_word     = ARADDR[11:2];
  wire       rd_addr_ok  = (ARADDR[1:0] == 2'b00) && (rd_word <= REG_ID);

  // ---------------------------------------------------------------------------
  // Write Channel Handshakes
  // ---------------------------------------------------------------------------
  assign AWREADY = (wr_state == WR_IDLE) && !aw_pending;
  assign WREADY  = (wr_state == WR_IDLE) && !w_pending;

  wire aw_hs = AWVALID && AWREADY;
  wire w_hs  = WVALID  && WREADY;

  // ---------------------------------------------------------------------------
  // TXDATA Write
  // ---------------------------------------------------------------------------
  // The write response waits until the UART is ready. tx_valid is asserted
  // for the one cycle in which the write executes.
  wire tx_write = (wr_state == WR_EXEC) && wr_addr_ok &&
                  (wr_word == REG_TXDATA) && wstrb_reg[0];
  wire tx_wait  = tx_write && !tx_ready;

  assign tx_data  = wdata_reg[7:0];
  assign tx_valid = tx_write && tx_ready;

  // ---------------------------------------------------------------------------
  // Error Clear
  // ---------------------------------------------------------------------------
  assign clr_errors = (wr_state == WR_EXEC) && wr_addr_ok &&
                      (wr_word == REG_ERROR) && wstrb_reg[0] &&
                      (|wdata_reg[3:0]);

  // ---------------------------------------------------------------------------
  // Read Data and Response Decode
  // ---------------------------------------------------------------------------
  function logic [31:0] read_data(input logic [11:0] addr);
    logic [9:0] word;
    word = addr[11:2];
    read_data = 32'b0;
    if (addr[1:0] == 2'b00) begin
      case (word)
        REG_RXDATA:   read_data = rx_valid ? {24'b0, rx_data} : 32'b0;
        REG_TXDATA:   read_data = 32'b0;
        REG_STATUS:   read_data = {23'b0, irq, break_detect, overrun_error,
                                   parity_error, framing_error, rx_busy,
                                   rx_valid, tx_busy, tx_ready};
        REG_INT_EN:   read_data = {29'b0, int_en_reg};
        REG_BAUD_DIV: read_data = {16'b0, cfg_baud_div_reg};
        REG_FORMAT:   read_data = {25'b0, cfg_stop_bits_reg, cfg_parity_reg,
                                   cfg_data_bits_reg};
        REG_ERROR:    read_data = {28'b0, break_detect, overrun_error,
                                   parity_error, framing_error};
        REG_ID:       read_data = UART_ID;
        default:      read_data = 32'b0;
      endcase
    end
  endfunction

  function logic [1:0] read_resp(input logic [11:0] addr);
    if ((addr[1:0] != 2'b00) || (addr[11:2] > REG_ID))
      read_resp = RESP_SLVERR;
    else
      read_resp = RESP_OKAY;
  endfunction

  // ---------------------------------------------------------------------------
  // RXDATA Read Side Effect
  // ---------------------------------------------------------------------------
  assign rx_ready = (rd_state == RD_IDLE) && ARVALID && rd_addr_ok &&
                    (rd_word == REG_RXDATA) && rx_valid;

  // ---------------------------------------------------------------------------
  // Read Channel
  // ---------------------------------------------------------------------------
  assign ARREADY = (rd_state == RD_IDLE);
  assign RVALID  = (rd_state == RD_RESP);
  assign RDATA   = rdata_reg;
  assign RRESP   = rresp_reg;

  always_ff @(posedge ACLK or negedge ARESETn) begin
    if (!ARESETn) begin
      rd_state  <= RD_IDLE;
      rdata_reg <= 32'b0;
      rresp_reg <= RESP_OKAY;
    end else begin
      case (rd_state)
        RD_IDLE: begin
          if (ARVALID) begin
            rd_state  <= RD_RESP;
            rdata_reg <= read_data(ARADDR);
            rresp_reg <= read_resp(ARADDR);
          end
        end
        RD_RESP: begin
          if (RREADY) rd_state <= RD_IDLE;
        end
        default: rd_state <= RD_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Write State Machine
  // ---------------------------------------------------------------------------
  always_ff @(posedge ACLK or negedge ARESETn) begin
    if (!ARESETn) begin
      wr_state    <= WR_IDLE;
      aw_pending  <= 1'b0;
      w_pending   <= 1'b0;
      awaddr_reg  <= 12'b0;
      wdata_reg   <= 32'b0;
      wstrb_reg   <= 4'b0;
      bresp_reg   <= RESP_OKAY;
    end else begin
      case (wr_state)
        WR_IDLE: begin
          if (aw_hs) begin
            awaddr_reg <= AWADDR;
            aw_pending <= 1'b1;
          end
          if (w_hs) begin
            wdata_reg <= WDATA;
            wstrb_reg <= WSTRB;
            w_pending <= 1'b1;
          end
          if ((aw_pending || aw_hs) && (w_pending || w_hs)) begin
            wr_state   <= WR_EXEC;
            aw_pending <= 1'b0;
            w_pending  <= 1'b0;
          end
        end
        WR_EXEC: begin
          if (!tx_wait) begin
            wr_state  <= WR_RESP;
            bresp_reg <= wr_addr_ok ? RESP_OKAY : RESP_SLVERR;
          end
        end
        WR_RESP: begin
          if (BREADY) wr_state <= WR_IDLE;
        end
        default: wr_state <= WR_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Write Response
  // ---------------------------------------------------------------------------
  assign BVALID = (wr_state == WR_RESP);
  assign BRESP  = bresp_reg;

  // ---------------------------------------------------------------------------
  // Configuration Register Updates
  // ---------------------------------------------------------------------------
  always_ff @(posedge ACLK or negedge ARESETn) begin
    if (!ARESETn) begin
      cfg_baud_div_reg  <= 16'd434;  // 115200 baud at 50 MHz
      cfg_data_bits_reg <= 3'd3;     // 8 data bits
      cfg_parity_reg    <= 2'd0;     // none
      cfg_stop_bits_reg <= 2'd0;     // 1 stop bit
      int_en_reg        <= 3'd0;     // all interrupts disabled
    end else if ((wr_state == WR_EXEC) && !tx_wait && wr_addr_ok) begin
      case (wr_word)
        REG_BAUD_DIV: begin
          if (wstrb_reg[0]) cfg_baud_div_reg[7:0]  <= wdata_reg[7:0];
          if (wstrb_reg[1]) cfg_baud_div_reg[15:8] <= wdata_reg[15:8];
        end
        REG_FORMAT: begin
          if (wstrb_reg[0]) begin
            cfg_data_bits_reg <= (wdata_reg[2:0] > 3'd3) ? 3'd3 : wdata_reg[2:0];
            cfg_parity_reg    <= (wdata_reg[4:3] == 2'd3) ? 2'd0 : wdata_reg[4:3];
            cfg_stop_bits_reg <= (wdata_reg[6:5] == 2'd3) ? 2'd0 : wdata_reg[6:5];
          end
        end
        REG_INT_EN: begin
          if (wstrb_reg[0]) int_en_reg <= wdata_reg[2:0];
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
    .clk             (ACLK),
    .rst_n           (ARESETn),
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
    .txd             (txd),
    .rxd             (rxd)
  );

endmodule : uart_axi
