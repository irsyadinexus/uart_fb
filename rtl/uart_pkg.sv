//==============================================================================
// uart_pkg.sv
// UART Controller Package - Parameters, typedefs, and constants
//
// This package defines the parameters and types used by the UART transmitter
// and receiver modules for a fully synthesizable BMC UART controller.
//==============================================================================

`timescale 1ns / 1ps

package uart_pkg;

  // ---------------------------------------------------------------------------
  // UART Frame Configuration Encodings
  // ---------------------------------------------------------------------------

  // Parity type encoding
  typedef enum logic [1:0] {
    PARITY_NONE = 2'b00,
    PARITY_EVEN = 2'b01,
    PARITY_ODD  = 2'b10
  } parity_t;

  // Stop bit configuration encoding
  // Value maps to number of stop bit periods:
  //   00 = 1 stop bit
  //   01 = 1.5 stop bits
  //   10 = 2 stop bits
  //   11 = reserved (treated as 1)
  typedef enum logic [1:0] {
    STOP_1   = 2'b00,
    STOP_1_5 = 2'b01,
    STOP_2   = 2'b10
  } stop_bits_t;

  // Data bits encoding (offset by 5)
  //   000 = 5 data bits
  //   001 = 6 data bits
  //   010 = 7 data bits
  //   011 = 8 data bits
  //   >3  = clamped to 8
  typedef enum logic [2:0] {
    DATA_BITS_5 = 3'b000,
    DATA_BITS_6 = 3'b001,
    DATA_BITS_7 = 3'b010,
    DATA_BITS_8 = 3'b011
  } data_bits_t;

  // ---------------------------------------------------------------------------
  // TX FSM States
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    TX_IDLE      = 3'b000,
    TX_START     = 3'b001,
    TX_DATA      = 3'b010,
    TX_PARITY    = 3'b011,
    TX_STOP      = 3'b100,
    TX_STOP_HALF = 3'b101   // Trailing half stop bit for 1.5-stop framing
  } tx_state_t;

  // ---------------------------------------------------------------------------
  // RX FSM States
  // ---------------------------------------------------------------------------
  typedef enum logic [3:0] {
    RX_IDLE        = 4'b0000,
    RX_START_SYNC  = 4'b0001,  // Wait for falling edge, glitch filter
    RX_START_WAIT  = 4'b0010,  // Wait half-bit to center of start bit
    RX_DATA        = 4'b0011,  // Sample data bits
    RX_PARITY      = 4'b0100,  // Sample parity bit
    RX_STOP        = 4'b0101,  // Sample first stop bit
    RX_DONE        = 4'b0110   // Byte complete, output data
  } rx_state_t;

  // ---------------------------------------------------------------------------
  // UART Protocol Constants
  // ---------------------------------------------------------------------------

  // Number of oversampling clock ticks per bit period (16x)
  parameter int OVERSAMPLE_RATIO = 16;

  // Half-bit period in oversample ticks (for center alignment)
  parameter int HALF_BIT_TICKS   = OVERSAMPLE_RATIO / 2;

  // Number of bits to delay for metastability synchronizer
  parameter int SYNC_STAGES = 2;

  // ---------------------------------------------------------------------------
  // FIFO Sizing
  // ---------------------------------------------------------------------------

  // Depth of the TX and RX byte queues.
  parameter int FIFO_DEPTH   = 16;
  // Width needed to hold a count in [0, FIFO_DEPTH] (5 bits for depth 16).
  parameter int FIFO_COUNT_W = $clog2(FIFO_DEPTH + 1);

  // ---------------------------------------------------------------------------
  // Register Map (word indices = address[11:2])
  // ---------------------------------------------------------------------------
  // These constants are consumed by the bus wrappers only, so a core-only top
  // legitimately leaves them unused.
  /* verilator lint_off UNUSEDPARAM */
  // Shared by the APB and AXI wrappers so the map is defined in one place.
  localparam logic [9:0] REG_RXDATA      = 10'h000;
  localparam logic [9:0] REG_TXDATA      = 10'h001;
  localparam logic [9:0] REG_STATUS      = 10'h002;
  localparam logic [9:0] REG_INT_EN      = 10'h003;
  localparam logic [9:0] REG_BAUD_DIV    = 10'h004;
  localparam logic [9:0] REG_FORMAT      = 10'h005;
  localparam logic [9:0] REG_ERROR       = 10'h006;
  localparam logic [9:0] REG_ID          = 10'h007;
  localparam logic [9:0] REG_FIFO_WMARK  = 10'h008;
  localparam logic [9:0] REG_FIFO_STATUS = 10'h009;

  // Identification register value ("UART")
  localparam logic [31:0] UART_ID = 32'h5541_5254;

  // Bus response encodings (APB PSLVERR / AXI RRESP,BRESP share these)
  localparam logic [1:0] RESP_OKAY   = 2'b00;
  localparam logic [1:0] RESP_SLVERR = 2'b10;
  /* verilator lint_on UNUSEDPARAM */

endpackage : uart_pkg
