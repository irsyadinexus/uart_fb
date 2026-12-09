//==============================================================================
// uart_fifo.sv
// First-Word-Fall-Through Byte Queue
//
// dout always shows the head of the queue, so a consumer may read the data on
// the same cycle it asserts `pop`. The queue shifts on pop, which costs a
// small amount of power per dequeue but removes the read-side latency and the
// read/write pointer comparison entirely.
//
//   push, !full  -> enqueue din at the tail
//   pop,  !empty -> dequeue the head (shifting the rest down)
//   push && pop  -> both (count unchanged)
//
// A push while full is silently dropped. The uart_top glue never pushes when
// full, so no data is lost there.
//==============================================================================

`timescale 1ns / 1ps

/* verilator lint_off IMPORTSTAR */
import uart_pkg::*;
/* verilator lint_on IMPORTSTAR */

module uart_fifo #(
  parameter int DEPTH = FIFO_DEPTH,
  parameter int DW    = 8
) (
  input  logic                      clk,
  input  logic                      rst_n,

  input  logic                      push,
  input  logic                      pop,
  input  logic [DW-1:0]             din,
  output logic [DW-1:0]             dout,

  output logic                      full,
  output logic                      empty,
  output logic [$clog2(DEPTH+1)-1:0] count
);

  localparam int CW = $clog2(DEPTH + 1);
  localparam int AW = $clog2(DEPTH);      // array index width

  logic [DW-1:0] mem [0:DEPTH-1];
  logic [CW-1:0] count_q;

  assign count  = count_q;
  assign full   = (count_q == CW'(DEPTH));
  assign empty  = (count_q == '0);
  assign dout   = mem[0];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      count_q <= '0;
      for (int i = 0; i < DEPTH; i++) mem[i] <= '0;
    end else begin
      // Plain case: no `unique` so an unexpected encoding simply holds state.
      case ({push && !full, pop && !empty})
        2'b10: begin  // push only
          mem[count_q[AW-1:0]] <= din;
          count_q      <= count_q + 1'b1;
        end
        2'b01: begin  // pop only
          for (int i = 0; i < DEPTH - 1; i++) mem[i] <= mem[i + 1];
          mem[DEPTH-1] <= '0;
          count_q      <= count_q - 1'b1;
        end
        2'b11: begin  // simultaneous push and pop
          for (int i = 0; i < DEPTH - 1; i++) mem[i] <= mem[i + 1];
          // The later nonblocking write overrides the shift at that index.
          mem[count_q[AW-1:0] - 1'b1] <= din;
        end
        default: ;    // empty/full/no-op: hold
      endcase
    end
  end

endmodule : uart_fifo
