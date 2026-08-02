// ============================================================
// Simple synchronous FIFO (1-clock), fall-through rvalid
// - wvalid/wready, rvalid/rready
// - Parameterizable WIDTH/DEPTH
// - No async read: data output is registered combinationally from mem[rd_ptr]
//   (common for FPGA inference). Good enough for AXIS buffering.
// ============================================================
module simple_fifo #(
  parameter int WIDTH = 8,
  parameter int DEPTH = 16
)(
  input              clock,
  input              reset,

  input              wvalid,
  output logic       wready,
  input  [WIDTH-1:0] wdata,

  output logic       rvalid,
  input              rready,
  output logic [WIDTH-1:0] rdata
);

  localparam int AW = (DEPTH <= 2) ? 1 :
                      (DEPTH <= 4) ? 2 :
                      (DEPTH <= 8) ? 3 :
                      (DEPTH <= 16) ? 4 :
                      (DEPTH <= 32) ? 5 :
                      (DEPTH <= 64) ? 6 :
                      (DEPTH <= 128) ? 7 :
                      (DEPTH <= 256) ? 8 : 9;

  logic [WIDTH-1:0] mem [0:DEPTH-1];
  logic [AW-1:0] wr_ptr, rd_ptr;
  logic [AW:0]   count;

  wire push = wvalid & wready;
  wire pop  = rvalid & rready;

  assign wready = (count != DEPTH); // <
  assign rvalid = (count != 0); // >

  // Read data (fall-through style)
  always_comb begin
    rdata = mem[rd_ptr];
  end

  always_ff @(posedge clock) begin
    if (reset) begin
      wr_ptr <= '0;
      rd_ptr <= '0;
      count  <= '0;
    end else begin
      // push
      if (push) begin
        mem[wr_ptr] <= wdata;
        wr_ptr <= (wr_ptr == DEPTH-1) ? '0 : (wr_ptr + 1'b1);
      end

      // pop
      if (pop) begin
        rd_ptr <= (rd_ptr == DEPTH-1) ? '0 : (rd_ptr + 1'b1);
      end

      // count update
      case ({push,pop})
        2'b10: count <= count + 1'b1;
        2'b01: count <= count - 1'b1;
        default: count <= count;
      endcase
    end
  end

endmodule

