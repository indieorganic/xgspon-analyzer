module xgspon_olt_dma128 #(
  parameter integer ADDR_WIDTH = 40,
  parameter integer ID_WIDTH = 4,
  parameter integer MAX_BURST_BEATS = 16
) (
  input  wire                  aclk,
  input  wire                  aresetn,
  input  wire                  tx_start,
  input  wire [63:0]           tx_address,
  input  wire [31:0]           tx_length_bytes,
  output reg                   tx_busy,
  output reg                   tx_done,
  input  wire                  rx_start,
  input  wire [63:0]           rx_address,
  input  wire [31:0]           rx_length_bytes,
  output reg                   rx_busy,
  output reg                   rx_done,
  output reg                   dma_error,

  output wire [127:0]          m_axis_tx_tdata,
  output wire [15:0]           m_axis_tx_tkeep,
  output wire                  m_axis_tx_tlast,
  output wire                  m_axis_tx_tvalid,
  input  wire                  m_axis_tx_tready,
  input  wire [127:0]          s_axis_rx_tdata,
  input  wire [15:0]           s_axis_rx_tkeep,
  input  wire                  s_axis_rx_tlast,
  input  wire                  s_axis_rx_tvalid,
  output wire                  s_axis_rx_tready,

  output wire [ID_WIDTH-1:0]   m_axi_awid,
  output reg  [ADDR_WIDTH-1:0] m_axi_awaddr,
  output reg  [7:0]            m_axi_awlen,
  output wire [2:0]            m_axi_awsize,
  output wire [1:0]            m_axi_awburst,
  output reg                   m_axi_awvalid,
  input  wire                  m_axi_awready,
  output wire [127:0]          m_axi_wdata,
  output wire [15:0]           m_axi_wstrb,
  output wire                  m_axi_wlast,
  output wire                  m_axi_wvalid,
  input  wire                  m_axi_wready,
  input  wire [ID_WIDTH-1:0]   m_axi_bid,
  input  wire [1:0]            m_axi_bresp,
  input  wire                  m_axi_bvalid,
  output wire                  m_axi_bready,
  output wire [ID_WIDTH-1:0]   m_axi_arid,
  output reg  [ADDR_WIDTH-1:0] m_axi_araddr,
  output reg  [7:0]            m_axi_arlen,
  output wire [2:0]            m_axi_arsize,
  output wire [1:0]            m_axi_arburst,
  output reg                   m_axi_arvalid,
  input  wire                  m_axi_arready,
  input  wire [ID_WIDTH-1:0]   m_axi_rid,
  input  wire [127:0]          m_axi_rdata,
  input  wire [1:0]            m_axi_rresp,
  input  wire                  m_axi_rlast,
  input  wire                  m_axi_rvalid,
  output wire                  m_axi_rready
);
  localparam integer BEAT_SHIFT = 4;
  reg [31:0] tx_beats_left, rx_beats_left;
  reg [15:0] tx_last_keep;
  reg [8:0] tx_burst_beats, rx_burst_beats;
  reg [8:0] rx_burst_count;
  reg tx_burst_active, rx_burst_active, rx_wait_response;

  function automatic [8:0] burst_beats;
    input [31:0] beats_left;
    input [8:0] boundary_beats;
    reg [8:0] limited;
    begin
      limited = (beats_left > MAX_BURST_BEATS) ?
                9'(MAX_BURST_BEATS) : beats_left[8:0];
      burst_beats = (limited > boundary_beats) ? boundary_beats : limited;
    end
  endfunction
  function automatic [7:0] burst_len;
    input [31:0] beats_left;
    input [8:0] boundary_beats;
    reg [8:0] count;
    begin
      count = burst_beats(beats_left, boundary_beats);
      burst_len = count[7:0] - 1'b1;
    end
  endfunction
  wire [8:0] tx_boundary_beats = 9'd256 - {1'b0,m_axi_araddr[11:4]};
  wire [8:0] rx_boundary_beats = 9'd256 - {1'b0,m_axi_awaddr[11:4]};

  assign m_axi_arid = {ID_WIDTH{1'b0}};
  assign m_axi_awid = {{(ID_WIDTH-1){1'b0}}, 1'b1};
  assign m_axi_arsize = 3'd4;
  assign m_axi_awsize = 3'd4;
  assign m_axi_arburst = 2'b01;
  assign m_axi_awburst = 2'b01;

  assign m_axis_tx_tdata = m_axi_rdata;
  assign m_axis_tx_tkeep = (tx_beats_left == 1) ? tx_last_keep : 16'hffff;
  assign m_axis_tx_tvalid = tx_burst_active && m_axi_rvalid;
  assign m_axis_tx_tlast = (tx_beats_left == 1);
  assign m_axi_rready = tx_burst_active && m_axis_tx_tready;

  assign s_axis_rx_tready = rx_burst_active && m_axi_wready;
  assign m_axi_wdata = s_axis_rx_tdata;
  assign m_axi_wstrb = s_axis_rx_tkeep;
  assign m_axi_wvalid = rx_burst_active && s_axis_rx_tvalid;
  assign m_axi_wlast = (rx_burst_count == rx_burst_beats - 1);
  assign m_axi_bready = rx_wait_response;

  wire read_fire = m_axi_rvalid && m_axi_rready;
  wire write_fire = m_axi_wvalid && m_axi_wready;

  always @(posedge aclk) begin
    if (!aresetn) begin
      tx_busy <= 1'b0;
      tx_done <= 1'b0;
      rx_busy <= 1'b0;
      rx_done <= 1'b0;
      dma_error <= 1'b0;
      m_axi_arvalid <= 1'b0;
      m_axi_awvalid <= 1'b0;
      tx_burst_active <= 1'b0;
      rx_burst_active <= 1'b0;
      rx_wait_response <= 1'b0;
      tx_beats_left <= 0;
      rx_beats_left <= 0;
      tx_burst_beats <= 0;
      rx_burst_beats <= 0;
      rx_burst_count <= 0;
      m_axi_araddr <= 0;
      m_axi_awaddr <= 0;
      m_axi_arlen <= 0;
      m_axi_awlen <= 0;
    end else begin
      tx_done <= 1'b0;
      rx_done <= 1'b0;
      if (tx_start && !tx_busy) begin
        if ((tx_address[3:0] != 0) || (tx_length_bytes == 0)) begin
          dma_error <= 1'b1;
        end else begin
          tx_busy <= 1'b1;
          tx_beats_left <= (tx_length_bytes + 15) >> BEAT_SHIFT;
          case (tx_length_bytes[3:0])
            0: tx_last_keep <= 16'hffff;
            1: tx_last_keep <= 16'h0001; 2: tx_last_keep <= 16'h0003;
            3: tx_last_keep <= 16'h0007; 4: tx_last_keep <= 16'h000f;
            5: tx_last_keep <= 16'h001f; 6: tx_last_keep <= 16'h003f;
            7: tx_last_keep <= 16'h007f; 8: tx_last_keep <= 16'h00ff;
            9: tx_last_keep <= 16'h01ff; 10: tx_last_keep <= 16'h03ff;
            11: tx_last_keep <= 16'h07ff; 12: tx_last_keep <= 16'h0fff;
            13: tx_last_keep <= 16'h1fff; 14: tx_last_keep <= 16'h3fff;
            default: tx_last_keep <= 16'h7fff;
          endcase
          m_axi_araddr <= tx_address[ADDR_WIDTH-1:0];
        end
      end
      if (tx_busy && !tx_burst_active && !m_axi_arvalid && (tx_beats_left != 0)) begin
        tx_burst_beats <= burst_beats(tx_beats_left, tx_boundary_beats);
        m_axi_arlen <= burst_len(tx_beats_left, tx_boundary_beats);
        m_axi_arvalid <= 1'b1;
      end
      if (m_axi_arvalid && m_axi_arready) begin
        m_axi_arvalid <= 1'b0;
        tx_burst_active <= 1'b1;
      end
      if (read_fire) begin
        tx_beats_left <= tx_beats_left - 1;
        if (m_axi_rresp != 2'b00) dma_error <= 1'b1;
        if (m_axi_rlast) begin
          tx_burst_active <= 1'b0;
          m_axi_araddr <= m_axi_araddr +
              ({{(ADDR_WIDTH-9){1'b0}},tx_burst_beats} << BEAT_SHIFT);
          if (tx_beats_left == 1) begin
            tx_busy <= 1'b0;
            tx_done <= 1'b1;
          end
        end
      end

      if (rx_start && !rx_busy) begin
        if ((rx_address[3:0] != 0) || (rx_length_bytes == 0)) begin
          dma_error <= 1'b1;
        end else begin
          rx_busy <= 1'b1;
          rx_beats_left <= (rx_length_bytes + 15) >> BEAT_SHIFT;
          m_axi_awaddr <= rx_address[ADDR_WIDTH-1:0];
        end
      end
      if (rx_busy && !rx_burst_active && !rx_wait_response &&
          !m_axi_awvalid && (rx_beats_left != 0)) begin
        rx_burst_beats <= burst_beats(rx_beats_left, rx_boundary_beats);
        m_axi_awlen <= burst_len(rx_beats_left, rx_boundary_beats);
        m_axi_awvalid <= 1'b1;
      end
      if (m_axi_awvalid && m_axi_awready) begin
        m_axi_awvalid <= 1'b0;
        rx_burst_active <= 1'b1;
        rx_burst_count <= 0;
      end
      if (write_fire) begin
        rx_beats_left <= rx_beats_left - 1;
        rx_burst_count <= rx_burst_count + 1;
        if (m_axi_wlast) begin
          rx_burst_active <= 1'b0;
          rx_wait_response <= 1'b1;
          m_axi_awaddr <= m_axi_awaddr +
              ({{(ADDR_WIDTH-9){1'b0}},rx_burst_beats} << BEAT_SHIFT);
        end
      end
      if (m_axi_bvalid && m_axi_bready) begin
        rx_wait_response <= 1'b0;
        if (m_axi_bresp != 2'b00) dma_error <= 1'b1;
        if (rx_beats_left == 0) begin
          rx_busy <= 1'b0;
          rx_done <= 1'b1;
        end
      end
    end
  end
endmodule
