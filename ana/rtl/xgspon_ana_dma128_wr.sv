// XGS-PON analyzer: lean AXI4 write-only DMA engine.
// Adapted from the S2MM (RX) half of olt/rtl/xgspon_olt_dma128.sv -- the
// analyzer never transmits, so there is no MM2S/AR/R half at all: only
// m_axi_aw*/w*/b* are driven. Field names below mirror xgspon_olt_dma128's
// rx_* naming for the identical logic (rx_beats_left, rx_burst_beats,
// rx_burst_count, rx_wait_response, ...).
module xgspon_ana_dma128_wr #(
  parameter integer ADDR_WIDTH = 40,
  parameter integer ID_WIDTH = 4,
  parameter integer MAX_BURST_BEATS = 16
) (
  input  wire                  aclk,
  input  wire                  aresetn,
  input  wire                  rx_start,
  input  wire [63:0]           rx_address,
  input  wire [31:0]           rx_length_bytes,
  output reg                   rx_busy,
  output reg                   rx_done,
  output reg                   dma_error,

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
  output wire                  m_axi_bready
);
  localparam integer BEAT_SHIFT = 4;
  reg [31:0] rx_beats_left;
  reg [8:0] rx_burst_beats;
  reg [8:0] rx_burst_count;
  reg rx_burst_active, rx_wait_response;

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
  wire [8:0] rx_boundary_beats = 9'd256 - {1'b0, m_axi_awaddr[11:4]};

  assign m_axi_awid = {{(ID_WIDTH-1){1'b0}}, 1'b1};
  assign m_axi_awsize = 3'd4;
  assign m_axi_awburst = 2'b01;

  assign s_axis_rx_tready = rx_burst_active && m_axi_wready;
  assign m_axi_wdata = s_axis_rx_tdata;
  assign m_axi_wstrb = s_axis_rx_tkeep;
  assign m_axi_wvalid = rx_burst_active && s_axis_rx_tvalid;
  assign m_axi_wlast = (rx_burst_count == rx_burst_beats - 1);
  assign m_axi_bready = rx_wait_response;

  wire write_fire = m_axi_wvalid && m_axi_wready;

  always @(posedge aclk) begin
    if (!aresetn) begin
      rx_busy <= 1'b0;
      rx_done <= 1'b0;
      dma_error <= 1'b0;
      m_axi_awvalid <= 1'b0;
      rx_burst_active <= 1'b0;
      rx_wait_response <= 1'b0;
      rx_beats_left <= 0;
      rx_burst_beats <= 0;
      rx_burst_count <= 0;
      m_axi_awaddr <= 0;
      m_axi_awlen <= 0;
    end else begin
      rx_done <= 1'b0;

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
              ({{(ADDR_WIDTH-9){1'b0}}, rx_burst_beats} << BEAT_SHIFT);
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
