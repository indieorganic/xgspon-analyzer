//===============================================================================
// Filename        : onu_bwmap_engine.sv
// Author          : Che-Wei Chang
// Created On      : 2026-06-15 15:00
//
// Description     : 1. Turn 32-bit, 2-beat BWmap into 64-bit, single-beat BWmap
//                   2. Move BWmap from rx_clk to tx_clk
//                   3. Simply a Data Width Converter and a async FIFO
//                   4. TODO Should filter out other Alloc-IDs' BWmap
//===============================================================================

module xgspon_onu_bwmap_engine (
  input         s_clock,
  input         s_reset,

  input         m_clock,
  input         m_reset,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input BWmap from DS Framing Engine)
  // ---------------------------------------------------------
  input         s_axis_tvalid,
  output logic  s_axis_tready,
  input  [31:0] s_axis_tdata,

  // ---------------------------------------------------------
  // 64-bit AXI Stream Master (Output to)
  // ---------------------------------------------------------
  output logic         m_axis_tvalid,
  input                m_axis_tready,
  output logic [63:0]  m_axis_tdata,

  output logic         hec_corrected,
  output logic         hec_uncorrectable
);

// ========================================================
// Parameter
// ========================================================


// ========================================================
// Signal define
// ========================================================

logic                in_fire;
logic                out_fire;

logic                first_beat;
logic [31:0]         in_data;
logic                out_valid;
logic [63:0]         out_data;

logic                s_aclk;
logic                s_aresetn;
logic                m_aclk;

logic                s_axis_fifo_tvalid;
logic                s_axis_fifo_tready;
logic [63:0]         s_axis_fifo_tdata;

logic                m_axis_fifo_tvalid;
logic                m_axis_fifo_tready;
logic [63:0]         m_axis_fifo_tdata;
wire [63:0] corrected_bwmap;
wire bwmap_hec_valid;
wire bwmap_corrected;
wire bwmap_uncorrectable;

xgspon_hec_corrector u_bwmap_hec_corrector (
  .codeword_in(out_data),
  .codeword_out(corrected_bwmap),
  .valid(bwmap_hec_valid),
  .corrected(bwmap_corrected),
  .uncorrectable(bwmap_uncorrectable)
);

// ========================================================
// Main code
// ========================================================

// ----------------------------> AXIS Data Width Converter <----------------------------

assign in_fire  = s_axis_tvalid && s_axis_tready;
assign out_fire = out_valid &&
                  (bwmap_hec_valid ? s_axis_fifo_tready : 1'b1);

assign s_axis_tready = s_axis_fifo_tready;

always_ff @(posedge s_clock) begin
  if(s_reset) begin
    first_beat <= 1;
    in_data <= 0;
    out_valid <= 0;
    out_data <= 0;
    hec_corrected <= 1'b0;
    hec_uncorrectable <= 1'b0;
  end
  else begin
    hec_corrected <= 1'b0;
    hec_uncorrectable <= 1'b0;
    if(in_fire) begin
      first_beat <= ~first_beat;
      if(first_beat) begin
        in_data <= s_axis_tdata;
        out_valid <= 0;
      end
      else begin
        out_valid <= 1;
        out_data <= { in_data, s_axis_tdata };
      end
    end
    if(out_fire) begin
      first_beat <= 1;
      if(!in_fire || first_beat) out_valid <= 0;
    end
    if(in_fire && out_fire) begin
      first_beat <= 0;
    end
    if (out_fire) begin
      hec_corrected <= bwmap_corrected;
      hec_uncorrectable <= bwmap_uncorrectable;
    end
  end
end

assign s_axis_fifo_tvalid = out_valid && bwmap_hec_valid;
assign s_axis_fifo_tdata = corrected_bwmap;


// ----------------------------> AXIS Async FIFO <----------------------------

assign s_aclk = s_clock;
assign s_aresetn = ~s_reset;
assign m_aclk = m_clock;

xpm_fifo_axis #(
      .CASCADE_HEIGHT(0),             // DECIMAL
      .CDC_SYNC_STAGES(2),            // DECIMAL
      .CLOCKING_MODE("independent_clock"), // String
      .ECC_MODE("no_ecc"),            // String
      .EN_SIM_ASSERT_ERR("warning"),  // String
      .FIFO_DEPTH(16),              // DECIMAL
      .FIFO_MEMORY_TYPE("auto"),      // String
      .PACKET_FIFO("false"),          // String
      .PROG_EMPTY_THRESH(10),         // DECIMAL
      .PROG_FULL_THRESH(10),          // DECIMAL
      .RD_DATA_COUNT_WIDTH(1),        // DECIMAL
      .RELATED_CLOCKS(0),             // DECIMAL
      .SIM_ASSERT_CHK(0),             // DECIMAL; 0=disable simulation messages, 1=enable simulation messages
      .TDATA_WIDTH(64),               // DECIMAL
      .TDEST_WIDTH(1),                // DECIMAL
      .TID_WIDTH(1),                  // DECIMAL
      .TUSER_WIDTH(1),                // DECIMAL
      .USE_ADV_FEATURES("1000"),      // String
      .WR_DATA_COUNT_WIDTH(1)         // DECIMAL
   )
   u_xpm_fifo_axis (
      .s_aclk(s_aclk),
      .s_aresetn(s_aresetn), 
      .m_aclk(m_aclk),

      .s_axis_tvalid(s_axis_fifo_tvalid),
      .s_axis_tready(s_axis_fifo_tready), 
      .s_axis_tid(1'b0), 
      .s_axis_tdata(s_axis_fifo_tdata), 
      .s_axis_tdest(1'b0), 
      .s_axis_tkeep(8'b0), 
      .s_axis_tstrb(8'b0), 
      .s_axis_tuser(8'b0), 
      .s_axis_tlast(1'b0), 

      .m_axis_tvalid(m_axis_fifo_tvalid), 
      .m_axis_tready(m_axis_fifo_tready),
      .m_axis_tid(), 
      .m_axis_tdata(m_axis_fifo_tdata), 
      .m_axis_tdest(), 
      .m_axis_tkeep(), 
      .m_axis_tstrb(), 
      .m_axis_tuser(), 
      .m_axis_tlast()

   );

// ----------------------------> Output <----------------------------

  assign m_axis_tvalid = m_axis_fifo_tvalid;
  assign m_axis_fifo_tready = m_axis_tready;
  assign m_axis_tdata = m_axis_fifo_tdata;

endmodule
