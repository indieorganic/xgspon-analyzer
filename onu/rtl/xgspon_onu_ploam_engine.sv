//===============================================================================
// Filename        : onu_ploam_engine.sv
// Author          : Che-Wei Chang
// Created On      : 2026-06-18 11:00
//
// Description     : 1. Categorize DS PLOAMs and send them other modules
//                   2. Move PLOAM from rx_clk to tx_clk
//                   3. Decode and transfer Burst_Profile settings
//                   4. TODO Constuct US PLOAM
// More Info       : 1. Only upstream 10G is supported
//===============================================================================

module xgspon_onu_ploam_engine (
  input         s_clock,
  input         s_reset,

  input         m_clock,
  input         m_reset,

  // Runtime-configurable VENDOR_ID/VSSN, CDC'd in from the AXI-Lite
  // register file (was a compile-time parameter pair in sim, since sim
  // instantiated one ONU_PL_top per simulated ONU; this synthesizable
  // core is a single compiled RTL image shared across instances, so
  // VENDOR_ID/VSSN must be runtime inputs instead).
  input  [31:0] cfg_vendor_id,
  input  [31:0] cfg_vssn,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input PLOAM from DS Framing Engine)
  // ---------------------------------------------------------
  input         s_axis_tvalid,
  output logic  s_axis_tready,
  input  [31:0] s_axis_tdata,
  input         s_axis_tlast,

  // ---------------------------------------------------------
  // 16-bit AXI Stream Master (Output to Alloc-ID Manager)
  // ---------------------------------------------------------
  output logic         m_axis_alloc_id_tvalid,
  input                m_axis_alloc_id_tready,
  output logic [15:0]  m_axis_alloc_id_tdata, // { type, alloc_id }, type 2'b00: create, 2'b01: add, 2'b10: delete, 2'b11: delete all

  // ---------------------------------------------------------
  // 16-bit AXI Stream Master (Output to Alloc-ID Manager)
  // ---------------------------------------------------------
  output logic         m_axis_eqd_tvalid,
  input                m_axis_eqd_tready,
  output logic [31:0]  m_axis_eqd_tdata,
  output logic [1:0]   m_axis_eqd_tuser, // ctrl: {SP}; P=1: absolute, ignore S,  P=0: relative; S=0: positive, S=1: negetive

  output logic         m_axis_burst_profile_tvalid,
  input                m_axis_burst_profile_tready,
  output logic [151:0] m_axis_burst_profile_tdata
);

// ========================================================
// Signal define
// ========================================================

integer              i;

logic                s_aclk;
logic                s_aresetn;
logic                m_aclk;

logic                in_fire;
logic                out_fire;

logic [3:0]          ploam_beat_cnt;

logic [31:0]         in_ploam [0:11]; // 48-byte PLOAM
logic [9:0]          onu_id, onu_id_next;

logic [9:0]          in_onu_id;
logic [7:0]          in_ploam_type;


// Burst Profile Async FIFO
logic                s_axis_fifo_burst_profile_tvalid;
logic                s_axis_fifo_burst_profile_tready;
logic [151:0]        s_axis_fifo_burst_profile_tdata;
logic                m_axis_fifo_burst_profile_tvalid;
logic                m_axis_fifo_burst_profile_tready;
logic [151:0]        m_axis_fifo_burst_profile_tdata;

// Assigned_ONU-ID
logic [9:0]          in_assigned_onu_id;
logic [31:0]         in_vendor_id;
logic [31:0]         in_vssn;
// Assign_Alloc-ID
logic [13:0]         in_alloc_id_value;
logic [7:0]          in_alloc_id_type;
// Alloc-ID Async FIFO
logic                s_axis_fifo_alloc_id_tvalid;
logic                s_axis_fifo_alloc_id_tready;
logic [15:0]         s_axis_fifo_alloc_id_tdata;
logic                m_axis_fifo_alloc_id_tvalid;
logic                m_axis_fifo_alloc_id_tready;
logic [15:0]         m_axis_fifo_alloc_id_tdata;

// Ranging_Time
logic [1:0]          in_eqd_ctrl;
logic [31:0]         in_eqd;
// EqD Async FIFO
logic                s_axis_fifo_eqd_tvalid;
logic                s_axis_fifo_eqd_tready;
logic [31:0]         s_axis_fifo_eqd_tdata;
logic [1:0]          s_axis_fifo_eqd_tuser;
logic                m_axis_fifo_eqd_tvalid;
logic                m_axis_fifo_eqd_tready;
logic [31:0]         m_axis_fifo_eqd_tdata;
logic [1:0]          m_axis_fifo_eqd_tuser;

// ========================================================
// Main code
// ========================================================

assign s_aclk = s_clock;
assign s_aresetn = ~s_reset;
assign m_aclk = m_clock;

assign in_fire = s_axis_tvalid & s_axis_tready;
assign s_axis_tready = s_axis_fifo_alloc_id_tready &
                       s_axis_fifo_eqd_tready &
                       s_axis_fifo_burst_profile_tready;

always_ff @(posedge s_clock) begin
  if(s_reset) begin
    ploam_beat_cnt <= 4'h0;
    for(i=0; i < 12; i++) in_ploam[i] <= 32'h0;
    onu_id <= 10'h3FF; // unassigned
  end
  else begin
    if(in_fire) begin
      ploam_beat_cnt <= (ploam_beat_cnt != 4'd11) ? (ploam_beat_cnt+1) : 4'h0;
      in_ploam[ploam_beat_cnt] <= s_axis_tdata;
    end
    onu_id <= onu_id_next;
  end
end

assign in_onu_id = in_ploam[0][25:16];
assign in_ploam_type = in_ploam[0][15:8];

// Assigned_ONU-ID
assign in_assigned_onu_id = in_ploam[1][25:16];
assign in_vendor_id = { in_ploam[1][15:0], in_ploam[2][31:16] };
assign in_vssn = { in_ploam[2][15:0], in_ploam[3][31:16] };;
// Assign_Alloc-ID
assign in_alloc_id_value = in_ploam[1][29:16];
assign in_alloc_id_type = in_ploam[1][15:8];
// Ranging_Time
assign in_eqd_ctrl = in_ploam[1][31:24];
assign in_eqd = { in_ploam[1][23:0], in_ploam[2][31:24] };

//always_ff @(posedge s_clock) begin
//  if(s_reset) onu_id <= 10'h3FF; // unassigned
//  else onu_id <= onu_id_next;
//end
always_comb begin
  onu_id_next = onu_id;
  if(ploam_beat_cnt == 4'd11) begin
    case (in_ploam_type)
      8'h03: begin // Assign_ONU-ID
        if(in_onu_id == 10'h3FD || in_onu_id == 10'h3FF) begin
          if(in_vendor_id == cfg_vendor_id && in_vssn == cfg_vssn) onu_id_next = in_assigned_onu_id;
        end
      end
      8'h05: begin // Deactivate_ONU-ID
        if(in_onu_id == 10'h3FD || in_onu_id == 10'h3FF || in_onu_id == onu_id) onu_id_next = 10'h3FF;
      end
    endcase
  end
end

// ============================> Burst Profile <============================
// - Burst_Profile
// ----------------------------> Burst Profile Converter <----------------------------
always_comb begin
  s_axis_fifo_burst_profile_tvalid = 1'b0;
  s_axis_fifo_burst_profile_tdata = '0;
  if(ploam_beat_cnt == 4'd11) begin
    case (in_ploam_type)
      8'h01: begin // Deactivate_ONU-ID
        if(in_onu_id == 10'h3FD || in_onu_id == 10'h3FE ||
           in_onu_id == 10'h3FF || in_onu_id == onu_id) begin
          s_axis_fifo_burst_profile_tvalid = 1;
          // {version, index, FEC, delimiter length, delimiter[63:0],
          //  preamble length, repeat count, preamble[63:0], reserved}
          s_axis_fifo_burst_profile_tdata = {
            in_ploam[1][31:28], in_ploam[1][25:24],
            in_ploam[1][16], in_ploam[1][11:8],
            in_ploam[1][7:0], in_ploam[2], in_ploam[3][31:8],
            in_ploam[3][3:0], in_ploam[4][31:24],
            in_ploam[4][23:0], in_ploam[5],
            in_ploam[6][31:24], 1'b0
          };
        end
      end
    endcase
  end
end

xpm_fifo_axis #(
  .CLOCKING_MODE("independent_clock"),
  .FIFO_DEPTH(16),
  .TDATA_WIDTH(152),
  .TDEST_WIDTH(1),
  .TID_WIDTH(1),
  .TUSER_WIDTH(1),
  .USE_ADV_FEATURES("1000")
) u_xpm_fifo_axis_burst_profile (
  .s_aclk(s_aclk), .s_aresetn(s_aresetn), .m_aclk(m_aclk),
  .s_axis_tvalid(s_axis_fifo_burst_profile_tvalid),
  .s_axis_tready(s_axis_fifo_burst_profile_tready),
  .s_axis_tdata(s_axis_fifo_burst_profile_tdata),
  .s_axis_tid(1'b0), .s_axis_tdest(1'b0), .s_axis_tkeep(19'h7ffff),
  .s_axis_tstrb(19'h7ffff), .s_axis_tuser(1'b0), .s_axis_tlast(1'b0),
  .m_axis_tvalid(m_axis_fifo_burst_profile_tvalid),
  .m_axis_tready(m_axis_fifo_burst_profile_tready),
  .m_axis_tdata(m_axis_fifo_burst_profile_tdata),
  .m_axis_tid(), .m_axis_tdest(), .m_axis_tkeep(), .m_axis_tstrb(),
  .m_axis_tuser(), .m_axis_tlast(),
  .almost_empty_axis(), .almost_full_axis(), .dbiterr_axis(),
  .prog_empty_axis(), .prog_full_axis(), .rd_data_count_axis(),
  .sbiterr_axis(), .wr_data_count_axis(),
  .injectdbiterr_axis(1'b0), .injectsbiterr_axis(1'b0)
);

assign m_axis_burst_profile_tvalid = m_axis_fifo_burst_profile_tvalid;
assign m_axis_fifo_burst_profile_tready = m_axis_burst_profile_tready;
assign m_axis_burst_profile_tdata = m_axis_fifo_burst_profile_tdata;

// ============================> Alloc-ID <============================
// - Assign_ONU-ID
// - Deactivate_ONU-ID
// - Assign_Alloc-ID
// ----------------------------> Alloc-ID Converter <----------------------------
always_comb begin
  s_axis_fifo_alloc_id_tvalid = 1'b0;
  s_axis_fifo_alloc_id_tdata = 16'h0;
  if(ploam_beat_cnt == 4'd11) begin
    case (in_ploam_type)
      8'h03: begin // Assign_ONU-ID
        if(in_onu_id == 10'h3FD || in_onu_id == 10'h3FF) begin
          if(in_vendor_id == cfg_vendor_id && in_vssn == cfg_vssn) begin
            s_axis_fifo_alloc_id_tvalid = 1;
            s_axis_fifo_alloc_id_tdata = { 2'b00, 4'h0, in_assigned_onu_id }; // 2'b00: create
          end
        end
      end
      8'h05: begin // Deactivate_ONU-ID
        if(onu_id != 10'h3FF && (in_onu_id == 10'h3FD || in_onu_id == 10'h3FF || in_onu_id == onu_id)) begin
          s_axis_fifo_alloc_id_tvalid = 1;
          s_axis_fifo_alloc_id_tdata = { 2'b11, 4'h0, onu_id }; // 2'b11: delete all
        end
      end
      8'h0A: begin // Assign_Alloc-ID
        if(in_onu_id == onu_id) begin
          if(in_alloc_id_type == 16'h01) begin
            s_axis_fifo_alloc_id_tvalid = 1;
            s_axis_fifo_alloc_id_tdata = { 2'b01, in_alloc_id_value }; // 2'b01: add
          end
          else if(in_alloc_id_type == 16'hFF) begin
            s_axis_fifo_alloc_id_tvalid = 1;
            s_axis_fifo_alloc_id_tdata = { 2'b10, in_alloc_id_value }; // 2'b10: delete
          end
        end
      end
    endcase
  end
end

// ----------------------------> AXIS Async FIFO <----------------------------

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
      .TDATA_WIDTH(16),               // DECIMAL
      .TDEST_WIDTH(1),                // DECIMAL
      .TID_WIDTH(1),                  // DECIMAL
      .TUSER_WIDTH(1),                // DECIMAL
      .USE_ADV_FEATURES("1000"),      // String
      .WR_DATA_COUNT_WIDTH(1)         // DECIMAL
   )
   u_xpm_fifo_axis_alloc_id (
      .s_aclk(s_aclk),
      .s_aresetn(s_aresetn), 
      .m_aclk(m_aclk),

      .s_axis_tvalid(s_axis_fifo_alloc_id_tvalid),
      .s_axis_tready(s_axis_fifo_alloc_id_tready), 
      .s_axis_tid(1'b0), 
      .s_axis_tdata(s_axis_fifo_alloc_id_tdata), 
      .s_axis_tdest(1'b0), 
      .s_axis_tkeep(8'b0), 
      .s_axis_tstrb(8'b0), 
      .s_axis_tuser(8'b0), 
      .s_axis_tlast(1'b0), 

      .m_axis_tvalid(m_axis_fifo_alloc_id_tvalid), 
      .m_axis_tready(m_axis_fifo_alloc_id_tready),
      .m_axis_tid(), 
      .m_axis_tdata(m_axis_fifo_alloc_id_tdata), 
      .m_axis_tdest(), 
      .m_axis_tkeep(), 
      .m_axis_tstrb(), 
      .m_axis_tuser(), 
      .m_axis_tlast()

   );

// ----------------------------> Output <----------------------------

  assign m_axis_alloc_id_tvalid = m_axis_fifo_alloc_id_tvalid;
  assign m_axis_fifo_alloc_id_tready = m_axis_alloc_id_tready;
  assign m_axis_alloc_id_tdata = m_axis_fifo_alloc_id_tdata;


// ============================> EqD <============================
// - Ranging_Time
// ----------------------------> Alloc-ID Converter <----------------------------
always_comb begin
  s_axis_fifo_eqd_tvalid = 1'b0;
  s_axis_fifo_eqd_tdata = 16'h0;
  if(ploam_beat_cnt == 4'd11) begin
    case (in_ploam_type)
      8'h04: begin // Ranging_Time
        if(in_onu_id == onu_id || in_onu_id == 10'h3FF) begin
          s_axis_fifo_eqd_tvalid = 1;
          s_axis_fifo_eqd_tdata = in_eqd;
          s_axis_fifo_eqd_tuser = in_eqd_ctrl;
        end
      end
    endcase
  end
end

// ----------------------------> AXIS Async FIFO <----------------------------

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
      .TDATA_WIDTH(32),               // DECIMAL
      .TDEST_WIDTH(1),                // DECIMAL
      .TID_WIDTH(1),                  // DECIMAL
      .TUSER_WIDTH(2),                // DECIMAL
      .USE_ADV_FEATURES("1000"),      // String
      .WR_DATA_COUNT_WIDTH(1)         // DECIMAL
   )
   u_xpm_fifo_axis_eqd (
      .s_aclk(s_aclk),
      .s_aresetn(s_aresetn), 
      .m_aclk(m_aclk),

      .s_axis_tvalid(s_axis_fifo_eqd_tvalid),
      .s_axis_tready(s_axis_fifo_eqd_tready), 
      .s_axis_tid(1'b0), 
      .s_axis_tdata(s_axis_fifo_eqd_tdata), 
      .s_axis_tdest(1'b0), 
      .s_axis_tkeep(8'b0), 
      .s_axis_tstrb(8'b0), 
      .s_axis_tuser(s_axis_fifo_eqd_tuser), 
      .s_axis_tlast(1'b0), 

      .m_axis_tvalid(m_axis_fifo_eqd_tvalid), 
      .m_axis_tready(m_axis_fifo_eqd_tready),
      .m_axis_tid(), 
      .m_axis_tdata(m_axis_fifo_eqd_tdata), 
      .m_axis_tdest(), 
      .m_axis_tkeep(), 
      .m_axis_tstrb(), 
      .m_axis_tuser(m_axis_fifo_eqd_tuser), 
      .m_axis_tlast()

   );

// ----------------------------> Output <----------------------------

  assign m_axis_eqd_tvalid = m_axis_fifo_eqd_tvalid;
  assign m_axis_fifo_eqd_tready = m_axis_eqd_tready;
  assign m_axis_eqd_tdata = m_axis_fifo_eqd_tdata;
  assign m_axis_eqd_tuser = m_axis_fifo_eqd_tuser;

endmodule
