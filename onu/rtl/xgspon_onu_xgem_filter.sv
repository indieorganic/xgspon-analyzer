//===============================================================================
// Filename        : onu_xgem_filter.sv
// Author          : Che-Wei Chang
// Created On      : 2026-04-29 09:22
//
// Description     : 1. Filter out HLEND, BWmap and PLOAOM
//                   2. TODO Send BWmap to PHY encap and PLOAM to according modules
//                   3. TODO Only propagate fixed Port-ID XGEM
// Versions        : 1.0 - Only filter out HLEND, BWmap and PLOAOM for testing
//===============================================================================

module xgspon_onu_xgem_filter (
  input         clock,
  input         reset,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input from RS decoder)
  // ---------------------------------------------------------
  input         s_axis_tvalid,
  output logic  s_axis_tready,
  input  [31:0] s_axis_tdata,
  input  [3:0]  s_axis_tkeep,
  input         s_axis_tlast,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Master (Output to DMA)
  // ---------------------------------------------------------
  output logic         m_axis_tvalid,
  input                m_axis_tready,
  output logic [31:0]  m_axis_tdata,
  output logic [3:0]   m_axis_tkeep,
  output logic         m_axis_tlast
);

// ========================================================
// Parameter
// ========================================================

localparam FS_FRAME_LEN = 135432;
localparam FS_FRAME_BEAT = FS_FRAME_LEN/4;

typedef enum logic [2:0] { S_IDLE, S_HLEND, S_BWMAP, S_PLOAM, S_PAYLOAD, S_TAILER } state_t;

// ========================================================
// Signal define
// ========================================================

state_t state, state_next;

logic [31:0] hlend;
logic [10:0] BWmap_len;
logic [7:0] PLOAM_cnt;
logic [12:0] hec;

logic bwmap_beat_cnt;
logic [12:0] bwmap_cnt;
logic [3:0] ploam_beat_cnt;
logic [7:0] ploam_cnt;
logic [15:0] frame_beat_cnt;

logic axis_fifo_wvalid;
logic axis_fifo_wready;
logic [36:0] axis_fifo_wdata;
logic axis_fifo_rvalid;
logic axis_fifo_rready;
logic [36:0] axis_fifo_rdata;
logic [31:0] axis_fifo_rd_tdata;
logic [3:0] axis_fifo_rd_tkeep;
logic axis_fifo_rd_tlast;

// ========================================================
// Main code
// ========================================================

// ----------------------------> HLend <----------------------------

// assign BWmap_len = hlend[31:21];
// assign PLOAM_cnt = hlend[20:13];
// assign hec = hlend[12:0];

always_ff @(posedge clock) begin
  if(reset) begin
    // hlend <= 0;
    BWmap_len <= 0;
    PLOAM_cnt <= 0;
  end
  else begin
    if(state == S_HLEND && axis_fifo_rvalid & axis_fifo_rready) begin
      // hlend <= axis_fifo_rd_tdata;
      BWmap_len <= axis_fifo_rd_tdata[31:21];
      PLOAM_cnt <= axis_fifo_rd_tdata[20:13];
    end
  end
end

// ----------------------------> AXIS FIFO <----------------------------

simple_fifo #(
  .WIDTH(37),
  .DEPTH(32)
) u_axis_fifo (
  .clock  (clock),
  .reset  (reset),
  .wvalid (axis_fifo_wvalid),
  .wready (axis_fifo_wready),
  .wdata  (axis_fifo_wdata),
  .rvalid (axis_fifo_rvalid),
  .rready (axis_fifo_rready),
  .rdata  (axis_fifo_rdata)
);

assign axis_fifo_wvalid = s_axis_tvalid;
assign s_axis_tready = axis_fifo_wready;
assign axis_fifo_wdata = { s_axis_tdata, s_axis_tkeep, s_axis_tlast };
assign axis_fifo_rd_tdata = axis_fifo_rdata[36:5];
assign axis_fifo_rd_tkeep = axis_fifo_rdata[4:1];
assign axis_fifo_rd_tlast = axis_fifo_rdata[0];

// ----------------------------> FSM <----------------------------

always_ff @(posedge clock) begin
  if(reset) state <= S_IDLE;
  else state <= state_next;
end
always_comb begin
  state_next = state;
  unique case (state)
    S_IDLE: state_next = (axis_fifo_rvalid) ? S_HLEND : S_IDLE;
    S_HLEND: begin
      if(axis_fifo_rvalid & axis_fifo_rready) state_next = (axis_fifo_rd_tdata[31:21] != 0) ? S_BWMAP :
                                                           (axis_fifo_rd_tdata[20:13] != 0) ? S_PLOAM : S_PAYLOAD;
    end
    S_BWMAP: if(axis_fifo_rvalid & axis_fifo_rready && (bwmap_beat_cnt == 1) && (bwmap_cnt == BWmap_len-1)) state_next = S_PLOAM;
    S_PLOAM: if(axis_fifo_rvalid & axis_fifo_rready && (ploam_beat_cnt == 11) && (ploam_cnt == PLOAM_cnt-1)) state_next = S_PAYLOAD;
    S_PAYLOAD: if(axis_fifo_rvalid & axis_fifo_rready && (frame_beat_cnt == FS_FRAME_BEAT-2)) state_next = S_TAILER;
    S_TAILER: if(axis_fifo_rvalid & axis_fifo_rready) state_next = S_HLEND;
    default: state_next = state;
  endcase
end

// ----------------------------> Counter <----------------------------

always_ff @(posedge clock) begin
  if(reset) begin
    bwmap_beat_cnt <= 0;
    bwmap_cnt <= 0;
    ploam_beat_cnt <= 0;
    ploam_cnt <= 0;
    frame_beat_cnt <= 0;
  end
  else begin
    case (state)
      S_IDLE: begin
        bwmap_beat_cnt <= 0;
        bwmap_cnt <= 0;
        ploam_beat_cnt <= 0;
        ploam_cnt <= 0;
        frame_beat_cnt <= 0;
      end
      S_HLEND: begin
        if(axis_fifo_rvalid & axis_fifo_rready) frame_beat_cnt <= 1;
      end
      S_BWMAP: begin
        if(axis_fifo_rvalid & axis_fifo_rready) begin
          frame_beat_cnt <= frame_beat_cnt + 1;
          if(bwmap_beat_cnt == 1) begin
            bwmap_beat_cnt <= 0;
            if(bwmap_cnt == BWmap_len-1) bwmap_cnt <= 0;
            else bwmap_cnt <= bwmap_cnt + 1;
          end
          else bwmap_beat_cnt <= bwmap_beat_cnt + 1;
        end
      end
      S_PLOAM: begin
        if(axis_fifo_rvalid & axis_fifo_rready) begin
          frame_beat_cnt <= frame_beat_cnt + 1;
          if(ploam_beat_cnt == 11) begin
            ploam_beat_cnt <= 0;
            if(ploam_cnt == PLOAM_cnt-1) ploam_cnt <= 0;
            else ploam_cnt <= ploam_cnt + 1;
          end
          else ploam_beat_cnt <= ploam_beat_cnt + 1;
        end
      end
      S_PAYLOAD: if(axis_fifo_rvalid & axis_fifo_rready) frame_beat_cnt <= frame_beat_cnt + 1;
      S_TAILER: if(axis_fifo_rvalid & axis_fifo_rready) frame_beat_cnt <= frame_beat_cnt + 1;
    endcase
  end
end

// ----------------------------> Output <----------------------------

always_comb begin
  axis_fifo_rready = 0;
  m_axis_tvalid = 0;
  m_axis_tdata = 0;
  m_axis_tkeep = 0;
  m_axis_tlast = 0;
  case (state)
    S_HLEND: begin
      axis_fifo_rready = m_axis_tready;
      m_axis_tvalid = axis_fifo_rvalid;
      m_axis_tdata = m_axis_tvalid ? axis_fifo_rd_tdata : 0;
      m_axis_tkeep = m_axis_tvalid ? axis_fifo_rd_tkeep : 0;
      m_axis_tlast = m_axis_tvalid ? (axis_fifo_rd_tdata[31:21] == 0 && axis_fifo_rd_tdata[20:13] == 0) : 0;
    end
    S_BWMAP: begin
      axis_fifo_rready = m_axis_tready;
      m_axis_tvalid = axis_fifo_rvalid;
      m_axis_tdata = m_axis_tvalid ? axis_fifo_rd_tdata : 0;
      m_axis_tkeep = m_axis_tvalid ? axis_fifo_rd_tkeep : 0;
      m_axis_tlast = m_axis_tvalid ? ((PLOAM_cnt==0) && (bwmap_beat_cnt == 1) && (bwmap_cnt == BWmap_len-1)) : 0;
    end
    S_PLOAM: begin
      axis_fifo_rready = m_axis_tready;
      m_axis_tvalid = axis_fifo_rvalid;
      m_axis_tdata = m_axis_tvalid ? axis_fifo_rd_tdata : 0;
      m_axis_tkeep = m_axis_tvalid ? axis_fifo_rd_tkeep : 0;
      m_axis_tlast = m_axis_tvalid ? ((ploam_beat_cnt == 11) && (ploam_cnt == PLOAM_cnt-1)) : 0;
    end
    S_PAYLOAD: begin
      axis_fifo_rready = 1;
    end
    S_TAILER: begin
      axis_fifo_rready = 1;
    end
  endcase
end

endmodule