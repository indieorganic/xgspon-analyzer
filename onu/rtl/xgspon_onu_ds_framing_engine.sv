//===============================================================================
// Filename        : onu_ds_framing_engine.sv
// Author          : Che-Wei Chang
// Created On      : 2026-06-16 15:11
//
// Description     : 1. Filter BWmap, PLOAOM and XGEMs to each output
//
// Versions        : 1.0 - 
//===============================================================================

module xgspon_onu_ds_framing_engine (
  input               clock,
  input               reset,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input from RS decoder)
  // ---------------------------------------------------------
  input               s_axis_tvalid,
  output logic        s_axis_tready,
  input  [31:0]       s_axis_tdata,
  input  [3:0]        s_axis_tkeep,
  input               s_axis_tlast,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Master (Output to BWmap Engine)
  // ---------------------------------------------------------
  output logic        m_axis_bwmap_tvalid,
  input               m_axis_bwmap_tready,
  output logic [31:0] m_axis_bwmap_tdata,
  output logic        m_axis_bwmap_tlast,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Master (Output to PLOAM Engine)
  // ---------------------------------------------------------
  output logic        m_axis_ploam_tvalid,
  input               m_axis_ploam_tready,
  output logic [31:0] m_axis_ploam_tdata,
  output logic        m_axis_ploam_tlast,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Master (Output to XGEM Engine)
  // ---------------------------------------------------------
  output logic        m_axis_xgem_tvalid,
  input               m_axis_xgem_tready,
  output logic [31:0] m_axis_xgem_tdata,
  output logic [3:0]  m_axis_xgem_tkeep,
  output logic        m_axis_xgem_tlast,

  output logic        hlend_hec_corrected,
  output logic        hlend_hec_uncorrectable
  
);

// ========================================================
// Parameter
// ========================================================

localparam FS_FRAME_LEN = 135432;
localparam FS_FRAME_BEAT = FS_FRAME_LEN/4;

typedef enum logic [2:0] {
  S_IDLE, S_HLEND, S_BWMAP, S_PLOAM, S_PAYLOAD, S_TAILER, S_DROP
} state_t;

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
logic [1:0] xgem_phase;
logic [31:0] xgem_header_word0;
logic [13:0] xgem_payload_remaining;
logic xgem_packet_lf;
logic xgem_payload_done;

localparam logic [1:0] XGEM_HEADER0 = 2'd0;
localparam logic [1:0] XGEM_HEADER1 = 2'd1;
localparam logic [1:0] XGEM_PAYLOAD = 2'd2;

logic axis_fifo_wvalid;
logic axis_fifo_wready;
logic [36:0] axis_fifo_wdata;
logic axis_fifo_rvalid;
logic axis_fifo_rready;
logic [36:0] axis_fifo_rdata;
logic [31:0] axis_fifo_rd_tdata;
logic [3:0] axis_fifo_rd_tkeep;
logic axis_fifo_rd_tlast;
wire [63:0] hlend_codeword =
    ((state == S_HLEND) && axis_fifo_rvalid) ?
    {32'd0, axis_fifo_rd_tdata} : 64'd0;
wire [63:0] corrected_hlend_codeword;
wire hlend_hec_valid;
wire hlend_corrected;
wire hlend_uncorrectable;

xgspon_hec_corrector #(.TRANSMITTED_BITS(32)) u_hlend_hec_corrector (
  .codeword_in(hlend_codeword),
  .codeword_out(corrected_hlend_codeword),
  .valid(hlend_hec_valid),
  .corrected(hlend_corrected),
  .uncorrectable(hlend_uncorrectable)
);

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
    hlend_hec_corrected <= 1'b0;
    hlend_hec_uncorrectable <= 1'b0;
  end
  else begin
    hlend_hec_corrected <= 1'b0;
    hlend_hec_uncorrectable <= 1'b0;
    if(state == S_HLEND && axis_fifo_rvalid & axis_fifo_rready) begin
      BWmap_len <= corrected_hlend_codeword[31:21];
      PLOAM_cnt <= corrected_hlend_codeword[20:13];
      hlend_hec_corrected <= hlend_corrected;
      hlend_hec_uncorrectable <= hlend_uncorrectable;
    end
  end
end

// ----------------------------> AXIS FIFO <----------------------------

simple_fifo #(
  .WIDTH(37),
  .DEPTH(4)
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
      if(axis_fifo_rvalid & axis_fifo_rready)
        state_next = !hlend_hec_valid ? S_DROP :
                     (corrected_hlend_codeword[31:21] != 0) ? S_BWMAP :
                     (corrected_hlend_codeword[20:13] != 0) ? S_PLOAM :
                     S_PAYLOAD;
    end
    S_BWMAP: if(axis_fifo_rvalid & axis_fifo_rready && (bwmap_beat_cnt == 1) && (bwmap_cnt == BWmap_len-1)) state_next = S_PLOAM;
    S_PLOAM: if(axis_fifo_rvalid & axis_fifo_rready && (ploam_beat_cnt == 11) && (ploam_cnt == PLOAM_cnt-1)) state_next = S_PAYLOAD;
    S_PAYLOAD: if(axis_fifo_rvalid & axis_fifo_rready && (frame_beat_cnt == FS_FRAME_BEAT-2)) state_next = S_TAILER;
    S_TAILER: if(axis_fifo_rvalid & axis_fifo_rready) state_next = S_HLEND;
    S_DROP: if(axis_fifo_rvalid & axis_fifo_rready && axis_fifo_rd_tlast)
              state_next = S_HLEND;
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
    xgem_phase <= XGEM_HEADER0;
    xgem_header_word0 <= 0;
    xgem_payload_remaining <= 0;
    xgem_packet_lf <= 0;
    xgem_payload_done <= 0;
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
          if ((ploam_beat_cnt == 11) &&
              (ploam_cnt == PLOAM_cnt-1)) begin
            xgem_phase <= XGEM_HEADER0;
            xgem_payload_remaining <= 0;
            xgem_packet_lf <= 0;
            xgem_payload_done <= 0;
          end
        end
      end
      S_PAYLOAD: if(axis_fifo_rvalid & axis_fifo_rready) begin
        frame_beat_cnt <= frame_beat_cnt + 1;
        if (!xgem_payload_done) begin
          case (xgem_phase)
            XGEM_HEADER0: begin
              xgem_header_word0 <= axis_fifo_rd_tdata;
              xgem_phase <= XGEM_HEADER1;
            end
            XGEM_HEADER1: begin
              xgem_packet_lf <= axis_fifo_rd_tdata[13];
              if (xgem_header_word0[31:18] == 0) begin
                if (axis_fifo_rd_tdata[13])
                  xgem_payload_done <= 1'b1;
                else
                  xgem_phase <= XGEM_HEADER0;
              end
              else begin
                xgem_payload_remaining <= xgem_header_word0[31:18];
                xgem_phase <= XGEM_PAYLOAD;
              end
            end
            XGEM_PAYLOAD: begin
              if (xgem_payload_remaining <= 4) begin
                xgem_payload_remaining <= 0;
                if (xgem_packet_lf)
                  xgem_payload_done <= 1'b1;
                else
                  xgem_phase <= XGEM_HEADER0;
              end
              else
                xgem_payload_remaining <= xgem_payload_remaining - 4;
            end
          endcase
        end
      end
      S_TAILER: if(axis_fifo_rvalid & axis_fifo_rready) frame_beat_cnt <= frame_beat_cnt + 1;
      S_DROP: begin
        xgem_phase <= XGEM_HEADER0;
        xgem_payload_remaining <= 0;
        xgem_packet_lf <= 0;
        xgem_payload_done <= 0;
      end
    endcase
  end
end

// ----------------------------> Output <----------------------------

always_comb begin
  axis_fifo_rready = 0;
  m_axis_bwmap_tvalid = 0;
  m_axis_bwmap_tdata = 0;
  m_axis_bwmap_tlast = 0;
  m_axis_ploam_tvalid = 0;
  m_axis_ploam_tdata = 0;
  m_axis_ploam_tlast = 0;
  m_axis_xgem_tvalid = 0;
  m_axis_xgem_tdata = 0;
  m_axis_xgem_tkeep = 0;
  m_axis_xgem_tlast = 0;
  case (state)
    S_HLEND: begin
      axis_fifo_rready = 1;
    end
    S_BWMAP: begin
      axis_fifo_rready = m_axis_bwmap_tready;
      m_axis_bwmap_tvalid = axis_fifo_rvalid;
      m_axis_bwmap_tdata = m_axis_bwmap_tvalid ? axis_fifo_rd_tdata : 0;
      m_axis_bwmap_tlast = m_axis_bwmap_tvalid ? ((bwmap_beat_cnt == 1) && (bwmap_cnt == BWmap_len-1)) : 0;
    end
    S_PLOAM: begin
      axis_fifo_rready = m_axis_ploam_tready;
      m_axis_ploam_tvalid = axis_fifo_rvalid;
      m_axis_ploam_tdata = m_axis_ploam_tvalid ? axis_fifo_rd_tdata : 0;
      m_axis_ploam_tlast = m_axis_ploam_tvalid ? ((ploam_beat_cnt == 11) && (ploam_cnt == PLOAM_cnt-1)) : 0;
    end
    S_PAYLOAD: begin
      axis_fifo_rready = xgem_payload_done ? 1'b1 : m_axis_xgem_tready;
      m_axis_xgem_tvalid = axis_fifo_rvalid && !xgem_payload_done;
      m_axis_xgem_tdata = m_axis_xgem_tvalid ? axis_fifo_rd_tdata : 0;
      m_axis_xgem_tkeep = m_axis_xgem_tvalid ? axis_fifo_rd_tkeep : 0;
      if (m_axis_xgem_tvalid && (xgem_phase == XGEM_PAYLOAD) &&
          (xgem_payload_remaining <= 4)) begin
        case (xgem_payload_remaining)
          1: m_axis_xgem_tkeep = 4'b1000;
          2: m_axis_xgem_tkeep = 4'b1100;
          3: m_axis_xgem_tkeep = 4'b1110;
          default: m_axis_xgem_tkeep = 4'b1111;
        endcase
      end
      m_axis_xgem_tlast = m_axis_xgem_tvalid &&
          (((xgem_phase == XGEM_HEADER1) &&
            (xgem_header_word0[31:18] == 0)) ||
           ((xgem_phase == XGEM_PAYLOAD) &&
            (xgem_payload_remaining <= 4)));
    end
    S_TAILER: begin
      axis_fifo_rready = 1;
    end
    S_DROP: begin
      axis_fifo_rready = 1;
    end
  endcase
end

endmodule
