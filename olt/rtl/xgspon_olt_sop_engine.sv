//===============================================================================
// Filename        : SOP_engine.sv
// Author          : Che-Wei Chang
// Created On      : 2026-06-12 14:00
//
// Description     : 1. Generate BCDR SOP from OLT MAC BWmap scheduling
//                   2. Should be used only in PON analyzer
//                   3. Assume distance OLT-ONU equals OLT-analyzer and ONU-OLT
//                      equals ONU-analyzer
//                   4. Align SOP with known-valid upstream preamble arrival
//
// Versions        : 1.0 - 
//===============================================================================

module xgspon_olt_sop_engine (
  input         clock,
  input         reset,

  input         ds_sop_in,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input from ONU Rx)
  // ---------------------------------------------------------
  input         s_axis_tvalid,
  output logic  s_axis_tready,
  input  [31:0] s_axis_tdata,
  input  [3:0]  s_axis_tkeep,
  input         s_axis_tlast,

  output logic  us_sop_out,

  
  // ---------------------------------------------------------
  // BurstProfile and GrantSize (Output to handshake synchronizer)
  // ---------------------------------------------------------
  output logic        grant_size_out_send,
  output logic [84:0] grant_size_out_data,
  input               grant_size_out_rcv
);

// ========================================================
// Parameter
// ========================================================

localparam FS_FRAME_LEN = 135432;
localparam FS_FRAME_BEAT = FS_FRAME_LEN/4;

localparam DS_FRAME_LEN = 155520;
localparam DS_FRAME_BEAT = DS_FRAME_LEN/4;
// Grant activation changes the ONU scheduler state on one clock and its send
// state on the next. Delay the MAC event by two clocks so XAPP1252 SOP is
// never presented before valid preamble data reaches the receiver input.
localparam integer MAC_SOP_DELAY_CYCLES = 2;

typedef enum logic [2:0] { S_IDLE, S_HLEND, S_BWMAP, S_PLOAM, S_PAYLOAD, S_TAILER } state_t;
typedef enum logic [1:0] { BW_S_IDLE, BW_S_TEQD, BW_S_CNT } bwmap_state_t;

// ========================================================
// Signal define
// ========================================================
integer i;
genvar ii;

// state
state_t state, state_next;
bwmap_state_t bwmap_state [0:3], bwmap_state_next [0:3];

// regs
logic [10:0] BWmap_len;
logic [7:0] PLOAM_cnt;
logic [12:0] hec;

// BWmap regs
logic [13:0] alloc_id;
logic DBRu_flag;
logic PLOAMu_flag;
logic [15:0] start_time;
logic [15:0] grant_size;
logic [1:0] burst_profile;
logic profile_fec [0:3];
logic [63:0] profile_delimiter [0:3];
logic [3:0] profile_delimiter_length [0:3];
logic [3:0] profile_version [0:3];

// PLOAM regs
logic [31:0] octet [0:11];
logic [15:0] onu_id;
logic [7:0] ploam_type;
// - Ranging_Time
logic [7:0] RT_ctrl;
logic [31:0] RT_EqD;
// - Deactivate_ONU-ID

// counter
logic bwmap_beat_cnt;
logic [12:0] bwmap_cnt;
logic [3:0] ploam_beat_cnt;
logic [7:0] ploam_cnt;
logic [15:0] frame_beat_cnt;

// input FIFO
logic axis_fifo_wvalid;
logic axis_fifo_wready;
logic [36:0] axis_fifo_wdata;
logic axis_fifo_rvalid;
logic axis_fifo_rready;
logic [36:0] axis_fifo_rdata;
logic [31:0] axis_fifo_rd_tdata;
logic [3:0] axis_fifo_rd_tkeep;
logic axis_fifo_rd_tlast;

// BWmap FIFO
logic s_axis_fifo_bwmap_tvalid;
logic s_axis_fifo_bwmap_tready;
logic [39:0] s_axis_fifo_bwmap_tdata;
logic [1:0] s_axis_fifo_bwmap_tuser;
logic m_axis_fifo_bwmap_tvalid;
logic m_axis_fifo_bwmap_tready;
logic [39:0] m_axis_fifo_bwmap_tdata;
logic [1:0] m_axis_fifo_bwmap_tdata_burst_profile;
logic [15:0] m_axis_fifo_bwmap_tdata_start_time;
logic [15:0] m_axis_fifo_bwmap_tdata_grant_size;
logic [1:0] m_axis_fifo_bwmap_tuser;
logic [15:0] scheduled_block;
logic schedule_fire;
logic [MAC_SOP_DELAY_CYCLES-1:0] sop_pipeline;
logic [84:0] scheduled_grant_data;


// ========================================================
// Main code
// ========================================================

// ----------------------------> HLend <----------------------------

always_ff @(posedge clock) begin
  if(reset) begin
    BWmap_len <= 0;
    PLOAM_cnt <= 0;
  end
  else begin
    if(state == S_HLEND && axis_fifo_rvalid & axis_fifo_rready) begin
      BWmap_len <= axis_fifo_rd_tdata[31:21];
      PLOAM_cnt <= axis_fifo_rd_tdata[20:13];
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

// ----------------------------> BWmap <----------------------------

parameter real   RX_FREQ    = 311.04;
parameter real   TEQD       = 200; // - preamble - delay
wire [23:0] teqd_cyc_cnt = RX_FREQ * TEQD; // =62208

logic [23:0] tedq_cnt [0:3];
logic tedq_start [0:3];
logic [1:0] frame_cnt;;

logic [1:0] bwmap_block_beat_cnt [0:3];
logic [15:0] bwmap_block_cnt [0:3];
logic [1:0] out_frame_cnt;
// ----------------------------> FSM <----------------------------
// always_ff @(posedge clock) begin
//   if(reset) bwmap_state <= BW_S_IDLE;
//   else bwmap_state <= bwmap_state_next;
// end
// always_comb begin
//   bwmap_state_next = bwmap_state;
//   unique case (bwmap_state)
//     BW_S_IDLE: if(tedq_start[0]) bwmap_state_next = BW_S_TEQD;
//     BW_S_TEQD: if(!tedq_start[0]) bwmap_state_next = BW_S_CNT;
//     BW_S_CNT: bwmap_state_next = BW_S_CNT;
//     default: bwmap_state_next = bwmap_state;
//   endcase
// end

generate
  for(ii=0; ii<4; ii++) begin
      always_ff @(posedge clock) begin
        if(reset) bwmap_state[ii] <= BW_S_IDLE;
        else bwmap_state[ii] <= bwmap_state_next[ii];
      end
      always_comb begin
        bwmap_state_next[ii] = bwmap_state[ii];
        unique case (bwmap_state[ii])
          BW_S_IDLE: if(tedq_start[ii]) bwmap_state_next[ii] = BW_S_TEQD;
          BW_S_TEQD: if(!tedq_start[ii]) bwmap_state_next[ii] = BW_S_CNT;
          BW_S_CNT: if(bwmap_block_cnt[ii] == FS_FRAME_BEAT/4-1) bwmap_state_next[ii] = BW_S_IDLE;
          default: bwmap_state_next[ii] = bwmap_state[ii];
        endcase
      end
  end
endgenerate

always_ff @(posedge clock) begin
  if(reset) begin
    for(i = 0; i < 4; i++) begin
      tedq_cnt[i] <= 0;
      tedq_start[i] <= 0;
    end
    frame_cnt <= 0;
  end
  else begin
    for(i = 0; i < 4; i++) begin
      if(tedq_cnt[i] == teqd_cyc_cnt) begin
        tedq_cnt[i] <= 0;
        tedq_start[i] <= 0;
      end
      else if(tedq_start[i]) tedq_cnt[i] <= tedq_cnt[i] + 1;
      // if(frame_cnt == i && state == S_HLEND) tedq_start[i] <= 1;
      if(frame_cnt == i && ds_sop_in) tedq_start[i] <= 1;
    end
    // if(ds_sop_in) frame_cnt <= (frame_cnt != 3) ? frame_cnt + 1 : 0;
    if(state == S_TAILER) frame_cnt <= (frame_cnt != 3) ? frame_cnt + 1 : 0;
  end
end

always_ff @(posedge clock) begin
  if(reset) begin
    alloc_id <= 0;
    DBRu_flag <= 0;
    PLOAMu_flag <= 0;
    start_time <= 0;
    grant_size <= 0;
    burst_profile <= 0;
  end
  else begin
    if(state == S_BWMAP && axis_fifo_rvalid & axis_fifo_rready) begin
      case (bwmap_beat_cnt)
        0: begin
          alloc_id <= axis_fifo_rd_tdata[31:18];
          DBRu_flag <= axis_fifo_rd_tdata[17];
          PLOAMu_flag <= axis_fifo_rd_tdata[16];
          start_time <= axis_fifo_rd_tdata[15:0];
        end
        1: begin
          grant_size <= axis_fifo_rd_tdata[31:16];
          burst_profile <= axis_fifo_rd_tdata[15:14];
        end
      endcase
    end
  end
end

assign axis_fifo_rready = (state != S_IDLE);

// ----------------------------> BWmap AXIS FIFO <----------------------------

xpm_fifo_axis #(
      .CASCADE_HEIGHT(0),             // DECIMAL
      .CDC_SYNC_STAGES(2),            // DECIMAL
      .CLOCKING_MODE("common_clock"), // String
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
      .TDATA_WIDTH(40),               // DECIMAL
      .TDEST_WIDTH(1),                // DECIMAL
      .TID_WIDTH(1),                  // DECIMAL
      .TUSER_WIDTH(2),                // DECIMAL
      .USE_ADV_FEATURES("1000"),      // String
      .WR_DATA_COUNT_WIDTH(1)         // DECIMAL
   )
   u_xpm_fifo_axis_bwmap (
      .s_aclk(clock),
      .s_aresetn(~reset), 
      .m_aclk(clock),

      .s_axis_tvalid(s_axis_fifo_bwmap_tvalid),
      .s_axis_tready(s_axis_fifo_bwmap_tready), 
      .s_axis_tid(1'b0), 
      .s_axis_tdata(s_axis_fifo_bwmap_tdata), 
      .s_axis_tdest(1'b0), 
      .s_axis_tkeep(8'b0), 
      .s_axis_tstrb(8'b0), 
      .s_axis_tuser(s_axis_fifo_bwmap_tuser), 
      .s_axis_tlast(1'b0), 

      .m_axis_tvalid(m_axis_fifo_bwmap_tvalid), 
      .m_axis_tready(m_axis_fifo_bwmap_tready),
      .m_axis_tid(), 
      .m_axis_tdata(m_axis_fifo_bwmap_tdata), 
      .m_axis_tdest(), 
      .m_axis_tkeep(), 
      .m_axis_tstrb(), 
      .m_axis_tuser(m_axis_fifo_bwmap_tuser), 
      .m_axis_tlast()
   );

// assign s_axis_fifo_bwmap_tvalid = (bwmap_beat_cnt == 1) && (start_time != 16'hFFFF);
// assign s_axis_fifo_bwmap_tdata = { start_time, axis_fifo_rd_tdata[31:16] }; // { start_time, grant_size }
// assign s_axis_fifo_bwmap_tuser = frame_cnt;
// assign m_axis_fifo_bwmap_tdata_start_time = m_axis_fifo_bwmap_tdata[31:16];
// assign m_axis_fifo_bwmap_tdata_grant_size = m_axis_fifo_bwmap_tdata[15:0];
// assign m_axis_fifo_bwmap_tready = (bwmap_block_cnt == m_axis_fifo_bwmap_tdata_start_time-1) && (out_frame_cnt == m_axis_fifo_bwmap_tuser);


assign s_axis_fifo_bwmap_tvalid = (bwmap_beat_cnt == 1) && (start_time != 16'hFFFF);
// assign s_axis_bwmap_tready      = s_axis_fifo_bwmap_tready;
assign s_axis_fifo_bwmap_tdata  =
    {6'd0, axis_fifo_rd_tdata[14:13], start_time,
     axis_fifo_rd_tdata[31:16]};
assign s_axis_fifo_bwmap_tuser  = frame_cnt;
assign m_axis_fifo_bwmap_tdata_burst_profile = m_axis_fifo_bwmap_tdata[33:32];
assign m_axis_fifo_bwmap_tdata_start_time = m_axis_fifo_bwmap_tdata[31:16];
assign m_axis_fifo_bwmap_tdata_grant_size = m_axis_fifo_bwmap_tdata[15:0];
// StartTime zero is valid for discovery/ranging allocations. Saturating the
// subtract makes that window fire at the first upstream scheduling block.
assign scheduled_block = (m_axis_fifo_bwmap_tdata_start_time == 0) ? 0 :
                         m_axis_fifo_bwmap_tdata_start_time-1;
assign m_axis_fifo_bwmap_tready = (bwmap_block_cnt[0] == scheduled_block) && (m_axis_fifo_bwmap_tuser == 0) && (bwmap_state[0] == BW_S_CNT) ||
                                  (bwmap_block_cnt[1] == scheduled_block) && (m_axis_fifo_bwmap_tuser == 1) && (bwmap_state[1] == BW_S_CNT) ||
                                  (bwmap_block_cnt[2] == scheduled_block) && (m_axis_fifo_bwmap_tuser == 2) && (bwmap_state[2] == BW_S_CNT) ||
                                  (bwmap_block_cnt[3] == scheduled_block) && (m_axis_fifo_bwmap_tuser == 3) && (bwmap_state[3] == BW_S_CNT);



// always_ff @(posedge clock) begin
//   if(reset) begin
//     bwmap_block_beat_cnt <= 0;
//     bwmap_block_cnt <= 0;
//     out_frame_cnt <= 0;
//   end
//   else begin
//     case (bwmap_state)
//       BW_S_IDLE:begin
//         bwmap_block_beat_cnt <= 0;
//         bwmap_block_cnt <= 0;
//       end
//       BW_S_CNT: begin
// `ifdef RS
//         bwmap_block_beat_cnt <= bwmap_block_beat_cnt + 1;
//         if(bwmap_block_beat_cnt == 3) begin
//           bwmap_block_beat_cnt <= 0;
//           if(bwmap_block_cnt == DS_FRAME_BEAT/4-1) begin
//             bwmap_block_cnt <= 0;
//             out_frame_cnt <= out_frame_cnt + 1;
//           end
//           else bwmap_block_cnt <= bwmap_block_cnt + 1;
//         end
//         else bwmap_block_beat_cnt <= bwmap_block_beat_cnt + 1;
// `else
//         bwmap_block_beat_cnt <= bwmap_block_beat_cnt + 1;
//         if(bwmap_block_beat_cnt == 1 && bwmap_block_cnt == FS_FRAME_BEAT/4-1+2) begin // 135432 + 24(PSBd)
//           bwmap_block_cnt <= 0;
//           bwmap_block_beat_cnt <= 0;
//           out_frame_cnt <= out_frame_cnt + 1;
//         end
//         else if(bwmap_block_beat_cnt == 3) begin
//           bwmap_block_beat_cnt <= 0;
//           bwmap_block_cnt <= bwmap_block_cnt + 1;
//         end
//         else bwmap_block_beat_cnt <= bwmap_block_beat_cnt + 1;
// `endif
//       end
//       default: begin
//         bwmap_block_beat_cnt <= 0;
//         bwmap_block_cnt <= 0;
//       end
//     endcase
//   end
// end


generate
  for(ii=0; ii<4; ii++) begin
    always_ff @(posedge clock) begin
      if(reset) begin
        bwmap_block_beat_cnt[ii] <= 0;
        bwmap_block_cnt[ii] <= 0;
      end
      else begin
        case (bwmap_state[ii])
          BW_S_IDLE:begin
            bwmap_block_beat_cnt[ii] <= 0;
            bwmap_block_cnt[ii] <= 0;
          end
          BW_S_CNT: begin
            bwmap_block_beat_cnt[ii] <= bwmap_block_beat_cnt[ii] + 1;
            if(bwmap_block_beat_cnt[ii] == 3) begin
              bwmap_block_beat_cnt[ii] <= 0;
              if(bwmap_block_cnt[ii] == FS_FRAME_BEAT/4-1) begin
                bwmap_block_cnt[ii] <= 0;
              end
              else bwmap_block_cnt[ii] <= bwmap_block_cnt[ii] + 1;
            end
            else bwmap_block_beat_cnt[ii] <= bwmap_block_beat_cnt[ii] + 1;
          end
          default: begin
            bwmap_block_beat_cnt[ii] <= 0;
            bwmap_block_cnt[ii] <= 0;
          end
        endcase
      end
    end
  end
endgenerate


assign schedule_fire = m_axis_fifo_bwmap_tvalid &&
                       m_axis_fifo_bwmap_tready;

always_ff @(posedge clock) begin
  if (reset) begin
    sop_pipeline <= 0;
    scheduled_grant_data <= 0;
  end
  else begin
    sop_pipeline <= {sop_pipeline[MAC_SOP_DELAY_CYCLES-2:0],
                     schedule_fire};
    if (schedule_fire)
      scheduled_grant_data <= {
          profile_delimiter[m_axis_fifo_bwmap_tdata_burst_profile],
          profile_delimiter_length[m_axis_fifo_bwmap_tdata_burst_profile],
          profile_fec[m_axis_fifo_bwmap_tdata_burst_profile],
          m_axis_fifo_bwmap_tdata_grant_size};
  end
end

assign us_sop_out = sop_pipeline[MAC_SOP_DELAY_CYCLES-1];

always_ff @(posedge clock) begin
  if (reset) begin
    for (int profile = 0; profile < 4; profile++) begin
      profile_fec[profile] <= (profile != 0);
      profile_delimiter[profile] <= 64'hA37670C9_00000000;
      profile_delimiter_length[profile] <= 4;
      profile_version[profile] <= 0;
    end
    for (int word_index = 0; word_index < 12; word_index++)
      octet[word_index] <= 0;
  end
  else if (state == S_PLOAM && axis_fifo_rvalid && axis_fifo_rready) begin
    octet[ploam_beat_cnt] <= axis_fifo_rd_tdata;
    if ((ploam_beat_cnt == 11) && (octet[0][15:8] == 8'h01) &&
        ((octet[0][25:16] == 10'h3fe) ||
         (octet[0][25:16] == 10'h3ff))) begin
      profile_version[octet[1][25:24]] <= octet[1][31:28];
      profile_fec[octet[1][25:24]] <= octet[1][16];
      profile_delimiter[octet[1][25:24]] <=
          {octet[1][7:0], octet[2], octet[3][31:8]};
      profile_delimiter_length[octet[1][25:24]] <= octet[1][11:8];
    end
  end
end

// ----------------------------> Output to handshake synchronizer <----------------------------
always_ff @(posedge clock) begin
  if(reset) begin
    grant_size_out_send <= 0;
  end
  else begin
    case(grant_size_out_send)
      0: begin
        if(us_sop_out) begin
          grant_size_out_send <= 1;
          grant_size_out_data <= scheduled_grant_data;
        end
      end
      1: begin
        if(grant_size_out_rcv) grant_size_out_send <= 0;
      end
    endcase 
  end
end

// ----------------------------> PLOAM <----------------------------

// assign onu_id = octet[0][15:0];
// assign ploam_type = octet[0][23:16];
// assign RT_ctrl = octet[1][7:0];
// assign RT_EqD = {octet[2][3:0], octet[1][15:4]};

// always_ff @(posedge clock) begin
//   if(reset) begin
//     for(i = 0; i < 12; i++) octet[i] <= 0;
//   end
//   else begin
//     if(state == S_PLOAM && axis_fifo_rvalid & axis_fifo_rready) begin
//       if(ploam_beat_cnt < 12) octet[ploam_beat_cnt] <= axis_fifo_rd_tdata;
//     end
//   end
// end


endmodule
