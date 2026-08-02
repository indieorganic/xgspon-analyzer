//===============================================================================
// Filename        : onu_PHY_encap.sv
// Author          : Che-Wei Chang
// Created On      : 2026-05-05 14:00
//
// Description     : 1. Encapsulate PSBu into scrambled PHY burst payload
//                   2. Preamble, delimiter and FEC controlled by BurstProfile
//                   3. TODO Calculate the exact upstream timing
//                   3. TODO Send upstream PHY burst base on BWmap
//
// Versions        : 1.0 - Fixed preamble count and IPG count for upstream sim
//                   1.1 - Removed fixed IPG, send upstream PHY burst base on
//                         the start of downstream PHY frame
//                   1.2 - Profile-controlled RS(248,216) physical encoding
//===============================================================================

// `define RS

module xgspon_onu_phy_encap (
  input         clock,
  input         reset,
  input  [50:0] upstream_scrambler_seed,
  input         s_axis_burst_profile_tvalid,
  output logic  s_axis_burst_profile_tready,
  input  [151:0] s_axis_burst_profile_tdata,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input from FS scrambler)
  // ---------------------------------------------------------
  input         s_axis_tvalid,
  output logic  s_axis_tready,
  input  [31:0] s_axis_tdata,
  input  [3:0]  s_axis_tkeep,
  input         s_axis_tlast,

  // ---------------------------------------------------------
  // 64-bit AXI Stream Slave (complete corrected BWmap allocation)
  // ---------------------------------------------------------
  input         s_axis_bwmap_tvalid,
  output logic  s_axis_bwmap_tready,
  input  [63:0] s_axis_bwmap_tdata,

  // ---------------------------------------------------------
  // 18-bit AXI Stream Slave (Input from PLOAM Engine)
  // ---------------------------------------------------------
  input         s_axis_eqd_tvalid,
  output logic  s_axis_eqd_tready,
  input  [31:0] s_axis_eqd_tdata,
  input  [1:0]  s_axis_eqd_tuser,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Master (Output to GTH)
  // ---------------------------------------------------------
  output logic         m_axis_tvalid,
  input                m_axis_tready,
  output logic [31:0]  m_axis_tdata,
  output logic [3:0]   m_axis_tkeep,
  output logic         m_axis_tlast,

  input                ds_sop_in
  // output logic         us_sop_out
);

// ========================================================
// Parameter
// ========================================================

localparam logic [63:0] DEFAULT_PREAMBLE = 64'hBB521E26_00000000;
localparam logic [7:0] DEFAULT_PREAMBLE_CNT = 8'h40;
localparam logic [63:0] DEFAULT_DELIMITER = 64'hA37670C9_00000000;

`ifdef RS
localparam FS_FRAME_LEN = 155520;
`else
localparam FS_FRAME_LEN = 135432;
`endif
localparam FS_FRAME_BEAT = FS_FRAME_LEN/4;


typedef enum logic [1:0] { S_IDLE, S_WAIT, S_SEND } state_t;
typedef enum logic [1:0] { SS_IDLE, SS_PREAMBLE, SS_DELIMITER, SS_PAYLOAD } send_state_t;
typedef enum logic [1:0] { BW_S_IDLE, BW_S_TEQD, BW_S_CNT } bwmap_state_t;

parameter logic [23:0]   BW_TREQ   = 10800;  // = 34.722 us; should be 34-36us

integer i;
genvar ii;

// ========================================================
// Signal define
// ========================================================

state_t state, state_next;
send_state_t send_state, send_state_next;
bwmap_state_t bwmap_state [0:3], bwmap_state_next[0:3];

logic [23:0] timer_cnt;
logic [7:0] preamble_cnt;
logic delimiter_word_index;

// Payload FIFO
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
logic [55:0] s_axis_fifo_bwmap_tdata;
logic [1:0] s_axis_fifo_bwmap_tuser;
logic m_axis_fifo_bwmap_tvalid;
logic m_axis_fifo_bwmap_tready;
logic [55:0] m_axis_fifo_bwmap_tdata;
logic [1:0] m_axis_fifo_bwmap_tuser;

logic [31:0] EqD;

logic [1:0] in_eqd_ctrl;
logic [31:0] in_eqd;

logic [23:0] teqd_cyc_cnt;
logic [23:0] tedq_cnt [0:3];
logic tedq_start [0:3];
logic [1:0] frame_cnt;

logic [1:0] bwmap_block_beat_cnt [0:3];
logic [15:0] bwmap_block_cnt [0:3];

logic us_fire;
logic [1:0] active_burst_profile;
logic [13:0] active_alloc_id;
logic active_dbru;
logic active_ploamu;
logic [15:0] active_start_time;
logic [15:0] active_grant_size;
logic active_fwi;
logic [17:0] active_payload_words;
logic active_fec_enabled;
logic [63:0] active_preamble;
logic [7:0] active_preamble_count;
logic [63:0] active_delimiter;
logic [3:0] active_preamble_length;
logic [3:0] active_delimiter_length;
logic profile_fec [0:3];
logic [63:0] profile_preamble [0:3];
logic [7:0] profile_preamble_count [0:3];
logic [63:0] profile_delimiter [0:3];
logic [3:0] profile_delimiter_length [0:3];
logic [3:0] profile_preamble_length [0:3];
logic [3:0] profile_version [0:3];
logic payload_first;
wire payload_scrambler_tvalid;
wire payload_scrambler_tready;
wire [31:0] payload_scrambler_tdata;
wire payload_scrambler_tlast;
wire fec_encoder_tvalid;
wire fec_encoder_tready;
wire [31:0] fec_encoder_tdata;
wire fec_encoder_tlast;
wire rs_encoder_tvalid;
wire rs_encoder_tready;
wire [31:0] rs_encoder_tdata;
wire rs_encoder_tlast;
wire source_window = (active_fec_enabled &&
                      (send_state == SS_PREAMBLE) &&
                      (preamble_cnt >= active_preamble_count-2)) ||
                     (send_state == SS_DELIMITER) ||
                     (send_state == SS_PAYLOAD);
wire [1:0] active_preamble_words =
    (active_preamble_length > 4) ? 2 : 1;
wire [8:0] active_preamble_total_words =
    active_preamble_count * active_preamble_words;

// ========================================================
// Main code
// ========================================================

// ----------------------------> AXIS FIFO <----------------------------

simple_fifo #(
  .WIDTH(37),
  .DEPTH(16)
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
  if(reset) state <= S_WAIT;
  else state <= state_next;
end
always_comb begin
  state_next = state;
  unique case (state)
    // S_IDLE: state_next = (ds_sop_in) ? S_WAIT : S_IDLE;
    S_WAIT: if(us_fire) state_next = S_SEND;
    S_SEND: if(axis_fifo_rvalid & axis_fifo_rready & axis_fifo_rd_tlast) state_next = S_WAIT;
    default: state_next = state;
  endcase
end

// --------------------------> Timer Counter <--------------------------
always_ff @(posedge clock) begin
  if(reset) begin
    timer_cnt <= 0;
  end
  else begin
    case (state)
      S_IDLE: timer_cnt <= 0;
      S_WAIT: timer_cnt <= timer_cnt + 1;
    endcase
  end
end

// ----------------------------> SEND FSM <----------------------------
always_ff @(posedge clock) begin
  if(reset) send_state <= SS_IDLE;
  else send_state <= send_state_next;
end
always_comb begin
  send_state_next = send_state;
  unique case (send_state)
    SS_IDLE: begin
      if (state != S_SEND)
        send_state_next = SS_IDLE;
      else if (active_preamble_count != 0)
        send_state_next = SS_PREAMBLE;
      else if (active_delimiter_length != 0)
        send_state_next = SS_DELIMITER;
      else
        send_state_next = SS_PAYLOAD;
    end
    SS_PREAMBLE: if(m_axis_tvalid & m_axis_tready &&
                    (preamble_cnt == active_preamble_total_words-1))
                   send_state_next = (active_delimiter_length == 0) ?
                                     SS_PAYLOAD : SS_DELIMITER;
    SS_DELIMITER: if(m_axis_tvalid & m_axis_tready &&
                     ((active_delimiter_length <= 4) ||
                      delimiter_word_index))
                    send_state_next = SS_PAYLOAD;
    SS_PAYLOAD: if(payload_scrambler_tvalid & m_axis_tready &
                   payload_scrambler_tlast) send_state_next = SS_IDLE;
    default: send_state_next = send_state;
  endcase
end

// ----------------------------> Counter <----------------------------
always_ff @(posedge clock) begin
  if(reset) begin
    preamble_cnt <= 0;
  end
  else begin
    case (send_state)
      SS_IDLE: preamble_cnt <= 0;
      SS_PREAMBLE: if(m_axis_tvalid) preamble_cnt <= preamble_cnt + 1;
    endcase
  end
end

always_ff @(posedge clock) begin
  if(reset)
    payload_first <= 1'b1;
  else begin
    if((send_state == SS_IDLE) ||
       ((send_state == SS_PREAMBLE) &&
        (!active_fec_enabled ||
         (preamble_cnt < active_preamble_count-2))))
      payload_first <= 1'b1;
    else if(fec_encoder_tvalid && fec_encoder_tready)
      payload_first <= 1'b0;
  end
end

always_ff @(posedge clock) begin
  if (reset || (send_state != SS_DELIMITER))
    delimiter_word_index <= 1'b0;
  else if (m_axis_tvalid && m_axis_tready &&
           (active_delimiter_length > 4))
    delimiter_word_index <= ~delimiter_word_index;
end

xgspon_ds_scrambler32 u_upstream_scrambler (
  .clk(clock),
  .rst(reset),
  .frame_start(payload_first),
  .seed_in(upstream_scrambler_seed),
  .s_axis_tdata(fec_encoder_tdata),
  .s_axis_tvalid(fec_encoder_tvalid),
  .s_axis_tready(fec_encoder_tready),
  .s_axis_tlast(fec_encoder_tlast),
  .m_axis_tdata(payload_scrambler_tdata),
  .m_axis_tvalid(payload_scrambler_tvalid),
  .m_axis_tready(m_axis_tready && (send_state == SS_PAYLOAD)),
  .m_axis_tlast(payload_scrambler_tlast)
);

xgspon_rs_encoder32 u_upstream_rs_encoder (
  .clk(clock),
  .rst(reset),
  .fec_enable(active_fec_enabled),
  .s_axis_tdata(axis_fifo_rd_tdata),
  .s_axis_tvalid(axis_fifo_rvalid && source_window &&
                 active_fec_enabled),
  .s_axis_tready(rs_encoder_tready),
  .s_axis_tlast(axis_fifo_rd_tlast),
  .m_axis_tdata(rs_encoder_tdata),
  .m_axis_tvalid(rs_encoder_tvalid),
  .m_axis_tready(fec_encoder_tready),
  .m_axis_tlast(rs_encoder_tlast)
);

assign fec_encoder_tdata = active_fec_enabled ? rs_encoder_tdata :
                                                axis_fifo_rd_tdata;
assign fec_encoder_tvalid = active_fec_enabled ? rs_encoder_tvalid :
                                                 (axis_fifo_rvalid &&
                                                  source_window);
assign fec_encoder_tlast = active_fec_enabled ? rs_encoder_tlast :
                                                axis_fifo_rd_tlast;
assign payload_scrambler_tready = active_fec_enabled ? rs_encoder_tready :
                                                       fec_encoder_tready;

// ----------------------------> Output <----------------------------
logic tvalid;
always_ff @(posedge clock) begin
  if(reset) tvalid <= 0;
  else tvalid <= m_axis_tvalid;
end

always_comb begin
  axis_fifo_rready = 0;
  m_axis_tvalid = 0;
  m_axis_tdata = 0;
  m_axis_tkeep = 0;
  m_axis_tlast = 0;
  case (send_state)
    SS_PREAMBLE: begin
      if (active_fec_enabled &&
          (preamble_cnt >= active_preamble_count-2))
        axis_fifo_rready = payload_scrambler_tready;
      m_axis_tvalid = 1;
      m_axis_tdata = ((active_preamble_length > 4) && preamble_cnt[0]) ?
                     active_preamble[31:0] : active_preamble[63:32];
      if ((active_preamble_length > 4) && preamble_cnt[0]) begin
        case (active_preamble_length - 4)
          1: m_axis_tkeep = 4'b1000;
          2: m_axis_tkeep = 4'b1100;
          3: m_axis_tkeep = 4'b1110;
          default: m_axis_tkeep = 4'b1111;
        endcase
      end
      else if (active_preamble_length <= 4) begin
        case (active_preamble_length)
          1: m_axis_tkeep = 4'b1000;
          2: m_axis_tkeep = 4'b1100;
          3: m_axis_tkeep = 4'b1110;
          default: m_axis_tkeep = 4'b1111;
        endcase
      end
      else m_axis_tkeep = 4'b1111;
    end
    SS_DELIMITER: begin
      // Prefetch the first payload word while the delimiter is transmitted so
      // the registered scrambler introduces no gap on the serial interface.
      axis_fifo_rready = payload_scrambler_tready;
      m_axis_tvalid = 1;
      m_axis_tdata = delimiter_word_index ?
                     active_delimiter[31:0] : active_delimiter[63:32];
      if (delimiter_word_index) begin
        case (active_delimiter_length - 4)
          1: m_axis_tkeep = 4'b1000;
          2: m_axis_tkeep = 4'b1100;
          3: m_axis_tkeep = 4'b1110;
          default: m_axis_tkeep = 4'b1111;
        endcase
      end
      else if (active_delimiter_length <= 4) begin
        case (active_delimiter_length)
          1: m_axis_tkeep = 4'b1000;
          2: m_axis_tkeep = 4'b1100;
          3: m_axis_tkeep = 4'b1110;
          default: m_axis_tkeep = 4'b1111;
        endcase
      end
      else m_axis_tkeep = 4'b1111;
    end
    SS_PAYLOAD: begin
      axis_fifo_rready = payload_scrambler_tready;
      m_axis_tvalid = payload_scrambler_tvalid;
      m_axis_tdata = payload_scrambler_tdata;
      m_axis_tkeep = payload_scrambler_tvalid ? 4'hf : 0;
      m_axis_tlast = payload_scrambler_tlast;
    end
  endcase
end

// assign us_sop_out = (send_state == SS_PREAMBLE) && (preamble_cnt == 0);


// ----------------------------> BWmap <----------------------------


assign in_eqd_ctrl = s_axis_eqd_tuser;
assign in_eqd = s_axis_eqd_tdata;
assign s_axis_eqd_tready = 1;
assign in_edq_fire = s_axis_eqd_tvalid & s_axis_eqd_tready;
always_ff @(posedge clock) begin
  if(reset) EqD <= 0;
  else begin
    if(in_edq_fire) begin
      case(in_eqd_ctrl[0])
        0: begin
          case (in_eqd_ctrl[1])
            0: EqD <= EqD + in_eqd;
            1: EqD <= EqD - in_eqd;
          endcase
        end
        1: EqD <= in_eqd;
      endcase
    end
    else EqD <= EqD;
  end
end


assign teqd_cyc_cnt = BW_TREQ + EqD;

// ----------------------------> BWmap FSM <----------------------------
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
      if(frame_cnt == i && ds_sop_in) tedq_start[i] <= 1;
    end
    if(ds_sop_in) frame_cnt <= (frame_cnt != 3) ? frame_cnt + 1 : 0;
  end
end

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
      .TDATA_WIDTH(56),               // DECIMAL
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
      .s_axis_tkeep(7'b0),
      .s_axis_tstrb(7'b0),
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

assign s_axis_fifo_bwmap_tvalid =
    s_axis_bwmap_tvalid && (s_axis_bwmap_tdata[47:32] != 16'hFFFF);
assign s_axis_bwmap_tready      = s_axis_fifo_bwmap_tready;
assign s_axis_fifo_bwmap_tdata  = {5'b0, s_axis_bwmap_tdata[63:13]};
assign s_axis_fifo_bwmap_tuser  = frame_cnt-1;
wire [15:0] queued_start_time = m_axis_fifo_bwmap_tdata[34:19];
wire [15:0] queued_scheduled_block =
    (queued_start_time == 0) ? 0 : queued_start_time - 1'b1;
assign m_axis_fifo_bwmap_tready = (bwmap_block_cnt[0] == queued_scheduled_block) && (m_axis_fifo_bwmap_tuser == 0) && (bwmap_state[0] == BW_S_CNT) ||
                                  (bwmap_block_cnt[1] == queued_scheduled_block) && (m_axis_fifo_bwmap_tuser == 1) && (bwmap_state[1] == BW_S_CNT) ||
                                  (bwmap_block_cnt[2] == queued_scheduled_block) && (m_axis_fifo_bwmap_tuser == 2) && (bwmap_state[2] == BW_S_CNT) ||
                                  (bwmap_block_cnt[3] == queued_scheduled_block) && (m_axis_fifo_bwmap_tuser == 3) && (bwmap_state[3] == BW_S_CNT);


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

assign us_fire = (m_axis_fifo_bwmap_tvalid && m_axis_fifo_bwmap_tready);

// Latch the profile selected by the allocation at the exact scheduling event.
// This is the profile context for the complete upstream PHY burst.
always_ff @(posedge clock) begin
  logic [17:0] overhead_words;
  logic [17:0] total_words;
  if (reset) begin
    active_burst_profile <= 2'b00;
    active_alloc_id <= 0;
    active_dbru <= 0;
    active_ploamu <= 0;
    active_start_time <= 0;
    active_grant_size <= 0;
    active_fwi <= 0;
    active_payload_words <= 0;
  end
  else if (us_fire) begin
    active_alloc_id <= m_axis_fifo_bwmap_tdata[50:37];
    active_dbru <= m_axis_fifo_bwmap_tdata[36];
    active_ploamu <= m_axis_fifo_bwmap_tdata[35];
    active_start_time <= m_axis_fifo_bwmap_tdata[34:19];
    active_grant_size <= m_axis_fifo_bwmap_tdata[18:3];
    active_fwi <= m_axis_fifo_bwmap_tdata[2];
    active_burst_profile <= m_axis_fifo_bwmap_tdata[1:0];
    total_words = {m_axis_fifo_bwmap_tdata[18:3], 2'b00};
    overhead_words = (m_axis_fifo_bwmap_tdata[36] ? 18'd1 : 18'd0) +
                     (m_axis_fifo_bwmap_tdata[35] ? 18'd12 : 18'd0);
    active_payload_words <= (total_words > overhead_words) ?
                            total_words - overhead_words : 18'd0;
  end
end

assign s_axis_burst_profile_tready = 1'b1;
always_ff @(posedge clock) begin
  if (reset) begin
    active_fec_enabled <= 1'b0;
    active_preamble <= DEFAULT_PREAMBLE;
    active_preamble_count <= DEFAULT_PREAMBLE_CNT;
    active_delimiter <= DEFAULT_DELIMITER;
    active_preamble_length <= 4;
    active_delimiter_length <= 4;
    for (int profile = 0; profile < 4; profile++) begin
      profile_fec[profile] <= (profile != 0);
      profile_preamble[profile] <= DEFAULT_PREAMBLE;
      profile_preamble_count[profile] <= DEFAULT_PREAMBLE_CNT;
      profile_delimiter[profile] <= DEFAULT_DELIMITER;
      profile_delimiter_length[profile] <= 4;
      profile_preamble_length[profile] <= 4;
      profile_version[profile] <= 0;
    end
  end
  else begin
    if (s_axis_burst_profile_tvalid) begin
      profile_version[s_axis_burst_profile_tdata[147:146]] <=
          s_axis_burst_profile_tdata[151:148];
      profile_fec[s_axis_burst_profile_tdata[147:146]] <=
          s_axis_burst_profile_tdata[145];
      profile_delimiter[s_axis_burst_profile_tdata[147:146]] <=
          s_axis_burst_profile_tdata[140:77];
      profile_delimiter_length[s_axis_burst_profile_tdata[147:146]] <=
          s_axis_burst_profile_tdata[144:141];
      profile_preamble_length[s_axis_burst_profile_tdata[147:146]] <=
          s_axis_burst_profile_tdata[76:73];
      profile_preamble_count[s_axis_burst_profile_tdata[147:146]] <=
          s_axis_burst_profile_tdata[72:65];
      profile_preamble[s_axis_burst_profile_tdata[147:146]] <=
          s_axis_burst_profile_tdata[64:1];
    end
    if (us_fire) begin
      active_fec_enabled <=
          profile_fec[m_axis_fifo_bwmap_tdata[1:0]];
      active_preamble <=
          profile_preamble[m_axis_fifo_bwmap_tdata[1:0]];
      active_preamble_count <=
          profile_preamble_count[m_axis_fifo_bwmap_tdata[1:0]];
      active_delimiter <=
          profile_delimiter[m_axis_fifo_bwmap_tdata[1:0]];
      active_preamble_length <=
          profile_preamble_length[m_axis_fifo_bwmap_tdata[1:0]];
      active_delimiter_length <=
          profile_delimiter_length[m_axis_fifo_bwmap_tdata[1:0]];
    end
  end
end


endmodule
