//===============================================================================
// Filename        : onu_PHY_decap.sv
// Author          : Che-Wei Chang
// Created On      : 2026-04-20 16:00
//
// Description     : 1. Filter out payload to the next stage
//                   2. Extract SFC for descrambler seed
//===============================================================================

module xgspon_onu_phy_decap (
  input         clock,
  input         reset,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input from PHY encapsulator)
  // ---------------------------------------------------------
  input         s_axis_tvalid,
  output logic  s_axis_tready,
  input  [31:0] s_axis_tdata,
  input  [3:0]  s_axis_tkeep,
  input         s_axis_tlast,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Master (Output to FS descrambler)
  // ---------------------------------------------------------
  output logic         m_axis_tvalid,
  input                m_axis_tready,
  output logic [31:0]  m_axis_tdata,
  output logic [3:0]   m_axis_tkeep,
  output logic         m_axis_tlast,
  output logic         sfc_valid,
  output logic [50:0]  sfc_out,
  output logic         oc_valid,
  output logic [50:0]  oc_body,
  output logic         oc_hec_valid,
  output logic         oc_hec_corrected,
  output logic         oc_hec_uncorrectable
);

// ========================================================
// Parameter
// ========================================================
`ifdef RS
localparam PHY_FRAME_LEN = 155496; //135432;
`else
localparam PHY_FRAME_LEN = 135432;
`endif
localparam PHY_FRAME_WORD_CNT = PHY_FRAME_LEN/4;
localparam logic [63:0] PSYNC = 64'hC5E51840FD59BB49; // 8 bytes
localparam logic [63:0] PSBD_SCRAMBLE = 64'h0F0F0F0F0F0F0F0F;

typedef enum logic [2:0] { S_IDLE, S_PSYNC, S_SFC, S_OC, S_PAYLOAD } state_t;

// ========================================================
// Signal define
// ========================================================

state_t state, state_next;

logic [15:0] cnt;
logic [63:0] sfc;
logic [63:0] oc;
logic first;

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
  if(reset) state <= S_IDLE;
  else state <= state_next;
end
always_comb begin
  state_next = state;
  unique case (state)
    S_IDLE: state_next = (axis_fifo_rvalid) ? S_SFC : S_IDLE;
    S_PSYNC: if(axis_fifo_rvalid & axis_fifo_rready && (cnt == 1)) state_next = S_SFC;
    S_SFC: if(axis_fifo_rvalid & axis_fifo_rready && (cnt == 1)) state_next = S_OC;
    S_OC: if(axis_fifo_rvalid & axis_fifo_rready && (cnt == 1)) state_next = S_PAYLOAD;
    S_PAYLOAD: if(axis_fifo_rvalid & axis_fifo_rready & (cnt == PHY_FRAME_WORD_CNT-1)) state_next = (axis_fifo_rvalid) ? S_PSYNC : S_IDLE;
    default: state_next = state;
  endcase
end

// ----------------------------> Counter <----------------------------
always_ff @(posedge clock) begin
  if(reset) begin
    cnt <= 0;
  end
  else begin
    case (state)
      S_IDLE: cnt <= 0;
      S_PSYNC: if(axis_fifo_rvalid & axis_fifo_rready) cnt <= (cnt == 1) ? 0 : cnt + 1;
      S_SFC: if(axis_fifo_rvalid & axis_fifo_rready) cnt <= (cnt == 1) ? 0 : cnt + 1;
      S_OC: if(axis_fifo_rvalid & axis_fifo_rready) cnt <= (cnt == 1) ? 0 : cnt + 1;
      S_PAYLOAD: if(axis_fifo_rvalid & axis_fifo_rready) cnt <= (cnt == PHY_FRAME_WORD_CNT-1) ? 0 : cnt + 1;
    endcase
  end
end

// ----------------------------> SFC <----------------------------
always_ff @(posedge clock) begin
  if(reset) begin
    sfc <= 0;
    first <= 1;
  end
  else begin
    if(state == S_SFC && axis_fifo_rvalid & axis_fifo_rready) begin
      if(cnt == 0)
        sfc[63:32] <= axis_fifo_rd_tdata ^ PSBD_SCRAMBLE[63:32];
      if(cnt == 1)
        sfc[31:0] <= axis_fifo_rd_tdata ^ PSBD_SCRAMBLE[31:0];
    end
    if(m_axis_tvalid & m_axis_tready) first <= m_axis_tlast;
  end
end

function automatic [11:0] bch_rem12_51(input logic [50:0] body51);
  logic [11:0] remainder;
  logic feedback;
  begin
    remainder = '0;
    for (int bit_index = 50; bit_index >= 0; bit_index--) begin
      feedback = body51[bit_index] ^ remainder[11];
      remainder = {remainder[10:0], 1'b0};
      if (feedback) begin
        remainder[10] ^= 1'b1;
        remainder[8]  ^= 1'b1;
        remainder[5]  ^= 1'b1;
        remainder[4]  ^= 1'b1;
        remainder[3]  ^= 1'b1;
        remainder[0]  ^= 1'b1;
      end
    end
    bch_rem12_51 = remainder;
  end
endfunction

wire [63:0] completed_oc_wire =
    ((state == S_OC) && cnt && axis_fifo_rvalid) ?
    {oc[63:32], axis_fifo_rd_tdata ^ PSBD_SCRAMBLE[31:0]} : 64'd0;
wire [63:0] corrected_oc_wire;
wire corrected_oc_valid;
wire corrected_oc;
wire uncorrectable_oc;

xgspon_hec_corrector u_oc_hec_corrector (
  .codeword_in(completed_oc_wire),
  .codeword_out(corrected_oc_wire),
  .valid(corrected_oc_valid),
  .corrected(corrected_oc),
  .uncorrectable(uncorrectable_oc)
);

// ----------------------------> OC <----------------------------
always_ff @(posedge clock) begin
  if (reset) begin
    oc <= '0;
    oc_valid <= 1'b0;
    oc_body <= '0;
    oc_hec_valid <= 1'b0;
    oc_hec_corrected <= 1'b0;
    oc_hec_uncorrectable <= 1'b0;
  end
  else begin
    oc_valid <= 1'b0;
    oc_hec_corrected <= 1'b0;
    oc_hec_uncorrectable <= 1'b0;
    if (state == S_OC && axis_fifo_rvalid && axis_fifo_rready) begin
      if (cnt == 0)
        oc[63:32] <= axis_fifo_rd_tdata ^ PSBD_SCRAMBLE[63:32];
      else begin
        oc[31:0] <= corrected_oc_wire[31:0];
        oc_body <= corrected_oc_wire[63:13];
        oc_hec_valid <= corrected_oc_valid;
        oc_hec_corrected <= corrected_oc;
        oc_hec_uncorrectable <= uncorrectable_oc;
        oc_valid <= 1'b1;
      end
    end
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
    S_PSYNC: begin
      axis_fifo_rready = 1;
    end
    S_SFC: begin
      axis_fifo_rready = 1;
    end
    S_OC: begin
      axis_fifo_rready = 1;
    end
    S_PAYLOAD: begin
      axis_fifo_rready = m_axis_tready;
      m_axis_tvalid = axis_fifo_rvalid;
      m_axis_tdata = axis_fifo_rd_tdata;
      m_axis_tkeep = axis_fifo_rd_tkeep;
      m_axis_tlast = (cnt == PHY_FRAME_WORD_CNT-1);
    end
  endcase
end

assign sfc_valid = m_axis_tvalid & m_axis_tready & first;
assign sfc_out = sfc[63:13];

endmodule
