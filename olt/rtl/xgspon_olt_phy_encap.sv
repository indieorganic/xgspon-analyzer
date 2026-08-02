//===============================================================================
// Filename        : olt_PHY_encap.sv
// Author          : Che-Wei Chang
// Created On      : 2026-04-20 15:00
//
// Description     : Encapsulate the complete 24-byte PSBd and PHY payload.
//===============================================================================

module xgspon_olt_phy_encap #(
  parameter logic [7:0]  OC_PIT = 8'h0c,
  parameter logic [31:0] OC_PON_ID = 32'h12345678,
  parameter logic [8:0]  OC_TOL = 9'h1ff
) (
  input         clock,
  input         reset,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input from FS scrambler)
  // ---------------------------------------------------------
  input         s_axis_tvalid,
  output logic  s_axis_tready,
  input  [31:0] s_axis_tdata,
  input  [3:0]  s_axis_tkeep,
  input         s_axis_tlast,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Master (Output to PHY decapsulator)
  // ---------------------------------------------------------
  output logic         m_axis_tvalid,
  input                m_axis_tready,
  output logic [31:0]  m_axis_tdata,
  output logic [3:0]   m_axis_tkeep,
  output logic         m_axis_tlast,

  output logic         ds_sop_out
);

// ========================================================
// Parameter
// ========================================================

localparam logic [63:0] PSYNC = 64'hC5E51840_FD59BB49; // 8 bytes
localparam logic [63:0] PSBD_SCRAMBLE = 64'h0F0F0F0F_0F0F0F0F;

// Periodic re-framing byte count, matching the fixed FS-frame length assumed
// by xgspon_onu_bit_aligner.sv's own hardcoded PHY_FRAME_LEN parameter
// (135432+16). Without this, S_PAYLOAD only ever ends on a real incoming
// s_axis_tlast -- correct for a single-frame-per-TX_START PS driver, but
// wrong for continuous/multi-frame downstream transmission: a single long
// DMA transfer (many FS frames concatenated, one AXI tlast at the very end)
// would never re-insert PSBd at each frame boundary, and separate
// per-frame TX_START calls hit real AXI4 DMA read-address-phase latency
// between transfers, which -- because this simplified GTH model has no true
// "idle"/comma symbol and simply keeps re-presenting m_axis_tdata's last
// combinational value on the wire every cycle regardless of m_axis_tvalid/
// m_axis_tready -- corrupts the very next PSBd's first half (found
// empirically: xgspon_olt_top.sv's phy_encap_ready_gate freezes phy_encap
// mid-S_PSYNC while waiting for the next transfer's data, so PSYNC[63:32]
// gets re-transmitted for extra cycles before PSYNC[31:0] finally arrives,
// desynchronizing every downstream bit_aligner search or periodic
// re-validation). Triggering the SAME S_PAYLOAD->S_PSYNC transition on this
// internal word count (in addition to real tlast, whichever comes first)
// lets a single continuous multi-frame DMA transfer (no artificial gap
// between frames) drive correct, real, periodic PSBd re-insertion --
// exactly matching sim's own documented "continuously transmitting OLT"
// model in olt_PHY_encap.sv. Harmless to the existing single-frame
// standalone regression: FS_FRAME_WORDS equals its own DMA'd length, so its
// one real tlast and this counter's match land on the identical cycle.
localparam integer FS_FRAME_WORDS = 135432/4; // 33858

typedef enum logic [2:0] { S_IDLE, S_PSYNC, S_SFC, S_OC, S_PAYLOAD } state_t;

// ========================================================
// Signal define
// ========================================================

state_t state, state_next;

logic cnt;

logic [63:0] sfc;
logic [63:0] oc;

logic axis_fifo_wvalid;
logic axis_fifo_wready;
logic [36:0] axis_fifo_wdata;
logic axis_fifo_rvalid;
logic axis_fifo_rready;
logic [36:0] axis_fifo_rdata;
logic [31:0] axis_fifo_rd_tdata;
logic [3:0] axis_fifo_rd_tkeep;
logic axis_fifo_rd_tlast;

logic [15:0] payload_word_cnt;
logic        frame_boundary;

// ========================================================
// Main code
// ========================================================

// ------------------------------------------------------------
// BCH remainder (deg 12) over body bits [63:13] (51 bits), MSB-first
// g(x)=x^12 + x^10 + x^8 + x^5 + x^4 + x^3 + 1
// ------------------------------------------------------------
function [11:0] bch_rem12_51;
  input [50:0] body51;
  reg [11:0] r;
  reg        fb;
  integer    k;
  begin
    r = 12'd0;
    for (k = 50; k >= 0; k = k - 1) begin
      fb = body51[k] ^ r[11];
      r  = {r[10:0], 1'b0};
      if (fb) begin
        r[10] = r[10] ^ 1'b1;
        r[8]  = r[8]  ^ 1'b1;
        r[5]  = r[5]  ^ 1'b1;
        r[4]  = r[4]  ^ 1'b1;
        r[3]  = r[3]  ^ 1'b1;
        r[0]  = r[0]  ^ 1'b1;
      end
    end
    bch_rem12_51 = r;
  end
endfunction

function [63:0] build_hec;
  input [50:0] in;
  reg   [63:0] h;
  reg   [50:0] body51;
  reg   [11:0] rem;
  reg          parity;
  begin
    h = 64'd0;
    h[63:13] = in;

    body51 = h[63:13];
    rem    = bch_rem12_51(body51);
    parity = ^{body51, rem};

    h[12:1] = rem;
    h[0]    = parity;

    build_hec = h;
  end
endfunction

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

// frame_boundary: end-of-FS-frame in the S_PAYLOAD stream, on whichever
// comes first -- a real incoming s_axis_tlast, or this fixed 135432-byte
// periodic word count (see FS_FRAME_WORDS comment above).
assign frame_boundary = axis_fifo_rvalid & axis_fifo_rready &
                         (axis_fifo_rd_tlast | (payload_word_cnt == FS_FRAME_WORDS-1));

// ----------------------------> FSM <----------------------------
always_ff @(posedge clock) begin
  if(reset) state <= S_IDLE;
  else state <= state_next;
end
always_comb begin
  state_next = state;
  unique case (state)
    S_IDLE: state_next = (axis_fifo_rvalid) ? S_PSYNC : S_IDLE;
    S_PSYNC: if(m_axis_tvalid & m_axis_tready && (cnt == 1)) state_next = S_SFC;
    S_SFC: if(m_axis_tvalid & m_axis_tready && (cnt == 1)) state_next = S_OC;
    S_OC: if(m_axis_tvalid & m_axis_tready && (cnt == 1)) state_next = S_PAYLOAD;
    S_PAYLOAD: if(frame_boundary) state_next = S_PSYNC;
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
      S_IDLE: begin
        cnt <= 0;
      end
      S_PSYNC: if(m_axis_tvalid & m_axis_tready) cnt <= cnt + 1;
      S_SFC: if(m_axis_tvalid & m_axis_tready) cnt <= cnt + 1;
      S_OC: if(m_axis_tvalid & m_axis_tready) cnt <= cnt + 1;
    endcase
  end
end

// ----------------------------> Payload word counter <----------------------------
always_ff @(posedge clock) begin
  if(reset) payload_word_cnt <= 0;
  else if(state == S_PAYLOAD && axis_fifo_rvalid & axis_fifo_rready) begin
    if(frame_boundary) payload_word_cnt <= 0;
    else payload_word_cnt <= payload_word_cnt + 1'b1;
  end
end

// ----------------------------> SFC <----------------------------
always_ff @(posedge clock) begin
  if(reset) sfc <= 0;
  else begin
    if(state == S_PAYLOAD && frame_boundary) begin
      sfc <= build_hec(sfc[63:13] + 1); // { SFC, HEC }
    end

  end
end

// ----------------------------> OC <----------------------------
always_ff @(posedge clock) begin
  if(reset) oc <= build_hec({OC_PIT, OC_PON_ID, 2'b00, OC_TOL});
  else begin
    if(state == S_PAYLOAD && frame_boundary) begin
      // OC body = {PIT, PON-ID, R, C, TOL}; R and C are zero for XGS-PON.
      oc <= build_hec({OC_PIT, OC_PON_ID, 2'b00, OC_TOL});
    end
  end
end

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
  case (state)
    S_PSYNC: begin
      m_axis_tvalid = 1;
      m_axis_tdata = (cnt == 0) ? PSYNC[63:32] : PSYNC[31:0];
      m_axis_tkeep = 4'hf;
    end
    S_SFC: begin
      m_axis_tvalid = 1;
      m_axis_tdata = (cnt == 0) ?
                     (sfc[63:32] ^ PSBD_SCRAMBLE[63:32]) :
                     (sfc[31:0] ^ PSBD_SCRAMBLE[31:0]);
      m_axis_tkeep = 4'hf;
    end
    S_OC: begin
      m_axis_tvalid = 1;
      m_axis_tdata = (cnt == 0) ?
                     (oc[63:32] ^ PSBD_SCRAMBLE[63:32]) :
                     (oc[31:0] ^ PSBD_SCRAMBLE[31:0]);
      m_axis_tkeep = 4'hf;
    end
    S_PAYLOAD: begin
      axis_fifo_rready = m_axis_tready;
      m_axis_tvalid = axis_fifo_rvalid;
      m_axis_tdata = axis_fifo_rvalid ? axis_fifo_rd_tdata : 32'hAAAAAAAA;
      m_axis_tkeep = axis_fifo_rvalid ? axis_fifo_rd_tkeep : 0;
      m_axis_tlast = axis_fifo_rvalid ? axis_fifo_rd_tlast : 0;
    end
  endcase
end

assign ds_sop_out = (state == S_PSYNC) && (cnt == 0);

endmodule
