//===============================================================================
// Filename        : olt_SFC.sv
// Author          : Che-Wei Chang
// Created On      : 2026-04-29 15:33
//
// Description     : 1. Generate super frame counter (SFC) for scrambler at the
//                      first beat of a FS frame
//===============================================================================

module olt_SFC (
  input         clock,
  input         reset,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input from RS encoder & scrambler)
  // ---------------------------------------------------------
  input         m_axis_tvalid, // from RS encoder
  input         s_axis_tready, // from scrambler
  input         m_axis_tlast, // from RS encoder

  // Frame-based reseed control to scrambler & PHY encap
  output  wire                  sfc_valid,   // 1-cycle pulse, aligned with s_axis_tvalid
  output  wire [50:0]           sfc_out 
);

// ========================================================
// Parameter
// ========================================================

// ========================================================
// Signal define
// ========================================================

reg [50:0] sfc;
reg first;

// ========================================================
// Main code
// ========================================================

// ----------------------------> Counter <----------------------------

always_ff @(posedge clock) begin
  if(reset) begin
    sfc <= 0;
    first <= 1;
  end
  else begin
    if(m_axis_tvalid & s_axis_tready & m_axis_tlast) sfc <= sfc + 1;
    if(m_axis_tvalid & s_axis_tready) first <= m_axis_tlast;
  end
end

// ----------------------------> Output <----------------------------

assign sfc_valid = m_axis_tvalid & s_axis_tready & first;
assign sfc_out = sfc;


endmodule