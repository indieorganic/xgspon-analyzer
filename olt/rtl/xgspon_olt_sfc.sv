//===============================================================================
// Filename        : olt_SFC.sv
// Author          : Che-Wei Chang
// Created On      : 2026-04-29 15:33
//
// Description     : 1. Generate super frame counter (SFC) for scrambler at the
//                      first beat of a FS frame
//===============================================================================

module xgspon_olt_sfc (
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

// Periodic re-seed word count, matching xgspon_olt_phy_encap.sv's own
// FS_FRAME_WORDS periodic re-framing counter exactly (same 135432-byte FS
// frame, same tx32/scrambler-input word stream, just observed one pipeline
// stage earlier). Without this, `sfc`/`first` only ever advance on a real
// incoming m_axis_tlast -- correct for a single-frame-per-TX_START DMA, but
// wrong for a single continuous multi-frame DMA transfer (many FS frames
// concatenated, one AXI tlast at the very end): the scrambler would never
// be re-seeded at any internal frame boundary and would simply free-run its
// LFSR continuously across every frame after the first, while
// xgspon_olt_phy_encap (fixed the same way, see its own FS_FRAME_WORDS
// comment) correctly reinserts a fresh incrementing SFC into every frame's
// PSBd -- causing every ONU's descrambler to reseed from that correctly
// advertised SFC while the actual payload bytes were never rescrambled
// with it, corrupting every downstream frame after the first (found
// empirically: HLend/BWmap/PLOAM decode goes to garbage starting exactly at
// frame 2's first payload word, all HLend HEC checks fail, and the ONU's
// downstream framing engine gets stuck in S_DROP for the remainder of the
// multi-frame transfer since S_DROP only ever exits on a real tlast).
// Triggering the SAME reseed on this internal word count (in addition to
// real tlast, whichever comes first) lets a single continuous multi-frame
// DMA transfer drive correct, real, periodic per-frame scrambler reseeding,
// matching phy_encap's PSBd re-insertion cadence exactly. Harmless to the
// existing single-frame standalone regression: FS_FRAME_WORDS equals its
// own DMA'd length, so its one real tlast and this counter's match land on
// the identical cycle.
localparam integer FS_FRAME_WORDS = 135432/4; // 33858

// ========================================================
// Signal define
// ========================================================

reg [50:0] sfc;
reg first;
reg [15:0] word_cnt;

wire fire = m_axis_tvalid & s_axis_tready;
wire frame_boundary = fire & (m_axis_tlast | (word_cnt == FS_FRAME_WORDS-1));

// ========================================================
// Main code
// ========================================================

// ----------------------------> Word counter <----------------------------

always_ff @(posedge clock) begin
  if(reset) word_cnt <= 0;
  else if(fire) begin
    if(frame_boundary) word_cnt <= 0;
    else word_cnt <= word_cnt + 1'b1;
  end
end

// ----------------------------> Counter <----------------------------

always_ff @(posedge clock) begin
  if(reset) begin
    sfc <= 0;
    first <= 1;
  end
  else begin
    if(frame_boundary) sfc <= sfc + 1;
    if(fire) first <= frame_boundary;
  end
end

// ----------------------------> Output <----------------------------

assign sfc_valid = fire & first;
assign sfc_out = sfc;


endmodule