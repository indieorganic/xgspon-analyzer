// XGS-PON analyzer: downstream capture-record builder.
//
// Consumes the demuxed BWmap/PLOAM/XGEM streams produced by the (unmodified,
// reused) onu/rtl/xgspon_onu_ds_framing_engine.sv, plus a passive snoop of
// the raw descrambled byte stream (to recover the HLEND word itself, which
// the framing engine does not expose as a port) and the SFC/OC fields
// exposed by onu/rtl/xgspon_onu_phy_decap.sv, and serializes one fixed-size
// binary record per downstream FS frame out an AXI-Stream master (32-bit,
// consumed by xgspon_axis32_to_axis128 -> xgspon_ana_dma128_wr).
//
// Record layout (108 x 32-bit words = 432 bytes, fixed size -- see
// ana/doc/XGSPON_ANALYZER_FPGA_CORE.md "Captured record format" for the
// authoritative field-by-field description):
//   [0]      seq_num
//   [1]      hlend_raw (as observed on the wire, pre-HEC-correction)
//   [2]      {30'd0, hlend_hec_uncorrectable, hlend_hec_corrected}
//   [3]      bwmap_len   (real allocation-entry count, HEC-corrected HLEND)
//   [4]      ploam_cnt   (real PLOAM message count, HEC-corrected HLEND)
//   [5:6]    ds_sfc {lo,hi} (51 bits, recovered downstream SFC for this frame)
//   [7]      {29'd0, oc_hec_uncorrectable, oc_hec_corrected, oc_hec_valid}
//   [8:9]    oc_body {lo,hi} (51 bits, decoded Operations Control body)
//   [10:17]  BWMAP_CAP (8) raw allocation words, zero-padded/truncated
//   [18:41]  PLOAM_CAP (24) raw PLOAM words (2 x 12-word messages), zero-padded/truncated
//   [42]     xgem_words_seen (real word count observed on the XGEM stream this frame)
//   [43]     {29'd0, xgem_hec_uncorrectable, xgem_hec_corrected, xgem_hec_ok} (first packet only)
//   [44:107] XGEM_CAP (64) raw XGEM words (header+payload, in wire order), zero-padded/truncated
module xgspon_ana_ds_capture #(
  parameter integer BWMAP_CAP = 8,
  parameter integer PLOAM_CAP = 24,
  parameter integer XGEM_CAP  = 64,
  parameter integer FS_FRAME_BEAT = 33858 // matches onu_rtl's hardcoded FS_FRAME_LEN/4 (135432/4)
) (
  input  wire        clock,
  input  wire        reset,

  // Passive snoop of the shared descrambler output bus (same wires already
  // fanned out to the framing engine and the SOP engine -- see the fan-out
  // AND pattern in xgspon_ana_top.sv). fire = snoop_tvalid && snoop_tready.
  input  wire        snoop_tvalid,
  input  wire        snoop_tready,
  input  wire [31:0] snoop_tdata,

  // From xgspon_onu_phy_decap (unmodified, reused)
  input  wire [50:0] phy_decap_sfc_out,
  input  wire        phy_decap_oc_valid,
  input  wire [50:0] phy_decap_oc_body,
  input  wire        phy_decap_oc_hec_valid,
  input  wire        phy_decap_oc_hec_corrected,
  input  wire        phy_decap_oc_hec_uncorrectable,

  // From xgspon_onu_ds_framing_engine (unmodified, reused)
  input  wire        bwmap_tvalid,
  output wire        bwmap_tready,
  input  wire [31:0] bwmap_tdata,
  input  wire        ploam_tvalid,
  output wire        ploam_tready,
  input  wire [31:0] ploam_tdata,

  // From xgspon_ana_xgem_report's passthrough (already sourced from the
  // framing engine's own XGEM port)
  input  wire        xgem_tvalid,
  output wire        xgem_tready,
  input  wire [31:0] xgem_tdata,
  input  wire        xgem_pkt_header_valid,
  input  wire        xgem_pkt_hec_ok,
  input  wire        xgem_pkt_hec_corrected,
  input  wire        xgem_pkt_hec_uncorrectable,

  // Gate: only start capturing a frame's record while the DS write-DMA
  // engine is armed (rx_busy) -- see file header comment in
  // xgspon_ana_top.sv for why (avoids stalling the live decode pipeline
  // behind an un-armed DMA consumer).
  input  wire        dma_rx_busy,

  output wire        m_axis_tvalid,
  input  wire        m_axis_tready,
  output wire [31:0] m_axis_tdata,
  output wire        m_axis_tlast,

  output reg  [31:0] ds_capture_count,
  output reg  [50:0] ds_sfc_status
);
  localparam integer REC_WORDS = 10 + BWMAP_CAP + PLOAM_CAP + 2 + XGEM_CAP;
  localparam integer BWMAP_BASE = 10;
  localparam integer PLOAM_BASE = BWMAP_BASE + BWMAP_CAP;
  localparam integer XGEM_META_BASE = PLOAM_BASE + PLOAM_CAP;
  localparam integer XGEM_BASE = XGEM_META_BASE + 2;

  reg [31:0] rec [0:REC_WORDS-1];

  // ---------------- Frame word-position tracker ----------------
  // Free-running counter over the descrambler's OWN output stream: phy_decap
  // only ever emits S_PAYLOAD words (SFC/OC/PSync already stripped), exactly
  // FS_FRAME_BEAT words per frame, back to back for as long as the bit
  // aligner stays locked -- so position 0 of every such run is always the
  // next frame's HLEND word, with no separate frame_start alignment needed.
  reg [15:0] word_pos;
  wire snoop_fire = snoop_tvalid && snoop_tready;
  wire at_hlend = snoop_fire && (word_pos == 0);
  wire at_tailer = snoop_fire && (word_pos == FS_FRAME_BEAT-1);
  always @(posedge clock) begin
    if (reset) word_pos <= 16'd0;
    else if (snoop_fire) word_pos <= (word_pos == FS_FRAME_BEAT-1) ? 16'd0 : word_pos + 1'b1;
  end

  // ---------------- HLEND capture + local HEC decode ----------------
  reg [31:0] hlend_raw_reg;
  wire [63:0] hlend_codeword = {32'd0, hlend_raw_reg};
  wire [63:0] hlend_corrected;
  wire hlend_hec_valid, hlend_hec_corrected, hlend_hec_uncorrectable;
  xgspon_hec_corrector #(.TRANSMITTED_BITS(32)) u_ds_capture_hlend_hec (
    .codeword_in(hlend_codeword), .codeword_out(hlend_corrected),
    .valid(hlend_hec_valid), .corrected(hlend_hec_corrected),
    .uncorrectable(hlend_hec_uncorrectable)
  );
  wire [10:0] hlend_bwmap_len = hlend_corrected[31:21];
  wire [7:0]  hlend_ploam_cnt = hlend_corrected[20:13];

  // ---------------- OC status latch (pulses once per frame, before HLEND) ----------------
  reg [50:0] oc_body_latched;
  reg oc_hec_valid_latched, oc_hec_corrected_latched, oc_hec_uncorrectable_latched;
  always @(posedge clock) begin
    if (reset) begin
      oc_body_latched <= 51'd0; oc_hec_valid_latched <= 1'b0;
      oc_hec_corrected_latched <= 1'b0; oc_hec_uncorrectable_latched <= 1'b0;
    end else if (phy_decap_oc_valid) begin
      oc_body_latched <= phy_decap_oc_body;
      oc_hec_valid_latched <= phy_decap_oc_hec_valid;
      oc_hec_corrected_latched <= phy_decap_oc_hec_corrected;
      oc_hec_uncorrectable_latched <= phy_decap_oc_hec_uncorrectable;
    end
  end

  // ---------------- Per-frame section capture counters ----------------
  reg [15:0] bwmap_words_captured, ploam_words_captured, xgem_words_captured;
  reg [31:0] xgem_words_seen;
  reg xgem_first_pkt_seen;
  reg xgem_first_hec_ok, xgem_first_hec_corrected, xgem_first_hec_uncorrectable;
  reg capturing; // this frame was properly armed (dma_rx_busy was set at its HLEND)

  assign bwmap_tready = 1'b1; // never stalls the framing engine (fixed cap; extra words dropped)
  assign ploam_tready = 1'b1;
  assign xgem_tready = 1'b1;

  integer bi;
  always @(posedge clock) begin
    if (reset) begin
      hlend_raw_reg <= 32'd0;
      bwmap_words_captured <= 16'd0;
      ploam_words_captured <= 16'd0;
      xgem_words_captured <= 16'd0;
      xgem_words_seen <= 32'd0;
      xgem_first_pkt_seen <= 1'b0;
      xgem_first_hec_ok <= 1'b0; xgem_first_hec_corrected <= 1'b0; xgem_first_hec_uncorrectable <= 1'b0;
      capturing <= 1'b0;
      // Only the sections this block itself writes (BWMAP/PLOAM/XGEM data
      // words) are cleared here; the fixed header/meta words at indices
      // [0:9] and [XGEM_META_BASE:XGEM_META_BASE+1] are owned and reset by
      // the drain always_ff block below -- each rec[] element must have
      // exactly one driving always block.
      for (bi = BWMAP_BASE; bi < PLOAM_BASE + PLOAM_CAP; bi = bi + 1) rec[bi] <= 32'd0;
      for (bi = XGEM_BASE; bi < REC_WORDS; bi = bi + 1) rec[bi] <= 32'd0;
    end else begin
      if (at_hlend) begin
        hlend_raw_reg <= snoop_tdata;
        bwmap_words_captured <= 16'd0;
        ploam_words_captured <= 16'd0;
        xgem_words_captured <= 16'd0;
        xgem_words_seen <= 32'd0;
        xgem_first_pkt_seen <= 1'b0;
        capturing <= dma_rx_busy;
      end

      if (bwmap_tvalid && bwmap_tready) begin
        if (bwmap_words_captured < BWMAP_CAP) begin
          rec[BWMAP_BASE + bwmap_words_captured] <= bwmap_tdata;
          bwmap_words_captured <= bwmap_words_captured + 1'b1;
        end
      end
      if (ploam_tvalid && ploam_tready) begin
        if (ploam_words_captured < PLOAM_CAP) begin
          rec[PLOAM_BASE + ploam_words_captured] <= ploam_tdata;
          ploam_words_captured <= ploam_words_captured + 1'b1;
        end
      end
      if (xgem_tvalid && xgem_tready) begin
        xgem_words_seen <= xgem_words_seen + 1'b1;
        if (xgem_words_captured < XGEM_CAP) begin
          rec[XGEM_BASE + xgem_words_captured] <= xgem_tdata;
          xgem_words_captured <= xgem_words_captured + 1'b1;
        end
      end
      if (xgem_pkt_header_valid && !xgem_first_pkt_seen) begin
        xgem_first_pkt_seen <= 1'b1;
        xgem_first_hec_ok <= xgem_pkt_hec_ok;
        xgem_first_hec_corrected <= xgem_pkt_hec_corrected;
        xgem_first_hec_uncorrectable <= xgem_pkt_hec_uncorrectable;
      end
    end
  end

  // ---------------- Frame-complete -> latch header words, kick off drain ----------------
  reg drain_busy;
  reg [7:0] drain_idx;
  wire drain_take = drain_busy && m_axis_tready;

  always @(posedge clock) begin
    if (reset) begin
      ds_capture_count <= 32'd0;
      ds_sfc_status <= 51'd0;
      drain_busy <= 1'b0;
      drain_idx <= 8'd0;
      rec[0] <= 32'd0; rec[1] <= 32'd0; rec[2] <= 32'd0; rec[3] <= 32'd0; rec[4] <= 32'd0;
      rec[5] <= 32'd0; rec[6] <= 32'd0; rec[7] <= 32'd0; rec[8] <= 32'd0; rec[9] <= 32'd0;
      rec[XGEM_META_BASE] <= 32'd0; rec[XGEM_META_BASE+1] <= 32'd0;
    end else begin
      if (at_tailer && capturing && !drain_busy) begin
        rec[0] <= ds_capture_count;
        rec[1] <= hlend_raw_reg;
        rec[2] <= {30'd0, hlend_hec_uncorrectable, hlend_hec_corrected};
        rec[3] <= {21'd0, hlend_bwmap_len};
        rec[4] <= {24'd0, hlend_ploam_cnt};
        rec[5] <= phy_decap_sfc_out[31:0];
        rec[6] <= {13'd0, phy_decap_sfc_out[50:32]};
        rec[7] <= {29'd0, oc_hec_uncorrectable_latched, oc_hec_corrected_latched, oc_hec_valid_latched};
        rec[8] <= oc_body_latched[31:0];
        rec[9] <= {19'd0, oc_body_latched[50:32]};
        rec[XGEM_META_BASE] <= xgem_words_seen;
        rec[XGEM_META_BASE+1] <= {29'd0, xgem_first_hec_uncorrectable, xgem_first_hec_corrected, xgem_first_hec_ok};
        ds_capture_count <= ds_capture_count + 1'b1;
        ds_sfc_status <= phy_decap_sfc_out;
        drain_busy <= 1'b1;
        drain_idx <= 8'd0;
      end else if (drain_take) begin
        if (drain_idx == REC_WORDS-1) begin
          drain_busy <= 1'b0;
          drain_idx <= 8'd0;
        end else drain_idx <= drain_idx + 1'b1;
      end
    end
  end

  assign m_axis_tvalid = drain_busy;
  assign m_axis_tdata = rec[drain_idx];
  assign m_axis_tlast = drain_busy && (drain_idx == REC_WORDS-1);
endmodule
