// XGS-PON analyzer: upstream capture-record builder.
//
// Consumes the RS(248,216)-stripped upstream payload stream
// (xgspon_rs_decoder32, reused unmodified) together with the grant/allocation
// context CDC'd over from the downstream SOP-engine domain (see
// xgspon_ana_top.sv's grant_meta_cdc_i / alloc snapshot), and serializes one
// fixed-size binary record per upstream burst out an AXI-Stream master.
//
// Record layout (72 x 32-bit words = 288 bytes, fixed size -- see
// ana/doc/XGSPON_ANALYZER_FPGA_CORE.md "Captured record format"):
//   [0]     seq_num
//   [1:2]   raw BWmap allocation word {lo,hi} that produced this grant
//           (same 64-bit wire layout as a downstream BWmap entry: alloc_id
//           [63:50], dbru[49], ploamu[48], start_time[47:32], grant_size[31:16],
//           fwi[15], burst_profile[14:13])
//   [3]     grant_size_words (grant_size * 4 -- the real expected payload word count)
//   [4]     burst_profile_used (0-3)
//   [5]     fec_enable_used
//   [6]     rs_words_seen (real word count observed on the RS-decoder output this burst)
//   [7]     reserved (0)
//   [8:71]  US_PAYLOAD_CAP (64) RS-decoded payload words, zero-padded/truncated
module xgspon_ana_us_capture #(
  parameter integer US_PAYLOAD_CAP = 64
) (
  input  wire        clock,
  input  wire        reset,

  // Grant/allocation context, already CDC'd into this (US) clock domain.
  // arm_pulse marks the start of a scheduled burst (same pulse that arms
  // xgspon_olt_bit_aligner's grant_size_in_valid).
  input  wire        arm_pulse,
  input  wire [63:0] alloc_word,
  input  wire [15:0] grant_size,
  input  wire [1:0]  burst_profile,
  input  wire        fec_enable,

  input  wire        rs_tvalid,
  output wire        rs_tready,
  input  wire [31:0] rs_tdata,
  input  wire        rs_tlast,

  input  wire        dma_rx_busy,

  output wire        m_axis_tvalid,
  input  wire        m_axis_tready,
  output wire [31:0] m_axis_tdata,
  output wire        m_axis_tlast,

  output reg  [31:0] us_capture_count
);
  localparam integer REC_WORDS = 8 + US_PAYLOAD_CAP;
  localparam integer PAYLOAD_BASE = 8;

  reg [31:0] rec [0:REC_WORDS-1];
  assign rs_tready = 1'b1; // passive: never stalls the RS decoder / bit aligner

  reg [15:0] payload_words_captured;
  reg [31:0] rs_words_seen;
  reg capturing;
  integer bi;

  always @(posedge clock) begin
    if (reset) begin
      payload_words_captured <= 16'd0;
      rs_words_seen <= 32'd0;
      capturing <= 1'b0;
      for (bi = PAYLOAD_BASE; bi < REC_WORDS; bi = bi + 1) rec[bi] <= 32'd0;
    end else begin
      if (arm_pulse) begin
        payload_words_captured <= 16'd0;
        rs_words_seen <= 32'd0;
        capturing <= dma_rx_busy;
      end
      if (rs_tvalid && rs_tready) begin
        rs_words_seen <= rs_words_seen + 1'b1;
        if (payload_words_captured < US_PAYLOAD_CAP) begin
          rec[PAYLOAD_BASE + payload_words_captured] <= rs_tdata;
          payload_words_captured <= payload_words_captured + 1'b1;
        end
        // A single arm_pulse can legitimately cover more than one real
        // burst (the analyzer's manual-arm fallback arms once, early, and
        // stays valid indefinitely rather than being re-triggered per
        // burst like a real ONU's own per-grant admission would be -- see
        // xgspon_ana_top.sv's us_manual_arm comment). Resetting these
        // counters only on arm_pulse therefore only works for the first
        // burst after an arm; every subsequent burst's words would append
        // past US_PAYLOAD_CAP instead of starting over at PAYLOAD_BASE,
        // while the next drain still reads from the fixed PAYLOAD_BASE --
        // silently re-emitting the previous burst's stale payload for
        // every capture after the first. Reset here too, one cycle after
        // rs_tlast, so counters are always ready for a new burst
        // regardless of how many bursts a given arm_pulse spans.
        if (rs_tlast) begin
          payload_words_captured <= 16'd0;
          rs_words_seen <= 32'd0;
        end
      end
    end
  end

  // grant_size/burst_profile/fec_enable are latched at arm time -- correct
  // for both arm sources, since both the automatic (SOP-engine-derived) and
  // manual (register-configured) paths already know these values the
  // instant they arm (see xgspon_ana_top.sv's us_grant_size_mux/etc.).
  // alloc_word is different: it only has meaning once the downstream
  // decode chain has actually seen a real BWmap allocation, which the
  // automatic path's arm event is naturally synchronized with (both derive
  // from the same real content) but the manual path's is not -- the manual
  // arm fires immediately off a software register write, typically well
  // before any real downstream traffic has been decoded at all. Latching
  // alloc_word at arm_pulse then reads whatever us_alloc_word_cdc happens
  // to hold at that (possibly much too early) instant -- reset zeros, in
  // the manual-arm case, found empirically as an "alloc_word mismatch"
  // report even though the payload itself captured correctly. Latching it
  // instead at the first real payload word of the burst gives the downstream
  // decode the maximum possible time (the burst's own TEqD scheduling
  // delay) to have populated real content by the time it's sampled,
  // regardless of which arm source fired.
  reg [63:0] alloc_word_latched;
  reg [15:0] grant_size_latched;
  reg [1:0]  burst_profile_latched;
  reg        fec_enable_latched;
  always @(posedge clock) begin
    if (reset) begin
      alloc_word_latched <= 64'd0; grant_size_latched <= 16'd0;
      burst_profile_latched <= 2'd0; fec_enable_latched <= 1'b0;
    end else begin
      if (arm_pulse) begin
        grant_size_latched <= grant_size;
        burst_profile_latched <= burst_profile;
        fec_enable_latched <= fec_enable;
      end
      // Continuously track (not snapshot-once) through the whole burst,
      // freezing naturally once rs_tvalid stops pulsing at burst end: a
      // snapshot at the very first payload word was found, empirically, to
      // still be too early in at least one real timing scenario (the
      // us_alloc_word_cdc static CDC bus -- ~3 destination-clock cycles of
      // latency -- had not yet settled from a ds_last_bwmap_alloc update
      // that landed only ~1 cycle before the bit-aligner's own lock, in a
      // fast-decoding standalone-regression timing case). Tracking every
      // cycle through the burst's full duration means whatever value is
      // held at drain time (well after the last real word) has had the
      // entire burst's worth of settling time, regardless of how early
      // decode and lock happen to race.
      if (rs_tvalid && rs_tready)
        alloc_word_latched <= alloc_word;
    end
  end

  reg drain_busy;
  reg [7:0] drain_idx;
  wire drain_take = drain_busy && m_axis_tready;
  wire rs_burst_done = rs_tvalid && rs_tready && rs_tlast;

  always @(posedge clock) begin
    if (reset) begin
      us_capture_count <= 32'd0;
      drain_busy <= 1'b0;
      drain_idx <= 8'd0;
      rec[0] <= 32'd0; rec[1] <= 32'd0; rec[2] <= 32'd0; rec[3] <= 32'd0;
      rec[4] <= 32'd0; rec[5] <= 32'd0; rec[6] <= 32'd0; rec[7] <= 32'd0;
    end else begin
      if (rs_burst_done && capturing && !drain_busy) begin
        rec[0] <= us_capture_count;
        rec[1] <= alloc_word_latched[31:0];
        rec[2] <= alloc_word_latched[63:32];
        rec[3] <= {16'd0, grant_size_latched} << 2;
        rec[4] <= {30'd0, burst_profile_latched};
        rec[5] <= {31'd0, fec_enable_latched};
        rec[6] <= rs_words_seen + 1'b1; // include this final word
        rec[7] <= 32'd0;
        us_capture_count <= us_capture_count + 1'b1;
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
