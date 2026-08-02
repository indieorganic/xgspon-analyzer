// XGS-PON passive protocol analyzer top level.
//
// RX-only: two independent GTH taps (downstream OLT->ONU, upstream ONU->OLT),
// each decoded by the real XGS-PON protocol stack (reused, unmodified, from
// olt/rtl and onu/rtl -- see ana/doc/XGSPON_ANALYZER_FPGA_CORE.md for the
// full block-by-block provenance table) and DMA'd out to PS memory as fixed
// binary capture records. Never transmits: no gthtxn/gthtxp pins at this
// module's boundary, no AXI4 read channel (nothing is ever fetched from PS
// memory to send).
//
// Downstream (DS) chain (reused from onu/rtl's own RX chain, minus any
// admission/activation gating -- this module reports every allocation/
// PLOAM/XGEM packet unconditionally, it never drops or filters):
//   GTH DS RX -> xgspon_onu_bit_aligner -> xgspon_onu_phy_decap
//             -> xgspon_ds_descrambler32 -> fan out (shared_tready = AND) to:
//                (a) xgspon_onu_ds_framing_engine -> xgspon_ana_xgem_report
//                    -> xgspon_ana_ds_capture -> DS write-DMA
//                (b) xgspon_olt_sop_engine (derives the upstream grant
//                    schedule that arms the US chain below)
//
// Upstream (US) chain (reused from olt/rtl's own RX chain):
//   GTH US RX -> xgspon_olt_bit_aligner (armed from the DS-domain SOP
//                engine's grant metadata, CDC'd over) -> xgspon_ds_descrambler32
//                (separate instance; seed = downstream SFC, CDC'd)
//             -> xgspon_rs_decoder32 -> xgspon_ana_us_capture -> US write-DMA
//
// All of DS bit_aligner/phy_decap/ds_framing_engine and US bit_aligner/
// rs_decoder32 are the *unmodified* files under onu/rtl and olt/rtl; only
// xgspon_ana_*.sv files under ana/rtl are new.
module xgspon_ana_top #(
  parameter integer AXI_ADDR_WIDTH = 40,
  parameter integer AXI_ID_WIDTH = 4,
  parameter integer AXIL_ADDR_WIDTH = 12
) (
  input  wire axi_aclk, input wire axi_aresetn,
  input  wire gtwiz_reset_clk, input wire gtwiz_reset,

  // ---------------- Downstream GTH tap (RX only) ----------------
  input  wire mgtrefclk0_ds_p, input wire mgtrefclk0_ds_n,
  input  wire ds_gthrxn, input wire ds_gthrxp,

  // ---------------- Upstream GTH tap (RX only) ----------------
  input  wire mgtrefclk0_us_p, input wire mgtrefclk0_us_n,
  input  wire us_gthrxn, input wire us_gthrxp,

  output wire irq,

  // ---------------- AXI4-Lite slave (config/status/IRQ) ----------------
  input  wire [AXIL_ADDR_WIDTH-1:0] s_axil_awaddr, input wire s_axil_awvalid, output wire s_axil_awready,
  input  wire [31:0] s_axil_wdata, input wire [3:0] s_axil_wstrb,
  input  wire s_axil_wvalid, output wire s_axil_wready,
  output wire [1:0] s_axil_bresp, output wire s_axil_bvalid, input wire s_axil_bready,
  input  wire [AXIL_ADDR_WIDTH-1:0] s_axil_araddr, input wire s_axil_arvalid, output wire s_axil_arready,
  output wire [31:0] s_axil_rdata, output wire [1:0] s_axil_rresp,
  output wire s_axil_rvalid, input wire s_axil_rready,

  // ---------------- DS capture: AXI4 write-only master ----------------
  output wire [AXI_ID_WIDTH-1:0] m_axi_ds_awid, output wire [AXI_ADDR_WIDTH-1:0] m_axi_ds_awaddr,
  output wire [7:0] m_axi_ds_awlen, output wire [2:0] m_axi_ds_awsize,
  output wire [1:0] m_axi_ds_awburst, output wire m_axi_ds_awvalid, input wire m_axi_ds_awready,
  output wire [127:0] m_axi_ds_wdata, output wire [15:0] m_axi_ds_wstrb,
  output wire m_axi_ds_wlast, output wire m_axi_ds_wvalid, input wire m_axi_ds_wready,
  input  wire [AXI_ID_WIDTH-1:0] m_axi_ds_bid, input wire [1:0] m_axi_ds_bresp,
  input  wire m_axi_ds_bvalid, output wire m_axi_ds_bready,
  output wire [3:0] m_axi_ds_awcache, output wire [2:0] m_axi_ds_awprot, output wire [3:0] m_axi_ds_awqos,

  // ---------------- US capture: AXI4 write-only master ----------------
  output wire [AXI_ID_WIDTH-1:0] m_axi_us_awid, output wire [AXI_ADDR_WIDTH-1:0] m_axi_us_awaddr,
  output wire [7:0] m_axi_us_awlen, output wire [2:0] m_axi_us_awsize,
  output wire [1:0] m_axi_us_awburst, output wire m_axi_us_awvalid, input wire m_axi_us_awready,
  output wire [127:0] m_axi_us_wdata, output wire [15:0] m_axi_us_wstrb,
  output wire m_axi_us_wlast, output wire m_axi_us_wvalid, input wire m_axi_us_wready,
  input  wire [AXI_ID_WIDTH-1:0] m_axi_us_bid, input wire [1:0] m_axi_us_bresp,
  input  wire m_axi_us_bvalid, output wire m_axi_us_bready,
  output wire [3:0] m_axi_us_awcache, output wire [2:0] m_axi_us_awprot, output wire [3:0] m_axi_us_awqos
);
  assign m_axi_ds_awcache = 4'b0011; assign m_axi_ds_awprot = 3'b000; assign m_axi_ds_awqos = 4'b0000;
  assign m_axi_us_awcache = 4'b0011; assign m_axi_us_awprot = 3'b000; assign m_axi_us_awqos = 4'b0000;

  // ==========================================================================
  // Register file
  // ==========================================================================
  wire core_enable, soft_reset, ds_rx_start, us_rx_start;
  wire [63:0] ds_rx_address, us_rx_address, psync;
  wire [31:0] ds_rx_length_bytes, us_rx_length_bytes, ds_frame_bytes;
  wire [7:0] oc_pit; wire [31:0] oc_pon_id; wire [8:0] oc_tol;
  wire [15:0] default_grant_size, teqd_cycles;
  wire [63:0] delimiter[0:3]; wire [3:0] delimiter_length[0:3]; wire profile_fec[0:3];
  wire ds_dma_rx_busy, ds_dma_rx_done, ds_dma_error;
  wire us_dma_rx_busy, us_dma_rx_done, us_dma_error;
  wire ds_locked, us_locked;
  wire [50:0] ds_sfc_axi;
  wire [31:0] ds_capture_count_axi, us_capture_count_axi;

  xgspon_ana_regs #(.ADDR_WIDTH(AXIL_ADDR_WIDTH)) regs_i (
    .aclk(axi_aclk), .aresetn(axi_aresetn),
    .s_axi_awaddr(s_axil_awaddr), .s_axi_awvalid(s_axil_awvalid), .s_axi_awready(s_axil_awready),
    .s_axi_wdata(s_axil_wdata), .s_axi_wstrb(s_axil_wstrb), .s_axi_wvalid(s_axil_wvalid), .s_axi_wready(s_axil_wready),
    .s_axi_bresp(s_axil_bresp), .s_axi_bvalid(s_axil_bvalid), .s_axi_bready(s_axil_bready),
    .s_axi_araddr(s_axil_araddr), .s_axi_arvalid(s_axil_arvalid), .s_axi_arready(s_axil_arready),
    .s_axi_rdata(s_axil_rdata), .s_axi_rresp(s_axil_rresp), .s_axi_rvalid(s_axil_rvalid), .s_axi_rready(s_axil_rready),
    .ds_busy(ds_dma_rx_busy), .us_busy(us_dma_rx_busy), .ds_done(ds_dma_rx_done), .us_done(us_dma_rx_done),
    .ds_dma_error(ds_dma_error), .us_dma_error(us_dma_error), .ds_locked(ds_locked), .us_locked(us_locked),
    .ds_sfc(ds_sfc_axi), .ds_capture_count(ds_capture_count_axi), .us_capture_count(us_capture_count_axi),
    .core_enable(core_enable), .soft_reset(soft_reset), .ds_rx_start(ds_rx_start), .us_rx_start(us_rx_start), .irq(irq),
    .ds_rx_address(ds_rx_address), .ds_rx_length_bytes(ds_rx_length_bytes),
    .us_rx_address(us_rx_address), .us_rx_length_bytes(us_rx_length_bytes),
    .ds_frame_bytes(ds_frame_bytes), .psync(psync), .oc_pit(oc_pit), .oc_pon_id(oc_pon_id), .oc_tol(oc_tol),
    .default_grant_size(default_grant_size), .teqd_cycles(teqd_cycles),
    .delimiter(delimiter), .delimiter_length(delimiter_length), .profile_fec(profile_fec));
  // NOTE: psync/ds_frame_bytes/oc_pit/oc_pon_id/oc_tol/default_grant_size/
  // teqd_cycles/delimiter[]/delimiter_length[]/profile_fec[] are NOT wired
  // into the decode datapath below -- matching the exact same already-
  // accepted limitation in olt/rtl/xgspon_olt_top.sv (OC_PIT/OC_PON_ID/OC_TOL
  // are module parameters, not runtime ports) and onu/rtl/xgspon_onu_top.sv
  // (PSYNC is a bit_aligner parameter; ds_frame_bytes is unused by the
  // HLend-driven framing engine). They exist purely as host-software
  // reference values to compare against what the decode chain actually
  // reports. See the doc's "Current boundary / model limitations" section.

  // ==========================================================================
  // Downstream GTH tap (free-running receiver; no sop_in, no TX)
  // ==========================================================================
  wire ds_rx_usrclk, ds_rx_reset;
  wire [31:0] ds_gth_rx_data;
  gtwizard_ultrascale_0_olt_top gth_ds_i (
    .mgtrefclk0_x0y1_p(mgtrefclk0_ds_p), .mgtrefclk0_x0y1_n(mgtrefclk0_ds_n),
    .ch0_gthrxn_in(ds_gthrxn), .ch0_gthrxp_in(ds_gthrxp),
    .ch0_gthtxn_out(), .ch0_gthtxp_out(),
    .hb_gtwiz_reset_clk_freerun_in(gtwiz_reset_clk), .hb_gtwiz_reset_all_in(gtwiz_reset),
    .sop_in(1'b0), // DS is a continuous free-running receiver: no scheduled-burst concept
    .tx_usrclk2_out(), .tx_reset_out(), .userdata_tx_in(32'd0),
    .rx_usrclk2_out(ds_rx_usrclk), .rx_reset_out(ds_rx_reset), .userdata_rx_out(ds_gth_rx_data),
    .dbg_rx_up(), .rx_data_good(1'b1));

  wire [31:0] ds_aligned_data; wire ds_aligned_valid, ds_bit_aligner_locked, ds_sop_out;
  xgspon_onu_bit_aligner u_ds_bit_aligner (.clk(ds_rx_usrclk), .rst(ds_rx_reset), .rxdata_in(ds_gth_rx_data),
    .aligned_data(ds_aligned_data), .aligned_valid(ds_aligned_valid), .locked(ds_bit_aligner_locked), .ds_sop_out(ds_sop_out));
  assign ds_locked = ds_bit_aligner_locked;
  // Deliberately NOT gated on ~ds_locked, unlike onu/rtl/xgspon_onu_top.sv's
  // own rx_reset_gated (which resets its whole DS chain the instant lock
  // drops, to guarantee a clean FSM restart before the NEXT continuous
  // frame's SFC arrives). Found empirically: with lock-gating, the instant
  // ds_locked drops at the natural end of this analyzer's own captured
  // frame, it resets phy_decap/descrambler/ds_capture immediately -- but a
  // few of the true last payload words are still in flight inside
  // phy_decap's and the descrambler's own internal FIFOs at that exact
  // moment (pipeline latency), so they get wiped before ds_capture's drain
  // FSM ever sees its own frame-complete (at_tailer) trigger, permanently
  // stalling the DS write-DMA. This analyzer's single-shot capture-to-buffer
  // use case cares more about safely draining that final in-flight frame
  // than about clean multi-frame re-sync after a lock drop (which a real
  // continuously-locked deployment practically never hits once acquired) --
  // see the doc's "Current boundary" section.
  wire ds_rx_reset_gated = ds_rx_reset;

  wire phy_decap_tvalid, phy_decap_tready, phy_decap_tlast; wire [31:0] phy_decap_tdata;
  wire phy_decap_sfc_valid; wire [50:0] phy_decap_sfc_out;
  wire phy_decap_oc_valid; wire [50:0] phy_decap_oc_body;
  wire phy_decap_oc_hec_valid, phy_decap_oc_hec_corrected, phy_decap_oc_hec_uncorrectable;
  xgspon_onu_phy_decap u_ds_phy_decap (.clock(ds_rx_usrclk), .reset(ds_rx_reset_gated),
    .s_axis_tvalid(ds_aligned_valid), .s_axis_tready(), .s_axis_tdata(ds_aligned_data), .s_axis_tkeep(4'hf), .s_axis_tlast(1'b0),
    .m_axis_tvalid(phy_decap_tvalid), .m_axis_tready(phy_decap_tready), .m_axis_tdata(phy_decap_tdata), .m_axis_tlast(phy_decap_tlast),
    .sfc_valid(phy_decap_sfc_valid), .sfc_out(phy_decap_sfc_out), .oc_valid(phy_decap_oc_valid), .oc_body(phy_decap_oc_body),
    .oc_hec_valid(phy_decap_oc_hec_valid), .oc_hec_corrected(phy_decap_oc_hec_corrected), .oc_hec_uncorrectable(phy_decap_oc_hec_uncorrectable));

  wire ds_descr_tvalid, ds_descr_tready, ds_descr_tlast; wire [31:0] ds_descr_tdata;
  xgspon_ds_descrambler32 u_ds_descrambler (.clk(ds_rx_usrclk), .rst(ds_rx_reset_gated),
    .frame_start(phy_decap_sfc_valid), .seed_in(phy_decap_sfc_out),
    .s_axis_tdata(phy_decap_tdata), .s_axis_tvalid(phy_decap_tvalid), .s_axis_tready(phy_decap_tready), .s_axis_tlast(phy_decap_tlast),
    .m_axis_tdata(ds_descr_tdata), .m_axis_tvalid(ds_descr_tvalid), .m_axis_tready(ds_descr_tready), .m_axis_tlast(ds_descr_tlast));

  // ---------------- Fan-out (shared_tready = AND), per onu/rtl/xgspon_onu_top.sv's proven pattern ----------------
  wire framing_engine_2_desc_tready, sop_engine_2_desc_tready;
  assign ds_descr_tready = framing_engine_2_desc_tready & sop_engine_2_desc_tready;

  wire ds_bwmap_tvalid, ds_bwmap_tready, ds_bwmap_tlast; wire [31:0] ds_bwmap_tdata;
  wire ds_ploam_tvalid, ds_ploam_tready, ds_ploam_tlast; wire [31:0] ds_ploam_tdata;
  wire ds_xgem_tvalid, ds_xgem_tready, ds_xgem_tlast; wire [31:0] ds_xgem_tdata; wire [3:0] ds_xgem_tkeep;
  wire hlend_hec_corrected_unused, hlend_hec_uncorrectable_unused;
  xgspon_onu_ds_framing_engine u_ds_framing_engine (.clock(ds_rx_usrclk), .reset(ds_rx_reset_gated),
    .s_axis_tvalid(ds_descr_tvalid), .s_axis_tready(framing_engine_2_desc_tready), .s_axis_tdata(ds_descr_tdata),
    .s_axis_tkeep(4'hf), .s_axis_tlast(ds_descr_tlast),
    .m_axis_bwmap_tvalid(ds_bwmap_tvalid), .m_axis_bwmap_tready(ds_bwmap_tready), .m_axis_bwmap_tdata(ds_bwmap_tdata), .m_axis_bwmap_tlast(ds_bwmap_tlast),
    .m_axis_ploam_tvalid(ds_ploam_tvalid), .m_axis_ploam_tready(ds_ploam_tready), .m_axis_ploam_tdata(ds_ploam_tdata), .m_axis_ploam_tlast(ds_ploam_tlast),
    .m_axis_xgem_tvalid(ds_xgem_tvalid), .m_axis_xgem_tready(ds_xgem_tready), .m_axis_xgem_tdata(ds_xgem_tdata), .m_axis_xgem_tkeep(ds_xgem_tkeep), .m_axis_xgem_tlast(ds_xgem_tlast),
    .hlend_hec_corrected(hlend_hec_corrected_unused), .hlend_hec_uncorrectable(hlend_hec_uncorrectable_unused));
  // hlend_hec_corrected/uncorrectable are not consumed here: xgspon_ana_ds_capture
  // independently re-derives the same HEC status (and the raw HLEND word,
  // which this engine does not expose at all) from its own passive snoop of
  // the shared descrambler bus -- see xgspon_ana_ds_capture.sv's header comment.

  wire us_sop_auto, grant_send_ds; wire [84:0] grant_data_ds;
  xgspon_olt_sop_engine u_sop_engine (.clock(ds_rx_usrclk), .reset(ds_rx_reset_gated),
    .ds_sop_in(ds_sop_out),
    .s_axis_tvalid(ds_descr_tvalid), .s_axis_tready(sop_engine_2_desc_tready), .s_axis_tdata(ds_descr_tdata),
    .s_axis_tkeep(4'hf), .s_axis_tlast(ds_descr_tlast),
    .us_sop_out(us_sop_auto),
    .grant_size_out_send(grant_send_ds), .grant_size_out_data(grant_data_ds),
    // Same-domain local ack (no other consumer needs the engine's internal
    // send/rcv handshake held) -- identical idiom to olt/rtl/xgspon_olt_top.sv's
    // own sop_engine_i instantiation.
    .grant_size_out_rcv(grant_send_ds));

  // Track the most recently completed 2-word BWmap allocation entry, so it
  // can ride along with the SOP engine's grant metadata across the CDC into
  // the US domain (the SOP engine itself only exports delimiter/fec/grant_size,
  // not alloc_id/start_time/burst_profile -- see xgspon_ana_us_capture.sv's
  // header comment). Correct as long as at most one allocation is in flight
  // near a given us_sop_out pulse -- true for this analyzer's own regression
  // (one BWmap allocation per frame); documented limitation for busier systems.
  reg [31:0] ds_bwmap_word0_latch; reg ds_bwmap_beat; reg [63:0] ds_last_bwmap_alloc;
  always @(posedge ds_rx_usrclk) begin
    if (ds_rx_reset_gated) begin
      ds_bwmap_beat <= 1'b0; ds_bwmap_word0_latch <= 32'd0; ds_last_bwmap_alloc <= 64'd0;
    end else if (ds_bwmap_tvalid && ds_bwmap_tready) begin
      if (!ds_bwmap_beat) begin ds_bwmap_word0_latch <= ds_bwmap_tdata; ds_bwmap_beat <= 1'b1; end
      else begin ds_last_bwmap_alloc <= {ds_bwmap_word0_latch, ds_bwmap_tdata}; ds_bwmap_beat <= 1'b0; end
    end
  end

  wire xgem_rep_tvalid, xgem_rep_tready, xgem_rep_tlast; wire [31:0] xgem_rep_tdata; wire [3:0] xgem_rep_tkeep;
  wire xgem_pkt_header_valid, xgem_pkt_hec_ok, xgem_pkt_hec_corrected, xgem_pkt_hec_uncorrectable;
  wire [31:0] xgem_pkt_header_word0_unused, xgem_pkt_header_word1_unused;
  xgspon_ana_xgem_report u_xgem_report (.clock(ds_rx_usrclk), .reset(ds_rx_reset_gated),
    .s_axis_tvalid(ds_xgem_tvalid), .s_axis_tready(ds_xgem_tready), .s_axis_tdata(ds_xgem_tdata),
    .s_axis_tkeep(ds_xgem_tkeep), .s_axis_tlast(ds_xgem_tlast),
    .m_axis_tvalid(xgem_rep_tvalid), .m_axis_tready(xgem_rep_tready), .m_axis_tdata(xgem_rep_tdata),
    .m_axis_tkeep(xgem_rep_tkeep), .m_axis_tlast(xgem_rep_tlast),
    .pkt_header_valid(xgem_pkt_header_valid), .pkt_header_word0(xgem_pkt_header_word0_unused), .pkt_header_word1(xgem_pkt_header_word1_unused),
    .pkt_hec_ok(xgem_pkt_hec_ok), .pkt_hec_corrected(xgem_pkt_hec_corrected), .pkt_hec_uncorrectable(xgem_pkt_hec_uncorrectable));

  wire ds_dma_rx_busy_sync;
  xgspon_cdc_static_bus #(.WIDTH(1)) u_ds_dma_busy_cdc (.src_clk(axi_aclk), .src_data(ds_dma_rx_busy), .dest_clk(ds_rx_usrclk), .dest_data(ds_dma_rx_busy_sync));

  wire ds_cap_tvalid, ds_cap_tready, ds_cap_tlast; wire [31:0] ds_cap_tdata;
  wire [31:0] ds_capture_count_w; wire [50:0] ds_sfc_status_w;
  xgspon_ana_ds_capture u_ds_capture (.clock(ds_rx_usrclk), .reset(ds_rx_reset_gated),
    .snoop_tvalid(ds_descr_tvalid), .snoop_tready(ds_descr_tready), .snoop_tdata(ds_descr_tdata),
    .phy_decap_sfc_out(phy_decap_sfc_out), .phy_decap_oc_valid(phy_decap_oc_valid), .phy_decap_oc_body(phy_decap_oc_body),
    .phy_decap_oc_hec_valid(phy_decap_oc_hec_valid), .phy_decap_oc_hec_corrected(phy_decap_oc_hec_corrected),
    .phy_decap_oc_hec_uncorrectable(phy_decap_oc_hec_uncorrectable),
    .bwmap_tvalid(ds_bwmap_tvalid), .bwmap_tready(ds_bwmap_tready), .bwmap_tdata(ds_bwmap_tdata),
    .ploam_tvalid(ds_ploam_tvalid), .ploam_tready(ds_ploam_tready), .ploam_tdata(ds_ploam_tdata),
    .xgem_tvalid(xgem_rep_tvalid), .xgem_tready(xgem_rep_tready), .xgem_tdata(xgem_rep_tdata),
    .xgem_pkt_header_valid(xgem_pkt_header_valid), .xgem_pkt_hec_ok(xgem_pkt_hec_ok),
    .xgem_pkt_hec_corrected(xgem_pkt_hec_corrected), .xgem_pkt_hec_uncorrectable(xgem_pkt_hec_uncorrectable),
    .dma_rx_busy(ds_dma_rx_busy_sync),
    .m_axis_tvalid(ds_cap_tvalid), .m_axis_tready(ds_cap_tready), .m_axis_tdata(ds_cap_tdata), .m_axis_tlast(ds_cap_tlast),
    .ds_capture_count(ds_capture_count_w), .ds_sfc_status(ds_sfc_status_w));

  wire [127:0] ds_cap128_tdata; wire [15:0] ds_cap128_tkeep; wire ds_cap128_tlast, ds_cap128_tvalid, ds_cap128_tready;
  xgspon_axis32_to_axis128 u_ds_cap_width (.clk(ds_rx_usrclk), .rst(ds_rx_reset_gated),
    .s_tdata(ds_cap_tdata), .s_tkeep(4'hf), .s_tlast(ds_cap_tlast), .s_tvalid(ds_cap_tvalid), .s_tready(ds_cap_tready),
    .m_tdata(ds_cap128_tdata), .m_tkeep(ds_cap128_tkeep), .m_tlast(ds_cap128_tlast), .m_tvalid(ds_cap128_tvalid), .m_tready(ds_cap128_tready));

  wire [127:0] ds_dma_rx_tdata; wire [15:0] ds_dma_rx_tkeep; wire ds_dma_rx_tlast, ds_dma_rx_tvalid, ds_dma_rx_tready;
  xgspon_axis_async_fifo u_ds_cap_cdc (.s_clk(ds_rx_usrclk), .s_resetn(!ds_rx_reset_gated),
    .s_tdata(ds_cap128_tdata), .s_tkeep(ds_cap128_tkeep), .s_tlast(ds_cap128_tlast), .s_tvalid(ds_cap128_tvalid), .s_tready(ds_cap128_tready),
    .m_clk(axi_aclk), .m_resetn(axi_aresetn), .m_tdata(ds_dma_rx_tdata), .m_tkeep(ds_dma_rx_tkeep),
    .m_tlast(ds_dma_rx_tlast), .m_tvalid(ds_dma_rx_tvalid), .m_tready(ds_dma_rx_tready));

  xgspon_ana_dma128_wr #(.ADDR_WIDTH(AXI_ADDR_WIDTH), .ID_WIDTH(AXI_ID_WIDTH)) u_ds_dma (
    .aclk(axi_aclk), .aresetn(axi_aresetn && !soft_reset),
    .rx_start(ds_rx_start), .rx_address(ds_rx_address), .rx_length_bytes(ds_rx_length_bytes),
    .rx_busy(ds_dma_rx_busy), .rx_done(ds_dma_rx_done), .dma_error(ds_dma_error),
    .s_axis_rx_tdata(ds_dma_rx_tdata), .s_axis_rx_tkeep(ds_dma_rx_tkeep), .s_axis_rx_tlast(ds_dma_rx_tlast),
    .s_axis_rx_tvalid(ds_dma_rx_tvalid), .s_axis_rx_tready(ds_dma_rx_tready),
    .m_axi_awid(m_axi_ds_awid), .m_axi_awaddr(m_axi_ds_awaddr), .m_axi_awlen(m_axi_ds_awlen), .m_axi_awsize(m_axi_ds_awsize),
    .m_axi_awburst(m_axi_ds_awburst), .m_axi_awvalid(m_axi_ds_awvalid), .m_axi_awready(m_axi_ds_awready),
    .m_axi_wdata(m_axi_ds_wdata), .m_axi_wstrb(m_axi_ds_wstrb), .m_axi_wlast(m_axi_ds_wlast),
    .m_axi_wvalid(m_axi_ds_wvalid), .m_axi_wready(m_axi_ds_wready),
    .m_axi_bid(m_axi_ds_bid), .m_axi_bresp(m_axi_ds_bresp), .m_axi_bvalid(m_axi_ds_bvalid), .m_axi_bready(m_axi_ds_bready));

  // ==========================================================================
  // Grant metadata + last-seen BWmap allocation: DS domain -> US domain CDC.
  // Toggle+double-flop idiom, identical to olt/rtl/xgspon_olt_top.sv's
  // rx_start_toggle/rx_arm_sync/grant_send_toggle/grant_arm_sync pattern
  // (built locally rather than xpm_cdc_handshake/xpm_cdc_pulse, which are
  // not modeled in this project's simulation environment). Widened to 149
  // bits ({last_bwmap_alloc(64), grant_size_out_data(85)}) to also carry the
  // raw allocation snapshot the US capture record needs.
  // ==========================================================================
  wire us_rx_usrclk, us_rx_reset;

  // grant_data_ds (sop_engine's grant_size_out_data) and ds_last_bwmap_alloc
  // only become valid on the SAME ds_rx_usrclk edge that grant_send_ds first
  // pulses (sop_engine registers scheduled_grant_data and asserts
  // grant_size_out_send together, on its own `if(us_sop_out)` branch) --
  // found empirically: toggling ds_grant_send_toggle directly off
  // grant_send_ds gives the 149-bit xgspon_cdc_static_bus CDC essentially no
  // head start over the 1-bit toggle/arm-pulse CDC racing it into the US
  // domain, so the US capture record's alloc/grant_size/fec fields (and the
  // bit aligner's own grant_size_in/delimiter_in) sampled X or stale data.
  // Delaying the toggle by 2 extra ds_rx_usrclk cycles gives the data CDC's
  // own source-side register (SRC_INPUT_REG=1 in xgspon_cdc_static_bus) a
  // comfortable settled value before the arm pulse's independent CDC chain
  // even begins propagating.
  reg grant_send_ds_d1, grant_send_ds_d2;
  always @(posedge ds_rx_usrclk) begin
    if (ds_rx_reset_gated) begin grant_send_ds_d1 <= 1'b0; grant_send_ds_d2 <= 1'b0; end
    else begin grant_send_ds_d1 <= grant_send_ds; grant_send_ds_d2 <= grant_send_ds_d1; end
  end
  reg ds_grant_send_toggle;
  always @(posedge ds_rx_usrclk) if (ds_rx_reset_gated) ds_grant_send_toggle <= 1'b0;
    else if (grant_send_ds_d2) ds_grant_send_toggle <= ~ds_grant_send_toggle;
  (* ASYNC_REG="TRUE" *) reg [2:0] us_grant_arm_sync;
  always @(posedge us_rx_usrclk) if (us_rx_reset) us_grant_arm_sync <= 3'd0;
    else us_grant_arm_sync <= {us_grant_arm_sync[1:0], ds_grant_send_toggle};
  wire us_grant_arm = us_grant_arm_sync[2] ^ us_grant_arm_sync[1];

  wire [148:0] us_grant_meta_cdc;
  xgspon_cdc_static_bus #(.WIDTH(149)) u_grant_meta_cdc (
    .src_clk(ds_rx_usrclk), .src_data({ds_last_bwmap_alloc, grant_data_ds}),
    .dest_clk(us_rx_usrclk), .dest_data(us_grant_meta_cdc));
  wire [63:0] us_alloc_word_cdc = us_grant_meta_cdc[148:85];
  wire [84:0] us_grant_data_cdc = us_grant_meta_cdc[84:0];
  wire [63:0] us_delimiter_cdc = us_grant_data_cdc[84:21];
  wire [3:0]  us_delimiter_length_cdc = us_grant_data_cdc[20:17];
  wire        us_fec_enable_cdc = us_grant_data_cdc[16];
  wire [15:0] us_grant_size_cdc = us_grant_data_cdc[15:0];

  wire [50:0] us_sfc_cdc;
  xgspon_cdc_static_bus #(.WIDTH(51)) u_us_sfc_cdc (
    .src_clk(ds_rx_usrclk), .src_data(phy_decap_sfc_out), .dest_clk(us_rx_usrclk), .dest_data(us_sfc_cdc));

  // ==========================================================================
  // Manual arm fallback for the US bit-aligner, mirroring
  // olt/rtl/xgspon_olt_top.sv's `grant_size_in_valid = grant_arm_auto |
  // rx_arm` exactly (same toggle+double-flop CDC idiom, same priority-mux
  // shape). Needed because xgspon_olt_sop_engine's TEqD-derived automatic
  // arm (us_grant_arm above) has been found, empirically, to fire ~165us
  // late for early/first grants in at least one real system timing
  // scenario (see tb/tb_xgspon_system.sv's own detailed writeup on this,
  // and this module's own regression report) -- a characteristic of the
  // shared sop_engine block, not something specific to this instantiation.
  // olt/rtl/xgspon_olt_top.sv is insured against this by a software-driven
  // RX_START pulse carrying a register-configured grant_size/delimiter;
  // this analyzer already has the equivalent registers (GRANT_TEQD's
  // default_grant_size, PROFILE0's delimiter/delimiter_length/profile_fec)
  // wired out of xgspon_ana_regs.sv but previously left unconnected (see
  // the NOTE above regs_i's instantiation) -- this wires them into the
  // exact same fallback role, driven by the *existing* US_RX_START pulse
  // (which already only gated DMA capture arming before this change; it
  // now also arms the bit-aligner itself, exactly like OLT's RX_START
  // already does double duty for both roles).
  // us_rx_start also (separately, via u_us_dma_busy_cdc further below) CDCs
  // xgspon_ana_dma128_wr's us_dma_rx_busy flag into this same us_rx_usrclk
  // domain, which xgspon_ana_us_capture latches into `capturing` at this
  // very arm edge. Found empirically: without the 2-cycle delay below, that
  // busy-flag CDC and this arm-pulse CDC race each other (comparable
  // latency, same triggering edge), and the arm pulse can win, latching
  // `capturing<=0` before the busy flag has actually arrived -- silently
  // discarding every real capture with no error indication (the bit-aligner
  // and RS decoder still process the burst correctly; only the write-DMA
  // side is skipped). Same fix shape as ds_grant_send_toggle's own
  // grant_send_ds_d1/d2 head-start delay above, applied to this toggle
  // instead of the data CDC, since here it's the busy-flag CDC (not this
  // arm pulse) that needs the head start.
  reg us_rx_start_d1, us_rx_start_d2;
  always @(posedge axi_aclk) begin
    if (!axi_aresetn) begin us_rx_start_d1 <= 1'b0; us_rx_start_d2 <= 1'b0; end
    else begin us_rx_start_d1 <= us_rx_start; us_rx_start_d2 <= us_rx_start_d1; end
  end
  reg us_manual_arm_toggle;
  always @(posedge axi_aclk) if (!axi_aresetn) us_manual_arm_toggle <= 1'b0;
    else if (us_rx_start_d2) us_manual_arm_toggle <= ~us_manual_arm_toggle;
  (* ASYNC_REG="TRUE" *) reg [2:0] us_manual_arm_sync;
  always @(posedge us_rx_usrclk) if (us_rx_reset) us_manual_arm_sync <= 3'd0;
    else us_manual_arm_sync <= {us_manual_arm_sync[1:0], us_manual_arm_toggle};
  wire us_manual_arm = us_manual_arm_sync[2] ^ us_manual_arm_sync[1];

  // Packed width is 1+4+64+16 = 85 bits -- WIDTH and the slice below must
  // match that exactly (an earlier version declared WIDTH(100), which
  // zero-extended the source and shifted every field above grant_size by
  // 15 bits; found empirically via the delimiter arriving as garbage while
  // grant_size, the bottom-most/unaffected field, read correctly).
  wire [84:0] us_manual_cfg_cdc;
  xgspon_cdc_static_bus #(.WIDTH(85)) u_us_manual_cfg_cdc (
    .src_clk(axi_aclk), .src_data({profile_fec[0], delimiter_length[0], delimiter[0], default_grant_size}),
    .dest_clk(us_rx_usrclk), .dest_data(us_manual_cfg_cdc));
  wire        us_manual_fec_cfg        = us_manual_cfg_cdc[84];
  wire [3:0]  us_manual_delimiter_len_cfg = us_manual_cfg_cdc[83:80];
  wire [63:0] us_manual_delimiter_cfg  = us_manual_cfg_cdc[79:16];
  wire [15:0] us_manual_grant_size_cfg = us_manual_cfg_cdc[15:0];

  // Priority-mux per cycle, same shape as OLT's grant_size_in_mux/etc.:
  // whichever arm pulse is active this cycle supplies its own fields, so
  // there is no stale-data mixing between the two sources.
  wire        us_arm_combined       = us_grant_arm | us_manual_arm;
  wire [15:0] us_grant_size_mux     = us_grant_arm ? us_grant_size_cdc      : us_manual_grant_size_cfg;
  wire        us_fec_enable_mux     = us_grant_arm ? us_fec_enable_cdc      : us_manual_fec_cfg;
  wire [3:0]  us_delimiter_len_mux  = us_grant_arm ? us_delimiter_length_cdc: us_manual_delimiter_len_cfg;
  wire [63:0] us_delimiter_mux      = us_grant_arm ? us_delimiter_cdc       : us_manual_delimiter_cfg;

  // ==========================================================================
  // Upstream GTH tap: sop_in is the CDC'd arm pulse (automatic or manual),
  // same as OLT's own US bit-aligner arm (`sop_in(us_sop|us_sop_auto)`).
  // ==========================================================================
  wire [31:0] us_gth_rx_data;
  gtwizard_ultrascale_0_olt_top gth_us_i (
    .mgtrefclk0_x0y1_p(mgtrefclk0_us_p), .mgtrefclk0_x0y1_n(mgtrefclk0_us_n),
    .ch0_gthrxn_in(us_gthrxn), .ch0_gthrxp_in(us_gthrxp),
    .ch0_gthtxn_out(), .ch0_gthtxp_out(),
    .hb_gtwiz_reset_clk_freerun_in(gtwiz_reset_clk), .hb_gtwiz_reset_all_in(gtwiz_reset),
    .sop_in(us_arm_combined),
    .tx_usrclk2_out(), .tx_reset_out(), .userdata_tx_in(32'd0),
    .rx_usrclk2_out(us_rx_usrclk), .rx_reset_out(us_rx_reset), .userdata_rx_out(us_gth_rx_data),
    .dbg_rx_up(), .rx_data_good(1'b1));

  // xgspon_olt_bit_aligner's search runs unconditionally, matching against
  // whatever is in active_delimiter even before any real arm -- and that
  // reg resets to this block's own DELIMITER parameter (default
  // 32'hA37670C9), which is *also* this system's real profile-0 delimiter.
  // olt/rtl's own use of this block is immune because xgspon_olt_top.sv
  // wires a second, testbench-driven manual-arm path (RX_START) that fires
  // early with a real, non-zero grant_size, so by the time the accidental
  // pre-arm match could occur the latched grant_size is already sane. This
  // analyzer has no such manual arm (by design -- DS_RX_START/US_RX_START
  // only gate DMA capture, not the protocol-level arm) and only reaches a
  // legitimate grant_size once the SOP engine's own derived schedule fires.
  //
  // A first attempt overrode this instance's DELIMITER parameter to a
  // "never appears on the wire" constant instead of gating rxdata_in --
  // that alone is not sufficient: the simulator's uninitialized/pre-reset
  // value for the GTH stand-in's userdata_rx_out register can itself
  // transiently read as all-zero for a few cycles right after reset
  // deasserts (confirmed empirically: this analyzer's own standalone
  // regression showed the bit-aligner spuriously locking at time 76ns,
  // ~200us before the real arm, once DELIMITER was changed to 32'h0 --
  // trading one accidental-match value for another). The robust fix has to
  // stop the search from ever seeing *any* uncontrolled pre-arm data, not
  // just avoid one specific pattern. us_armed_once gates rxdata_in itself:
  // before this analyzer's first-ever legitimate arm, the bit-aligner is
  // fed a constant idle pattern (32'haaaaaaaa, the same pattern the real
  // medium genuinely carries during quiet periods) that this codebase's
  // own real-system regression (tb/tb_xgspon_system.sv) already relies on
  // never false-matching a real delimiter. After the first real arm,
  // rxdata_in switches to the genuine wire data permanently -- this only
  // closes the *pre-first-arm* window; it does not change this shared
  // block's behavior for any real system once armed at least once.
  reg us_armed_once;
  always @(posedge us_rx_usrclk) begin
    if (us_rx_reset) us_armed_once <= 1'b0;
    else if (us_arm_combined) us_armed_once <= 1'b1;
  end
  wire [31:0] us_bit_aligner_rxdata = us_armed_once ? us_gth_rx_data : 32'haaaaaaaa;

  wire [31:0] us_aligned_data; wire us_aligned_valid, us_aligned_last, us_bit_aligner_locked;
  xgspon_olt_bit_aligner u_us_bit_aligner (.clk(us_rx_usrclk), .rst(us_rx_reset),
    .grant_size_in_valid(us_arm_combined), .grant_size_in(us_grant_size_mux), .fec_enable_in(us_fec_enable_mux),
    .delimiter_length_in(us_delimiter_len_mux), .delimiter_in(us_delimiter_mux), .rxdata_in(us_bit_aligner_rxdata),
    .aligned_data(us_aligned_data), .aligned_valid(us_aligned_valid), .aligned_last(us_aligned_last), .locked(us_bit_aligner_locked));
  assign us_locked = us_bit_aligner_locked;

  reg us_rx_in_frame;
  always @(posedge us_rx_usrclk) if (us_rx_reset) us_rx_in_frame <= 1'b0;
    else if (us_aligned_valid) us_rx_in_frame <= !us_aligned_last;
  wire us_frame_start = us_aligned_valid && !us_rx_in_frame;

  wire [31:0] us_descr_tdata; wire us_descr_tvalid, us_descr_tready, us_descr_tlast;
  xgspon_ds_descrambler32 u_us_descrambler (.clk(us_rx_usrclk), .rst(us_rx_reset),
    .frame_start(us_frame_start), .seed_in(us_sfc_cdc),
    .s_axis_tdata(us_aligned_data), .s_axis_tvalid(us_aligned_valid), .s_axis_tready(), .s_axis_tlast(us_aligned_last),
    .m_axis_tdata(us_descr_tdata), .m_axis_tvalid(us_descr_tvalid), .m_axis_tready(us_descr_tready), .m_axis_tlast(us_descr_tlast));

  // Latched at arm time and held for the burst's full duration -- unlike
  // the bit-aligner (which latches grant_size/delimiter internally on its
  // own grant_size_in_valid edge) and xgspon_ana_us_capture (which latches
  // its own context at arm_pulse), xgspon_rs_decoder32 samples fec_enable/
  // grant_size every cycle for the whole burst, so it needs a value that
  // stays correct after the single-cycle arm pulse ends -- us_fec_enable_mux/
  // us_grant_size_mux are pure combinational muxes on the (pulsed)
  // us_grant_arm signal and would otherwise snap back to the raw,
  // potentially-stale automatic-path CDC bus one cycle after a manual arm.
  reg us_fec_enable_active; reg [15:0] us_grant_size_active;
  always @(posedge us_rx_usrclk) begin
    if (us_rx_reset) begin us_fec_enable_active <= 1'b0; us_grant_size_active <= 16'd0; end
    else if (us_arm_combined) begin us_fec_enable_active <= us_fec_enable_mux; us_grant_size_active <= us_grant_size_mux; end
  end

  wire [31:0] us_rs_tdata; wire us_rs_tvalid, us_rs_tready, us_rs_tlast;
  xgspon_rs_decoder32 u_us_rs_decoder (.clk(us_rx_usrclk), .rst(us_rx_reset),
    .fec_enable(us_fec_enable_active), .grant_size(us_grant_size_active),
    .s_axis_tdata(us_descr_tdata), .s_axis_tvalid(us_descr_tvalid), .s_axis_tready(us_descr_tready), .s_axis_tlast(us_descr_tlast),
    .m_axis_tdata(us_rs_tdata), .m_axis_tvalid(us_rs_tvalid), .m_axis_tready(us_rs_tready), .m_axis_tlast(us_rs_tlast));
  // xgspon_rs_decoder32 strips the RS(248,216) parity bytes only; it does
  // NOT correct errors (no xgspon_rs_symbol_corrector in this chain) -- see
  // the doc's "Current boundary" section.

  wire us_dma_rx_busy_sync;
  xgspon_cdc_static_bus #(.WIDTH(1)) u_us_dma_busy_cdc (.src_clk(axi_aclk), .src_data(us_dma_rx_busy), .dest_clk(us_rx_usrclk), .dest_data(us_dma_rx_busy_sync));

  wire us_cap_tvalid, us_cap_tready, us_cap_tlast; wire [31:0] us_cap_tdata;
  wire [31:0] us_capture_count_w;
  xgspon_ana_us_capture u_us_capture (.clock(us_rx_usrclk), .reset(us_rx_reset),
    .arm_pulse(us_arm_combined), .alloc_word(us_alloc_word_cdc), .grant_size(us_grant_size_mux),
    .burst_profile(us_alloc_word_cdc[14:13]), .fec_enable(us_fec_enable_mux),
    .rs_tvalid(us_rs_tvalid), .rs_tready(us_rs_tready), .rs_tdata(us_rs_tdata), .rs_tlast(us_rs_tlast),
    .dma_rx_busy(us_dma_rx_busy_sync),
    .m_axis_tvalid(us_cap_tvalid), .m_axis_tready(us_cap_tready), .m_axis_tdata(us_cap_tdata), .m_axis_tlast(us_cap_tlast),
    .us_capture_count(us_capture_count_w));

  wire [127:0] us_cap128_tdata; wire [15:0] us_cap128_tkeep; wire us_cap128_tlast, us_cap128_tvalid, us_cap128_tready;
  xgspon_axis32_to_axis128 u_us_cap_width (.clk(us_rx_usrclk), .rst(us_rx_reset),
    .s_tdata(us_cap_tdata), .s_tkeep(4'hf), .s_tlast(us_cap_tlast), .s_tvalid(us_cap_tvalid), .s_tready(us_cap_tready),
    .m_tdata(us_cap128_tdata), .m_tkeep(us_cap128_tkeep), .m_tlast(us_cap128_tlast), .m_tvalid(us_cap128_tvalid), .m_tready(us_cap128_tready));

  wire [127:0] us_dma_rx_tdata; wire [15:0] us_dma_rx_tkeep; wire us_dma_rx_tlast, us_dma_rx_tvalid, us_dma_rx_tready;
  xgspon_axis_async_fifo u_us_cap_cdc (.s_clk(us_rx_usrclk), .s_resetn(!us_rx_reset),
    .s_tdata(us_cap128_tdata), .s_tkeep(us_cap128_tkeep), .s_tlast(us_cap128_tlast), .s_tvalid(us_cap128_tvalid), .s_tready(us_cap128_tready),
    .m_clk(axi_aclk), .m_resetn(axi_aresetn), .m_tdata(us_dma_rx_tdata), .m_tkeep(us_dma_rx_tkeep),
    .m_tlast(us_dma_rx_tlast), .m_tvalid(us_dma_rx_tvalid), .m_tready(us_dma_rx_tready));

  xgspon_ana_dma128_wr #(.ADDR_WIDTH(AXI_ADDR_WIDTH), .ID_WIDTH(AXI_ID_WIDTH)) u_us_dma (
    .aclk(axi_aclk), .aresetn(axi_aresetn && !soft_reset),
    .rx_start(us_rx_start), .rx_address(us_rx_address), .rx_length_bytes(us_rx_length_bytes),
    .rx_busy(us_dma_rx_busy), .rx_done(us_dma_rx_done), .dma_error(us_dma_error),
    .s_axis_rx_tdata(us_dma_rx_tdata), .s_axis_rx_tkeep(us_dma_rx_tkeep), .s_axis_rx_tlast(us_dma_rx_tlast),
    .s_axis_rx_tvalid(us_dma_rx_tvalid), .s_axis_rx_tready(us_dma_rx_tready),
    .m_axi_awid(m_axi_us_awid), .m_axi_awaddr(m_axi_us_awaddr), .m_axi_awlen(m_axi_us_awlen), .m_axi_awsize(m_axi_us_awsize),
    .m_axi_awburst(m_axi_us_awburst), .m_axi_awvalid(m_axi_us_awvalid), .m_axi_awready(m_axi_us_awready),
    .m_axi_wdata(m_axi_us_wdata), .m_axi_wstrb(m_axi_us_wstrb), .m_axi_wlast(m_axi_us_wlast),
    .m_axi_wvalid(m_axi_us_wvalid), .m_axi_wready(m_axi_us_wready),
    .m_axi_bid(m_axi_us_bid), .m_axi_bresp(m_axi_us_bresp), .m_axi_bvalid(m_axi_us_bvalid), .m_axi_bready(m_axi_us_bready));

  // ==========================================================================
  // Status CDCs into axi_aclk domain (regs_i above): DMA busy/done/error
  // signals are already native to axi_aclk; only the protocol-domain locked
  // bits, recovered SFC, and capture counters need crossing. Mirrors
  // olt/rtl/xgspon_olt_top.sv's axi_sfc_cdc_i precedent for current_sfc.
  // ==========================================================================
  xgspon_cdc_static_bus #(.WIDTH(51)) u_ds_sfc_axi_cdc (.src_clk(ds_rx_usrclk), .src_data(phy_decap_sfc_out), .dest_clk(axi_aclk), .dest_data(ds_sfc_axi));
  xgspon_cdc_static_bus #(.WIDTH(32)) u_ds_capcnt_axi_cdc (.src_clk(ds_rx_usrclk), .src_data(ds_capture_count_w), .dest_clk(axi_aclk), .dest_data(ds_capture_count_axi));
  xgspon_cdc_static_bus #(.WIDTH(32)) u_us_capcnt_axi_cdc (.src_clk(us_rx_usrclk), .src_data(us_capture_count_w), .dest_clk(axi_aclk), .dest_data(us_capture_count_axi));
endmodule
