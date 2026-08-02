`timescale 1ps / 1ps

// ==========================================================================
// TB TOP to sim the whole PON including OLT and ONU(s)
// ==========================================================================

module tb_xgspon_analyzer;


  // ==========================================================================
  // Parameters
  // ==========================================================================
  
  parameter C_AXIS_DATA_WIDTH = 32;
  parameter C_AXIS_KEEP_WIDTH = C_AXIS_DATA_WIDTH / 8;
  
  // --- 輸入檔案名稱
  parameter FILENAME = "/data/XGS-PON_analyzer/xgspon_analyzer/tb/ds_frame.hex";
  // --- 每行的總字節數
  parameter LINE_TOTAL_BYTES = 135432;

  parameter PAT_NUM = 10;
  localparam DS_HEADER_WORDS = 1 + (8 * 2) + (1 * 12);
  localparam EXPECTED_US_BURSTS = 15;
  localparam GRANT_SIZE = 32;
  localparam DUAL_GRANT_FRAMES = 6;
  localparam ONU1_DUAL_START_TIME = 16'h0004;
  localparam ONU2_DUAL_START_TIME = 16'h0040;
  localparam ONU1_DUAL_BURST_PROFILE = 2'd1;
  localparam ONU2_DUAL_BURST_PROFILE = 2'd2;
  localparam EXPECTED_PREAMBLE_WORDS =
      (3 * 64) + (DUAL_GRANT_FRAMES * 16) +
      (DUAL_GRANT_FRAMES * 20);
  localparam integer US_CLOCK_KHZ = 311040;
  localparam integer RESPONSE_MIN_CYCLES =
      (US_CLOCK_KHZ * 34 + 999) / 1000;
  localparam integer RESPONSE_MAX_CYCLES =
      (US_CLOCK_KHZ * 36) / 1000;
  localparam logic [50:0] EXPECTED_OC_BODY =
      {8'h0c, 32'h12345678, 2'b00, 9'h1ff};

  // ==========================================================================
  // Clock / Reset
  // ==========================================================================
  reg mgtrefclk0_x0y1;
  reg gtwiz_clk;
  reg gtwiz_reset;

  initial begin
    gtwiz_clk = 1'b0;
    forever #2000 gtwiz_clk = ~gtwiz_clk; // 250MHz Clock (4ns period)
  end

  initial begin
    gtwiz_reset = 1'b1;
    repeat (20) @(posedge gtwiz_clk);
    gtwiz_reset = 1'b0;
  end

  initial begin
    mgtrefclk0_x0y1 = 1'b0;
    forever
      mgtrefclk0_x0y1 = #3215 ~mgtrefclk0_x0y1; // 155.52MHz Clock (6.43ns period)
  end

`ifdef FAKE_CLK
  wire fake_clk;
  assign fake_clk = gtwiz_clk;
`endif
  

  // ==========================================================================
  // Testbench Signals
  // ==========================================================================
  
  // --- GT connection
  wire                           ch0_gthn_us, ch0_gthp_us;
  wire                           ch0_gthn_us_onu1, ch0_gthp_us_onu1;
  wire                           ch0_gthn_us_onu2, ch0_gthp_us_onu2;
  wire                           ch0_gthn_ds, ch0_gthp_ds;

  wire                           sop;

  // --- OLT clock and reset
  wire                           olt_tx_usrclk2;
  wire                           olt_tx_reset;
  wire                           olt_rx_usrclk2;
  wire                           olt_rx_reset;
  // --- OLT Slave Interface (Inputs to DUT)
  reg                            s_axis_olt_tvalid;
  wire                           s_axis_olt_tready;
  reg  [C_AXIS_DATA_WIDTH-1:0]   s_axis_olt_tdata;
  reg  [C_AXIS_KEEP_WIDTH-1:0]   s_axis_olt_tkeep;
  reg                            s_axis_olt_tlast;
  // --- OLT Master Interface (Outputs from DUT)
  wire                           m_axis_olt_tvalid;
  reg                            m_axis_olt_tready;
  wire [C_AXIS_DATA_WIDTH-1:0]   m_axis_olt_tdata;
  wire [C_AXIS_KEEP_WIDTH-1:0]   m_axis_olt_tkeep;
  wire                           m_axis_olt_tlast;

  // --- ONU clock and reset
  wire                           onu_tx_usrclk2;
  wire                           onu_tx_reset;
  wire                           onu_rx_usrclk2;
  wire                           onu_rx_reset;
  // --- ONU Slave Interface (Inputs to DUT)
  reg                            s_axis_onu_tvalid;
  wire                           s_axis_onu_tready;
  reg  [C_AXIS_DATA_WIDTH-1:0]   s_axis_onu_tdata;
  reg  [C_AXIS_KEEP_WIDTH-1:0]   s_axis_onu_tkeep;
  reg                            s_axis_onu_tlast;
  // --- ONU Master Interface (Outputs from DUT)
  wire                           m_axis_onu_tvalid;
  reg                            m_axis_onu_tready;
  wire [C_AXIS_DATA_WIDTH-1:0]   m_axis_onu_tdata;
  wire [C_AXIS_KEEP_WIDTH-1:0]   m_axis_onu_tkeep;
  wire                           m_axis_onu_tlast;

  // --- ONU2 clock/reset and AXI interfaces
  wire                           onu2_tx_usrclk2;
  wire                           onu2_tx_reset;
  wire                           onu2_rx_usrclk2;
  wire                           onu2_rx_reset;
  reg                            s_axis_onu2_tvalid;
  wire                           s_axis_onu2_tready;
  reg  [C_AXIS_DATA_WIDTH-1:0]   s_axis_onu2_tdata;
  reg  [C_AXIS_KEEP_WIDTH-1:0]   s_axis_onu2_tkeep;
  reg                            s_axis_onu2_tlast;
  wire                           m_axis_onu2_tvalid;
  reg                            m_axis_onu2_tready;
  wire [C_AXIS_DATA_WIDTH-1:0]   m_axis_onu2_tdata;
  wire [C_AXIS_KEEP_WIDTH-1:0]   m_axis_onu2_tkeep;
  wire                           m_axis_onu2_tlast;

  // ==========================================================================
  // DUT Instantiation
  // ==========================================================================
  OLT_PL_top u_OLT(
    // --- GT wizard clock/reset from PS
    .mgtrefclk0_x0y1_p(mgtrefclk0_x0y1),
    .mgtrefclk0_x0y1_n(~mgtrefclk0_x0y1),
    .gtwiz_clk(gtwiz_clk),
    .gtwiz_reset(gtwiz_reset),

    .ch0_gthrxn(ch0_gthn_us),
    .ch0_gthrxp(ch0_gthp_us),
    .ch0_gthtxn(ch0_gthn_ds),
    .ch0_gthtxp(ch0_gthp_ds),

    // --- GT wizard user clock/reset to PS
    .tx_usrclk2(olt_tx_usrclk2),
    .tx_reset(olt_tx_reset),
    .rx_usrclk2(olt_rx_usrclk2),
    .rx_reset(olt_rx_reset),
`ifdef FAKE_CLK
    .fake_clk (fake_clk),
`endif
    // --- SOP from ONU(s)
    // .sop_in(sop),

    // --- FS frame AXI-Stream slave from PS
    .s_axis_tvalid(s_axis_olt_tvalid),
    .s_axis_tready(s_axis_olt_tready),
    .s_axis_tdata (s_axis_olt_tdata),
    .s_axis_tkeep (s_axis_olt_tkeep),
    .s_axis_tlast (s_axis_olt_tlast),

    // --- FS Frame AXI4-Stream 32b write master to PS HP/HPC
    .m_axis_tvalid(m_axis_olt_tvalid),
    .m_axis_tready(m_axis_olt_tready),
    .m_axis_tdata (m_axis_olt_tdata),
    .m_axis_tkeep (m_axis_olt_tkeep),
    .m_axis_tlast (m_axis_olt_tlast)
  );
  
//  PON_analyzer_PL_top u_PON_analyzer(
//    // --- GT wizard clock/reset from PS
//    .mgtrefclk0_x0y1_p(mgtrefclk0_x0y1),
//    .mgtrefclk0_x0y1_n(~mgtrefclk0_x0y1),
//    .gtwiz_clk(gtwiz_clk),
//    .gtwiz_reset(gtwiz_reset),

//    .ch0_gthrxn_us(ch0_gthn_us),
//    .ch0_gthrxp_us(ch0_gthp_us),
//    .ch0_gthrxn_ds(ch0_gthn_ds),
//    .ch0_gthrxp_ds(ch0_gthp_ds),

//    // --- GT wizard user clock/reset to PS
//    .rx_usrclk2_ds(rx_usrclk2_ds),
//    .rx_reset_ds(rx_reset_ds),
//    .rx_usrclk2_us(rx_usrclk2_us),
//    .rx_reset_us(rx_reset_us),


//    // --- FS Frame AXI4-Stream 32b write master to PS HP/HPC
//    .m_axis_ds_tvalid(m_axis_onu_tvalid),
//    .m_axis_ds_tready(m_axis_onu_tready),
//    .m_axis_ds_tdata (m_axis_onu_tdata),
//    .m_axis_ds_tkeep (m_axis_onu_tkeep),
//    .m_axis_ds_tlast (m_axis_onu_tlast),
    
//    .m_axis_us_tvalid(m_axis_olt_tvalid),
//    .m_axis_us_tready(m_axis_olt_tready),
//    .m_axis_us_tdata (m_axis_olt_tdata),
//    .m_axis_us_tkeep (m_axis_olt_tkeep),
//    .m_axis_us_tlast (m_axis_olt_tlast)
//  );

  ONU_PL_top u_ONU (
    // --- GT wizard clock/reset from PS
    .mgtrefclk0_x0y1_p(mgtrefclk0_x0y1),
    .mgtrefclk0_x0y1_n(~mgtrefclk0_x0y1),
    .gtwiz_clk(gtwiz_clk),
    .gtwiz_reset(gtwiz_reset),

    .ch0_gthrxn(ch0_gthn_ds),
    .ch0_gthrxp(ch0_gthp_ds),
    .ch0_gthtxn(ch0_gthn_us_onu1),
    .ch0_gthtxp(ch0_gthp_us_onu1),

    // --- GT wizard user clock/reset to PS
    .tx_usrclk2(onu_tx_usrclk2),
    .tx_reset(onu_tx_reset),
    .rx_usrclk2(onu_rx_usrclk2),
    .rx_reset(onu_rx_reset),

    // --- SOP to OLT
    // .sop_out(sop),

    // --- FS frame AXI-Stream slave from PS
    .s_axis_tvalid(s_axis_onu_tvalid),
    .s_axis_tready(s_axis_onu_tready),
    .s_axis_tdata (s_axis_onu_tdata),
    .s_axis_tkeep (s_axis_onu_tkeep),
    .s_axis_tlast (s_axis_onu_tlast),

    // --- FS Frame AXI4-Stream 32b write master to PS HP/HPC
    .m_axis_tvalid(m_axis_onu_tvalid),
    .m_axis_tready(m_axis_onu_tready),
    .m_axis_tdata (m_axis_onu_tdata),
    .m_axis_tkeep (m_axis_onu_tkeep),
    .m_axis_tlast (m_axis_onu_tlast)
  );

  ONU_PL_top #(
    .ONU_VENDOR_ID(32'h12345678),
    .ONU_VSSN(32'h87654321),
    .ONU_XGEM_PORT_ID(16'h1002)
  ) u_ONU2 (
    .mgtrefclk0_x0y1_p(mgtrefclk0_x0y1),
    .mgtrefclk0_x0y1_n(~mgtrefclk0_x0y1),
    .gtwiz_clk(gtwiz_clk),
    .gtwiz_reset(gtwiz_reset),

    // The passive downstream medium broadcasts the OLT signal to both ONUs.
    .ch0_gthrxn(ch0_gthn_ds),
    .ch0_gthrxp(ch0_gthp_ds),
    .ch0_gthtxn(ch0_gthn_us_onu2),
    .ch0_gthtxp(ch0_gthp_us_onu2),

    .tx_usrclk2(onu2_tx_usrclk2),
    .tx_reset(onu2_tx_reset),
    .rx_usrclk2(onu2_rx_usrclk2),
    .rx_reset(onu2_rx_reset),

    .s_axis_tvalid(s_axis_onu2_tvalid),
    .s_axis_tready(s_axis_onu2_tready),
    .s_axis_tdata (s_axis_onu2_tdata),
    .s_axis_tkeep (s_axis_onu2_tkeep),
    .s_axis_tlast (s_axis_onu2_tlast),

    .m_axis_tvalid(m_axis_onu2_tvalid),
    .m_axis_tready(m_axis_onu2_tready),
    .m_axis_tdata (m_axis_onu2_tdata),
    .m_axis_tkeep (m_axis_onu2_tkeep),
    .m_axis_tlast (m_axis_onu2_tlast)
  );

  // Explicit upstream optical combiner model. The PHY encapsulator valid
  // windows act as burst enables; simultaneous windows are a collision. Keep
  // ONU2 selected briefly after its valid window so the GTH transmit pipeline
  // can drain the tail of the burst before returning the medium to ONU1.
  wire onu1_burst_active = u_ONU.phy_encap_tvalid;
  wire onu2_burst_active = u_ONU2.phy_encap_tvalid;
  logic onu2_mux_hold = 1'b0;
  logic [4:0] onu2_mux_release_count = '0;
  wire onu2_mux_select = onu2_burst_active || onu2_mux_hold;

  always @(posedge gtwiz_clk) begin
    if (gtwiz_reset) begin
      onu2_mux_hold <= 1'b0;
      onu2_mux_release_count <= '0;
    end
    else if (onu2_burst_active) begin
      onu2_mux_hold <= 1'b1;
      onu2_mux_release_count <= '0;
    end
    else if (onu2_mux_hold) begin
      if (onu2_mux_release_count == 5'd15) begin
        onu2_mux_hold <= 1'b0;
        onu2_mux_release_count <= '0;
      end
      else begin
        onu2_mux_release_count <= onu2_mux_release_count + 1'b1;
      end
    end
  end

  assign ch0_gthn_us = onu2_mux_select ? ch0_gthn_us_onu2 : ch0_gthn_us_onu1;
  assign ch0_gthp_us = onu2_mux_select ? ch0_gthp_us_onu2 : ch0_gthp_us_onu1;


  // ============================= Downstream =================================

  logic [C_AXIS_DATA_WIDTH-1:0] golden_ds[$];
  logic [C_AXIS_DATA_WIDTH-1:0] golden_ds_onu2[$];
  logic [C_AXIS_DATA_WIDTH-1:0] golden_xgem_onu1[$];
  logic [C_AXIS_DATA_WIDTH-1:0] golden_xgem_onu2[$];
  integer ds_error_count = 0;
  integer ds_received_word_count = 0;
  integer ds_received_frame_count = 0;
  integer ds2_error_count = 0;
  integer ds2_received_word_count = 0;
  integer ds2_received_frame_count = 0;
  integer ds_hec_checked_count = 0;
  integer ds2_hec_checked_count = 0;
  integer ds_mic_checked_count = 0;
  integer ds2_mic_checked_count = 0;
  integer ds_oc_checked_count = 0;
  integer ds2_oc_checked_count = 0;
  integer onu1_xgem_word_count = 0;
  integer onu2_xgem_word_count = 0;
  integer onu1_xgem_packet_count = 0;
  integer onu2_xgem_packet_count = 0;
  integer onu1_xgem_accept_count = 0;
  integer onu2_xgem_accept_count = 0;
  integer onu1_xgem_reject_count = 0;
  integer onu2_xgem_reject_count = 0;
  integer xgem_e2e_error_count = 0;
  integer us_error_count = 0;
  integer us_received_word_count = 0;
  integer us_received_burst_count = 0;
  integer us_scheduled_burst_count = 0;
  integer onu1_scheduled_burst_count = 0;
  integer onu2_scheduled_burst_count = 0;
  integer onu1_profile_checked_count = 0;
  integer onu2_profile_checked_count = 0;
  integer upstream_fec_codeword_count = 0;
  integer physical_fec_parity_word_count = 0;
  integer onu1_encoded_word_index = 0;
  integer onu2_encoded_word_index = 0;
  integer upstream_seed_checked_count = 0;
  logic [50:0] last_upstream_seed;
  logic last_upstream_seed_valid = 1'b0;
  integer upstream_seed_change_count = 0;
  logic [767:0] onu1_fec_reference;
  logic [767:0] onu2_fec_reference;
  logic onu1_fec_reference_valid = 1'b0;
  logic onu2_fec_reference_valid = 1'b0;
  integer us_schedule_error_count = 0;
  integer dual_grant_received_count = 0;
  integer us_collision_count = 0;
  integer upstream_timing_checked_count = 0;
  integer mac_sop_checked_count = 0;
  integer mac_bwmap_schedule_count = 0;
  integer mac_sop_preamble_count = 0;
  integer dynamic_preamble_word_count = 0;
  integer dynamic_delimiter_word_count = 0;
  longint unsigned olt_mac_cycle = 0;
  longint unsigned last_bwmap_schedule_cycle = 0;
  logic bwmap_schedule_pending = 0;
  longint unsigned onu1_timing_cycle = 0;
  longint unsigned onu2_timing_cycle = 0;
  longint unsigned onu1_frame_start_cycle [0:3];
  longint unsigned onu2_frame_start_cycle [0:3];
  integer onu1_frame_teqd_cycles [0:3];
  integer onu2_frame_teqd_cycles [0:3];
  logic [3:0] onu1_frame_timing_valid = 0;
  logic [3:0] onu2_frame_timing_valid = 0;
  logic   ds_stimulus_done = 1'b0;
  logic [1983:0] rs_injected_codeword;
  logic [1983:0] rs_corrected_codeword;
  logic [7:0] rs_injected_length;
  logic rs_symbol_corrected;
  logic rs_uncorrectable;
  logic rs_error_injection_tests_passed = 1'b0;
  logic [1:0] ploamu_message_select;
  logic [9:0] ploamu_onu_id;
  logic [7:0] ploamu_sequence_number;
  logic [31:0] ploamu_vendor_id;
  logic [31:0] ploamu_vssn;
  logic [31:0] ploamu_random_delay;
  logic [287:0] ploamu_registration_id;
  logic [7:0] ploamu_completion_code;
  logic [127:0] ploamu_integrity_key;
  logic [383:0] ploamu_message;
  logic ploamu_builder_tests_passed = 1'b0;
  logic [1:0] tcont_enqueue_id, tcont_grant_id;
  logic tcont_s_valid, tcont_s_ready, tcont_s_last;
  logic [31:0] tcont_s_data;
  logic [3:0] tcont_s_keep;
  logic tcont_grant_valid, tcont_grant_ready;
  logic [15:0] tcont_grant_words;
  logic tcont_m_valid, tcont_m_ready, tcont_m_last;
  logic [31:0] tcont_m_data;
  logic [3:0] tcont_m_keep;
  logic [63:0] tcont_occupancy_words;
  logic dba_frame_start, dba_report_valid, dba_report_ready;
  logic [13:0] dba_report_alloc_id, dba_grant_alloc_id;
  logic [15:0] dba_report_bytes;
  logic [1:0] dba_report_profile;
  logic dba_grant_valid, dba_grant_ready;
  logic [15:0] dba_grant_start, dba_grant_size;
  logic [1:0] dba_grant_profile;
  logic tcont_dba_tests_passed = 1'b0;
  logic e2e_dba_frame_start, e2e_dba_report_valid, e2e_dba_report_ready;
  logic [13:0] e2e_dba_report_alloc_id, e2e_dba_grant_alloc_id;
  logic [15:0] e2e_dba_report_bytes;
  logic [1:0] e2e_dba_report_profile;
  logic e2e_dba_grant_valid, e2e_dba_grant_ready;
  logic [15:0] e2e_dba_grant_start, e2e_dba_grant_size;
  logic [1:0] e2e_dba_grant_profile;
  logic [63:0] e2e_dba_allocation [0:1];
  integer e2e_dba_grant_count = 0;
  integer onu1_tcont_dequeue_count = 0;
  integer onu2_tcont_dequeue_count = 0;
  logic tcont_dba_integration_passed = 1'b0;
  logic e2e_grants_enabled = 1'b0;
  logic e2e_onu1_s_valid, e2e_onu1_s_ready, e2e_onu1_s_last;
  logic [31:0] e2e_onu1_s_data;
  logic e2e_onu1_m_valid, e2e_onu1_m_last;
  logic [31:0] e2e_onu1_m_data;
  logic [3:0] e2e_onu1_m_keep;
  wire [63:0] onu1_tcont_occupancy_words;
  logic e2e_onu2_s_valid, e2e_onu2_s_ready, e2e_onu2_s_last;
  logic [31:0] e2e_onu2_s_data;
  logic e2e_onu2_m_valid, e2e_onu2_m_last;
  logic [31:0] e2e_onu2_m_data;
  logic [3:0] e2e_onu2_m_keep;
  wire [63:0] onu2_tcont_occupancy_words;
  logic activation_dsync, activation_profile_learned;
  logic activation_sn_grant, activation_assign_onu_id;
  logic [9:0] activation_assigned_onu_id;
  logic activation_ranging_grant, activation_ranging_time;
  logic activation_to1_expired, activation_lods, activation_to2_expired;
  logic activation_deactivate, activation_disable, activation_enable;
  logic [2:0] activation_state;
  logic [9:0] activation_onu_id;
  logic activation_serial_request, activation_registration_request;
  logic activation_quiet_window, activation_operational;
  logic activation_upstream_allowed;
  logic activation_fsm_tests_passed = 1'b0;
  logic xgem_provision_valid, xgem_provision_add;
  logic [15:0] xgem_provision_port_id;
  logic xgem_s_valid, xgem_s_ready, xgem_s_last;
  logic [31:0] xgem_s_data;
  logic [3:0] xgem_s_keep;
  logic xgem_m_valid, xgem_m_ready, xgem_m_last;
  logic [31:0] xgem_m_data;
  logic [3:0] xgem_m_keep;
  logic xgem_accepted, xgem_rejected, xgem_malformed;
  logic xgem_hec_corrected, xgem_hec_uncorrectable;
  logic xgem_filter_tests_passed = 1'b0;
  integer verification_assertion_failures;
  logic [63:0] hec64_fault_input;
  wire [63:0] hec64_fault_output;
  wire hec64_fault_valid, hec64_fault_corrected;
  wire hec64_fault_uncorrectable;
  logic [63:0] hec32_fault_input;
  wire [63:0] hec32_fault_output;
  wire hec32_fault_valid, hec32_fault_corrected;
  wire hec32_fault_uncorrectable;
  logic hec_fault_tests_passed = 1'b0;
  logic [63:0] bwattr_allocation;
  logic [2:0] bwattr_activation_state;
  logic [9:0] bwattr_onu_id;
  logic bwattr_provisioned;
  wire [13:0] bwattr_alloc_id;
  wire bwattr_dbru, bwattr_ploamu;
  wire [15:0] bwattr_start_time, bwattr_grant_size;
  wire bwattr_fwi;
  wire [1:0] bwattr_burst_profile;
  wire bwattr_discovery, bwattr_ranging, bwattr_normal;
  wire bwattr_valid;
  wire [17:0] bwattr_payload_words;
  logic bwmap_attribute_tests_passed = 1'b0;
  logic security_derive_valid, security_secure_msk_valid;
  logic [127:0] security_secure_msk;
  logic [287:0] security_registration_id;
  logic [63:0] security_serial_number, security_pon_tag;
  logic security_commit_tx, security_commit_rx;
  logic security_ds_seq_valid, security_ds_broadcast;
  logic [7:0] security_ds_seq;
  wire security_ds_accept, security_ds_replay;
  logic security_us_advance;
  wire [7:0] security_us_sequence;
  logic security_key_install, security_key_broadcast;
  logic security_key_index, security_key_confirm;
  logic [127:0] security_key_value;
  logic security_ds_key_broadcast, security_us_key_broadcast;
  logic [1:0] security_ds_key_index, security_us_key_index;
  wire [127:0] security_ds_key, security_us_key;
  wire security_ds_key_valid, security_us_key_valid;
  wire [127:0] security_msk, security_sk, security_pending_ploam_ik;
  wire [127:0] security_active_tx_ik, security_active_rx_ik;
  wire [127:0] security_kek;
  wire security_derived_valid;
  logic security_lifecycle_tests_passed = 1'b0;

  xgspon_security_context u_security_context_tests (
    .clk(gtwiz_clk), .reset(gtwiz_reset),
    .derive_valid(security_derive_valid),
    .secure_msk_valid(security_secure_msk_valid),
    .secure_msk(security_secure_msk),
    .registration_id(security_registration_id),
    .serial_number(security_serial_number),
    .pon_tag(security_pon_tag),
    .commit_ploam_tx(security_commit_tx),
    .commit_ploam_rx(security_commit_rx),
    .downstream_seq_valid(security_ds_seq_valid),
    .downstream_broadcast(security_ds_broadcast),
    .downstream_seq(security_ds_seq),
    .downstream_seq_accept(security_ds_accept),
    .downstream_replay(security_ds_replay),
    .upstream_seq_advance(security_us_advance),
    .upstream_sequence(security_us_sequence),
    .data_key_install(security_key_install),
    .data_key_broadcast(security_key_broadcast),
    .data_key_index(security_key_index),
    .data_key_value(security_key_value),
    .data_key_confirm(security_key_confirm),
    .downstream_key_broadcast(security_ds_key_broadcast),
    .downstream_key_index(security_ds_key_index),
    .downstream_encryption_key(security_ds_key),
    .downstream_encryption_valid(security_ds_key_valid),
    .upstream_key_broadcast(security_us_key_broadcast),
    .upstream_key_index(security_us_key_index),
    .upstream_encryption_key(security_us_key),
    .upstream_encryption_valid(security_us_key_valid),
    .msk(security_msk), .sk(security_sk),
    .pending_ploam_ik(security_pending_ploam_ik),
    .active_ploam_tx_ik(security_active_tx_ik),
    .active_ploam_rx_ik(security_active_rx_ik),
    .kek(security_kek),
    .derived_keys_valid(security_derived_valid)
  );

  xgspon_bwmap_allocation u_bwmap_attribute_tests (
    .allocation(bwattr_allocation),
    .activation_state(bwattr_activation_state),
    .onu_id(bwattr_onu_id),
    .provisioned_alloc_id(bwattr_provisioned),
    .alloc_id(bwattr_alloc_id),
    .dbru(bwattr_dbru),
    .ploamu(bwattr_ploamu),
    .start_time(bwattr_start_time),
    .grant_size(bwattr_grant_size),
    .fwi(bwattr_fwi),
    .burst_profile(bwattr_burst_profile),
    .discovery(bwattr_discovery),
    .ranging(bwattr_ranging),
    .normal(bwattr_normal),
    .allocation_valid(bwattr_valid),
    .payload_words(bwattr_payload_words)
  );

  xgspon_hec_corrector u_hec64_fault_tests (
    .codeword_in(hec64_fault_input),
    .codeword_out(hec64_fault_output),
    .valid(hec64_fault_valid),
    .corrected(hec64_fault_corrected),
    .uncorrectable(hec64_fault_uncorrectable)
  );

  xgspon_hec_corrector #(.TRANSMITTED_BITS(32)) u_hec32_fault_tests (
    .codeword_in(hec32_fault_input),
    .codeword_out(hec32_fault_output),
    .valid(hec32_fault_valid),
    .corrected(hec32_fault_corrected),
    .uncorrectable(hec32_fault_uncorrectable)
  );

  xgspon_rs_symbol_corrector u_rs_symbol_corrector (
    .codeword_in(rs_injected_codeword),
    .codeword_length(rs_injected_length),
    .codeword_out(rs_corrected_codeword),
    .corrected(rs_symbol_corrected),
    .uncorrectable(rs_uncorrectable)
  );

  xgspon_ploamu_builder u_ploamu_builder (
    .message_select(ploamu_message_select),
    .onu_id(ploamu_onu_id),
    .sequence_number(ploamu_sequence_number),
    .vendor_id(ploamu_vendor_id),
    .vssn(ploamu_vssn),
    .random_delay(ploamu_random_delay),
    .registration_id(ploamu_registration_id),
    .completion_code(ploamu_completion_code),
    .integrity_key(ploamu_integrity_key),
    .ploamu_message(ploamu_message)
  );

  onu_tcont_queues u_tcont_queue_tests (
    .clk(gtwiz_clk), .reset(gtwiz_reset),
    .enqueue_tcont(tcont_enqueue_id),
    .s_axis_tvalid(tcont_s_valid), .s_axis_tready(tcont_s_ready),
    .s_axis_tdata(tcont_s_data), .s_axis_tkeep(tcont_s_keep),
    .s_axis_tlast(tcont_s_last),
    .grant_valid(tcont_grant_valid), .grant_ready(tcont_grant_ready),
    .grant_tcont(tcont_grant_id), .grant_words(tcont_grant_words),
    .m_axis_tvalid(tcont_m_valid), .m_axis_tready(tcont_m_ready),
    .m_axis_tdata(tcont_m_data), .m_axis_tkeep(tcont_m_keep),
    .m_axis_tlast(tcont_m_last),
    .occupancy_words(tcont_occupancy_words)
  );

  olt_dba_allocator u_dba_tests (
    .clk(gtwiz_clk), .reset(gtwiz_reset), .frame_start(dba_frame_start),
    .report_valid(dba_report_valid), .report_ready(dba_report_ready),
    .report_alloc_id(dba_report_alloc_id),
    .report_occupancy_bytes(dba_report_bytes),
    .report_burst_profile(dba_report_profile),
    .grant_valid(dba_grant_valid), .grant_ready(dba_grant_ready),
    .grant_alloc_id(dba_grant_alloc_id),
    .grant_start_time(dba_grant_start), .grant_size(dba_grant_size),
    .grant_burst_profile(dba_grant_profile)
  );

  // End-to-end allocator: the two ONU occupancy reports are converted into
  // the exact non-overlapping allocations inserted into the next BWmap.
  olt_dba_allocator #(
    .MAX_GRANT_UNITS(16'd32),
    .GUARD_UNITS(16'd28),
    .START_TIME_BASE(16'd4)
  ) u_e2e_dba (
    .clk(gtwiz_clk), .reset(gtwiz_reset),
    .frame_start(e2e_dba_frame_start),
    .report_valid(e2e_dba_report_valid),
    .report_ready(e2e_dba_report_ready),
    .report_alloc_id(e2e_dba_report_alloc_id),
    .report_occupancy_bytes(e2e_dba_report_bytes),
    .report_burst_profile(e2e_dba_report_profile),
    .grant_valid(e2e_dba_grant_valid),
    .grant_ready(e2e_dba_grant_ready),
    .grant_alloc_id(e2e_dba_grant_alloc_id),
    .grant_start_time(e2e_dba_grant_start),
    .grant_size(e2e_dba_grant_size),
    .grant_burst_profile(e2e_dba_grant_profile)
  );

  onu_tcont_queues #(
    .NUM_TCONTS(4),
    .DEPTH(1024)
  ) u_onu1_e2e_tcont (
    .clk(onu_tx_usrclk2), .reset(onu_tx_reset),
    .enqueue_tcont(2'd3),
    .s_axis_tvalid(e2e_onu1_s_valid),
    .s_axis_tready(e2e_onu1_s_ready),
    .s_axis_tdata(e2e_onu1_s_data),
    .s_axis_tkeep(4'hf),
    .s_axis_tlast(e2e_onu1_s_last),
    .grant_valid(e2e_grants_enabled && u_ONU.activation_operational &&
                 u_ONU.selected_bwmap_valid && u_ONU.phy_bwmap_tready &&
                 (u_ONU.selected_bwmap_data[63:13] ==
                  e2e_dba_allocation[0][63:13])),
    .grant_ready(),
    .grant_tcont(u_ONU.selected_bwmap_data[51:50]),
    .grant_words((u_ONU.selected_bwmap_data[31:16] << 2) + 16'd2),
    .m_axis_tvalid(e2e_onu1_m_valid), .m_axis_tready(1'b1),
    .m_axis_tdata(e2e_onu1_m_data), .m_axis_tkeep(e2e_onu1_m_keep),
    .m_axis_tlast(e2e_onu1_m_last),
    .occupancy_words(onu1_tcont_occupancy_words)
  );

  onu_tcont_queues #(
    .NUM_TCONTS(4),
    .DEPTH(1024)
  ) u_onu2_e2e_tcont (
    .clk(onu2_tx_usrclk2), .reset(onu2_tx_reset),
    .enqueue_tcont(2'd0),
    .s_axis_tvalid(e2e_onu2_s_valid),
    .s_axis_tready(e2e_onu2_s_ready),
    .s_axis_tdata(e2e_onu2_s_data),
    .s_axis_tkeep(4'hf),
    .s_axis_tlast(e2e_onu2_s_last),
    .grant_valid(e2e_grants_enabled && u_ONU2.activation_operational &&
                 u_ONU2.selected_bwmap_valid && u_ONU2.phy_bwmap_tready &&
                 (u_ONU2.selected_bwmap_data[63:13] ==
                  e2e_dba_allocation[1][63:13])),
    .grant_ready(),
    .grant_tcont(u_ONU2.selected_bwmap_data[51:50]),
    .grant_words((u_ONU2.selected_bwmap_data[31:16] << 2) + 16'd2),
    .m_axis_tvalid(e2e_onu2_m_valid), .m_axis_tready(1'b1),
    .m_axis_tdata(e2e_onu2_m_data), .m_axis_tkeep(e2e_onu2_m_keep),
    .m_axis_tlast(e2e_onu2_m_last),
    .occupancy_words(onu2_tcont_occupancy_words)
  );

  onu_activation_fsm u_activation_tests (
    .clk(gtwiz_clk), .reset(gtwiz_reset),
    .dsync(activation_dsync),
    .profile_learned(activation_profile_learned),
    .sn_grant(activation_sn_grant),
    .assign_onu_id(activation_assign_onu_id),
    .assigned_onu_id(activation_assigned_onu_id),
    .ranging_grant(activation_ranging_grant),
    .ranging_time_absolute(activation_ranging_time),
    .to1_expired(activation_to1_expired),
    .lods(activation_lods), .to2_expired(activation_to2_expired),
    .deactivate(activation_deactivate),
    .disable_serial_number(activation_disable),
    .enable_serial_number(activation_enable),
    .activation_state(activation_state), .onu_id(activation_onu_id),
    .serial_number_request(activation_serial_request),
    .registration_request(activation_registration_request),
    .quiet_window(activation_quiet_window),
    .operational(activation_operational),
    .upstream_allowed(activation_upstream_allowed)
  );

  onu_xgem_port_filter #(
    .MAX_FRAME_BYTES(64),
    .PROVISION_SLOTS(4)
  ) u_xgem_port_filter_tests (
    .clock(gtwiz_clk), .reset(gtwiz_reset),
    .provision_valid(xgem_provision_valid),
    .provision_add(xgem_provision_add),
    .provision_port_id(xgem_provision_port_id),
    .s_axis_tvalid(xgem_s_valid), .s_axis_tready(xgem_s_ready),
    .s_axis_tdata(xgem_s_data), .s_axis_tkeep(xgem_s_keep),
    .s_axis_tlast(xgem_s_last),
    .m_axis_tvalid(xgem_m_valid), .m_axis_tready(xgem_m_ready),
    .m_axis_tdata(xgem_m_data), .m_axis_tkeep(xgem_m_keep),
    .m_axis_tlast(xgem_m_last),
    .accepted(xgem_accepted), .rejected(xgem_rejected),
    .malformed(xgem_malformed),
    .hec_corrected(xgem_hec_corrected),
    .hec_uncorrectable(xgem_hec_uncorrectable)
  );

  tb_xgspon_verification #(.EXPECTED_FRAME_WORDS(DS_HEADER_WORDS)) u_verification (
    .gtwiz_clk(gtwiz_clk),.gtwiz_reset(gtwiz_reset),
    .olt_tx_clk(olt_tx_usrclk2),.olt_tx_reset(olt_tx_reset),
    .onu_tx_clk(onu_tx_usrclk2),.onu_tx_reset(onu_tx_reset),
    .onu2_tx_clk(onu2_tx_usrclk2),.onu2_tx_reset(onu2_tx_reset),
    .onu_rx_clk(onu_rx_usrclk2),.onu_rx_reset(onu_rx_reset),
    .olt_s_valid(s_axis_olt_tvalid),.olt_s_ready(s_axis_olt_tready),.olt_s_data(s_axis_olt_tdata),.olt_s_keep(s_axis_olt_tkeep),.olt_s_last(s_axis_olt_tlast),
    .onu_s_valid(s_axis_onu_tvalid),.onu_s_ready(s_axis_onu_tready),.onu_s_data(s_axis_onu_tdata),.onu_s_keep(s_axis_onu_tkeep),.onu_s_last(s_axis_onu_tlast),
    .onu2_s_valid(s_axis_onu2_tvalid),.onu2_s_ready(s_axis_onu2_tready),.onu2_s_data(s_axis_onu2_tdata),.onu2_s_keep(s_axis_onu2_tkeep),.onu2_s_last(s_axis_onu2_tlast),
    .ds_m_valid(m_axis_onu_tvalid),.ds_m_ready(m_axis_onu_tready),.ds_m_data(m_axis_onu_tdata),.ds_m_keep(m_axis_onu_tkeep),.ds_m_last(m_axis_onu_tlast),
    .ds_frame_check_active(ds_received_frame_count < PAT_NUM),
    .activation_state(activation_state),
    .grant_valid(dba_grant_valid),.grant_ready(dba_grant_ready),.grant_start(dba_grant_start),.grant_size(dba_grant_size),.grant_profile(dba_grant_profile),
    .schedule_fire(u_OLT.u_olt_sop_engine.schedule_fire),.us_sop(u_OLT.u_olt_sop_engine.us_sop_out),
    .observed_port_id(u_xgem_port_filter_tests.corrected_header[47:32]),
    .xgem_accepted(xgem_accepted),.xgem_rejected(xgem_rejected),.xgem_malformed(xgem_malformed),
    .hec_corrected(xgem_hec_corrected),.hec_uncorrectable(xgem_hec_uncorrectable),
    .assertion_failures(verification_assertion_failures));

  // Overlay the legacy one-ONU frame file with the minimum control fields
  // needed to activate ONU2 and provide two non-overlapping grants per frame.
  function automatic [31:0] two_onu_ds_word(
    input integer frame_number,
    input integer word_number,
    input [31:0] original_word
  );
    begin
      two_onu_ds_word = original_word;

      // Frame 3 PLOAM: Assign_ONU-ID 0x334 to vendor/VSSN
      // 0x12345678/0x87654321.
      if (frame_number == 3) begin
        case (word_number)
          17: two_onu_ds_word = 32'h03ff0300;
          18: two_onu_ds_word = 32'h03341234;
          19: two_onu_ds_word = 32'h56788765;
          20: two_onu_ds_word = 32'h43219004;
        endcase
      end

      // Frame 4 PLOAM: give ONU2 the same absolute EqD as ONU1.
      if (frame_number == 4) begin
        case (word_number)
          17: two_onu_ds_word = 32'h03340400;
          18: two_onu_ds_word = 32'h010000c8;
          19: two_onu_ds_word = 32'hb3123456;
        endcase
      end

      // Frames 5-10: first allocation is ONU1 at StartTime 4; fifth
      // allocation is ONU2 at StartTime 0x40. GrantSize is 32 (512 B).
      if (frame_number >= 5) begin
        case (word_number)
           1: two_onu_ds_word = e2e_dba_allocation[0][63:32];
           2: two_onu_ds_word = e2e_dba_allocation[0][31:0];
           9: two_onu_ds_word = e2e_dba_allocation[1][63:32];
          10: two_onu_ds_word = e2e_dba_allocation[1][31:0];
        endcase
      end

      // Broadcast 10G Burst_Profile updates.
      if (frame_number == 5) begin
        case (word_number)
          17: two_onu_ds_word = 32'h03fe0101;
          18: two_onu_ds_word = 32'h150108d1;
          19: two_onu_ds_word = 32'h22334455;
          20: two_onu_ds_word = 32'h66778808;
          21: two_onu_ds_word = 32'h08112233;
          22: two_onu_ds_word = 32'h44556677;
          23: two_onu_ds_word = {8'h88, original_word[23:0]};
        endcase
      end
      if (frame_number == 6) begin
        case (word_number)
          17: two_onu_ds_word = 32'h03fe0102;
          18: two_onu_ds_word = 32'h160105e1;
          19: two_onu_ds_word = 32'h55667788;
          20: two_onu_ds_word = 32'h00000005;
          21: two_onu_ds_word = 32'h0aaabbcc;
          22: two_onu_ds_word = 32'hddee0000;
          23: two_onu_ds_word = {8'h00, original_word[23:0]};
        endcase
      end
    end
  endfunction

  // ITU-T G.9807.1 Annex C.A HEC encoder. The protected field is followed by
  // a 12-bit BCH remainder and one even-parity bit.
  // g(x) = x^12 + x^10 + x^8 + x^5 + x^4 + x^3 + 1.
  function automatic [11:0] hec_bch_remainder(input logic [50:0] body);
    logic [11:0] remainder;
    logic feedback;
    begin
      remainder = '0;
      for (int bit_index = 50; bit_index >= 0; bit_index--) begin
        feedback = body[bit_index] ^ remainder[11];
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

      hec_bch_remainder = remainder;
    end
  endfunction

  function automatic [63:0] hec_encode_64(input logic [63:0] structure);
    logic [63:0] encoded;
    logic [11:0] remainder;
    begin
      encoded = structure;
      encoded[12:0] = '0;
      remainder = hec_bch_remainder(encoded[63:13]);
      encoded[12:1] = remainder;
      encoded[0] = ^{encoded[63:13], remainder};
      hec_encode_64 = encoded;
    end
  endfunction

  function automatic [31:0] hec_encode_32(input logic [31:0] structure);
    logic [63:0] extended;
    begin
      // Annex C.A prepends 32 zero bits to the protected 19-bit HLend field.
      extended = hec_encode_64({32'd0, structure});
      hec_encode_32 = extended[31:0];
    end
  endfunction

  function automatic logic hec_valid_64(input logic [63:0] structure);
    hec_valid_64 = (structure === hec_encode_64(structure));
  endfunction

  function automatic logic hec_valid_32(input logic [31:0] structure);
    hec_valid_32 = (structure === hec_encode_32(structure));
  endfunction

  task automatic send_xgem_word(
    input logic [31:0] data,
    input logic last
  );
    begin
      @(negedge gtwiz_clk);
      xgem_s_valid = 1'b1;
      xgem_s_data = data;
      xgem_s_keep = 4'hf;
      xgem_s_last = last;
      while (!xgem_s_ready)
        @(negedge gtwiz_clk);
      @(posedge gtwiz_clk);
      @(negedge gtwiz_clk);
      xgem_s_valid = 1'b0;
      xgem_s_last = 1'b0;
    end
  endtask

  task automatic build_e2e_dba_bwmap;
    logic [15:0] report_words;
    begin
      @(negedge gtwiz_clk);
      e2e_dba_frame_start = 1'b1;
      @(posedge gtwiz_clk);
      @(negedge gtwiz_clk);
      e2e_dba_frame_start = 1'b0;

      for (int onu_index = 0; onu_index < 2; onu_index++) begin
        report_words = (onu_index == 0) ?
            onu1_tcont_occupancy_words[63:48] :
            onu2_tcont_occupancy_words[15:0];
        if (report_words == 0)
          $fatal(1, "End-to-end DBA received an empty ONU%0d report",
                 onu_index + 1);

        e2e_dba_report_alloc_id =
            (onu_index == 0) ? 14'h333 : 14'h334;
        e2e_dba_report_bytes = report_words << 2;
        e2e_dba_report_profile = (onu_index == 0) ? 2'd1 : 2'd2;
        e2e_dba_report_valid = 1'b1;
        while (!e2e_dba_report_ready)
          @(negedge gtwiz_clk);
        @(posedge gtwiz_clk);
        @(negedge gtwiz_clk);
        e2e_dba_report_valid = 1'b0;

        if (!e2e_dba_grant_valid)
          $fatal(1, "End-to-end DBA did not produce ONU%0d grant",
                 onu_index + 1);
        e2e_dba_allocation[onu_index] = {
          e2e_dba_grant_alloc_id, 2'b00, e2e_dba_grant_start,
          e2e_dba_grant_size, 1'b0, e2e_dba_grant_profile, 13'd0
        };
        e2e_dba_grant_count++;
        e2e_dba_grant_ready = 1'b1;
        @(posedge gtwiz_clk);
        @(negedge gtwiz_clk);
        e2e_dba_grant_ready = 1'b0;
      end
    end
  endtask

  task automatic exercise_xgem_frame(
    input logic [15:0] port_id,
    input integer fault_bits,
    input logic bad_pli,
    input integer expected_result
  );
    logic [63:0] header;
    logic [63:0] transmitted_header;
    logic [31:0] expected_words [0:2];
    begin
      // One four-byte payload. A bad-PLI vector claims eight payload bytes.
      header = hec_encode_64({bad_pli ? 14'd8 : 14'd4, 2'b00,
                              port_id, 18'd0, 1'b1, 13'd0});
      transmitted_header = header;
      if (fault_bits >= 1)
        transmitted_header[3] = ~transmitted_header[3];
      if (fault_bits >= 2)
        transmitted_header[27] = ~transmitted_header[27];
      if (fault_bits >= 3)
        transmitted_header[52] = ~transmitted_header[52];
      expected_words[0] = header[63:32];
      expected_words[1] = header[31:0];
      expected_words[2] = 32'hcafe0000 | port_id;

      send_xgem_word(transmitted_header[63:32], 1'b0);
      send_xgem_word(transmitted_header[31:0], 1'b0);
      send_xgem_word(expected_words[2], 1'b1);

      case (expected_result)
        0: begin
          if (!xgem_accepted || xgem_rejected || xgem_malformed)
            $fatal(1, "Accepted XGEM Port-ID 0x%04h was not admitted",
                   port_id);
          if ((fault_bits != 0) && !xgem_hec_corrected)
            $fatal(1, "Corrected XGEM header did not report correction");
          for (int word_index = 0; word_index < 3; word_index++) begin
            if (!xgem_m_valid || (xgem_m_data != expected_words[word_index]) ||
                (xgem_m_keep != 4'hf) ||
                (xgem_m_last != (word_index == 2)))
              $fatal(1, "Filtered XGEM output mismatch at word %0d",
                     word_index);
            @(posedge gtwiz_clk);
            @(negedge gtwiz_clk);
          end
        end
        1: begin
          if (!xgem_rejected || xgem_accepted || xgem_malformed ||
              xgem_m_valid)
            $fatal(1, "Unprovisioned XGEM Port-ID 0x%04h was not rejected",
                   port_id);
        end
        default: begin
          if (!xgem_malformed || xgem_accepted || xgem_rejected ||
              xgem_m_valid)
            $fatal(1, "Malformed XGEM frame was not dropped");
          if ((fault_bits > 2) && !xgem_hec_uncorrectable)
            $fatal(1, "Uncorrectable XGEM header was not reported");
        end
      endcase
      @(posedge gtwiz_clk);
      @(negedge gtwiz_clk);
    end
  endtask

  function automatic [3:0] keep_for_overhead_word(
    input logic [3:0] length,
    input logic second_word
  );
    logic [3:0] word_length;
    begin
    word_length = second_word ? (length - 4) : length;
    case (word_length)
      1: keep_for_overhead_word = 4'b1000;
      2: keep_for_overhead_word = 4'b1100;
      3: keep_for_overhead_word = 4'b1110;
      default: keep_for_overhead_word = 4'b1111;
    endcase
    end
  endfunction

  function automatic [7:0] aes_gf_multiply(
    input logic [7:0] multiplicand,
    input logic [7:0] multiplier
  );
    logic [7:0] product;
    logic [7:0] value;
    logic [7:0] factor;
    begin
      product = '0;
      value = multiplicand;
      factor = multiplier;
      for (int bit_index = 0; bit_index < 8; bit_index++) begin
        if (factor[0])
          product ^= value;
        value = value[7] ? ((value << 1) ^ 8'h1b) : (value << 1);
        factor >>= 1;
      end
      aes_gf_multiply = product;
    end
  endfunction

  function automatic [7:0] aes_sbox(input logic [7:0] value);
    logic [7:0] inverse;
    logic [7:0] power;
    logic [7:0] rotated;
    logic [7:0] exponent;
    begin
      // Multiplicative inverse value^254 in GF(2^8), followed by the AES
      // affine transformation. Zero maps to zero before the affine step.
      if (value == 0) begin
        inverse = 0;
      end
      else begin
        inverse = 8'h01;
        power = value;
        exponent = 8'hfe;
        for (int exponent_bit = 0; exponent_bit < 8; exponent_bit++) begin
          if (exponent[exponent_bit])
            inverse = aes_gf_multiply(inverse, power);
          power = aes_gf_multiply(power, power);
        end
      end
      rotated = {inverse[6:0], inverse[7]};
      aes_sbox = inverse ^ rotated;
      rotated = {rotated[6:0], rotated[7]};
      aes_sbox ^= rotated;
      rotated = {rotated[6:0], rotated[7]};
      aes_sbox ^= rotated;
      rotated = {rotated[6:0], rotated[7]};
      aes_sbox ^= rotated ^ 8'h63;
    end
  endfunction

  function automatic [7:0] aes_round_constant(input integer round_number);
    logic [7:0] value;
    begin
      value = 8'h01;
      for (int round_index = 1; round_index < round_number; round_index++)
        value = value[7] ? ((value << 1) ^ 8'h1b) : (value << 1);
      aes_round_constant = value;
    end
  endfunction

  function automatic [127:0] aes128_encrypt(
    input logic [127:0] plaintext,
    input logic [127:0] key
  );
    logic [7:0] state [0:15];
    logic [7:0] shifted [0:15];
    logic [7:0] round_key [0:15];
    logic [7:0] next_key [0:15];
    logic [7:0] key_temp [0:3];
    logic [7:0] a0, a1, a2, a3;
    logic [127:0] ciphertext;
    begin
      for (int byte_index = 0; byte_index < 16; byte_index++) begin
        state[byte_index] =
            plaintext[127 - byte_index*8 -: 8] ^
            key[127 - byte_index*8 -: 8];
        round_key[byte_index] = key[127 - byte_index*8 -: 8];
      end

      for (int round_number = 1; round_number <= 10; round_number++) begin
        // SubBytes and ShiftRows. State bytes use AES column-major order.
        for (int column = 0; column < 4; column++)
          for (int row = 0; row < 4; row++)
            shifted[4*column + row] =
                aes_sbox(state[4*((column + row) % 4) + row]);

        if (round_number < 10) begin
          for (int column = 0; column < 4; column++) begin
            a0 = shifted[4*column];
            a1 = shifted[4*column + 1];
            a2 = shifted[4*column + 2];
            a3 = shifted[4*column + 3];
            state[4*column] =
                aes_gf_multiply(a0, 8'h02) ^
                aes_gf_multiply(a1, 8'h03) ^ a2 ^ a3;
            state[4*column + 1] =
                a0 ^ aes_gf_multiply(a1, 8'h02) ^
                aes_gf_multiply(a2, 8'h03) ^ a3;
            state[4*column + 2] =
                a0 ^ a1 ^ aes_gf_multiply(a2, 8'h02) ^
                aes_gf_multiply(a3, 8'h03);
            state[4*column + 3] =
                aes_gf_multiply(a0, 8'h03) ^ a1 ^ a2 ^
                aes_gf_multiply(a3, 8'h02);
          end
        end
        else begin
          for (int byte_index = 0; byte_index < 16; byte_index++)
            state[byte_index] = shifted[byte_index];
        end

        // AES-128 key expansion for this round.
        key_temp[0] = aes_sbox(round_key[13]) ^
                      aes_round_constant(round_number);
        key_temp[1] = aes_sbox(round_key[14]);
        key_temp[2] = aes_sbox(round_key[15]);
        key_temp[3] = aes_sbox(round_key[12]);
        for (int byte_index = 0; byte_index < 4; byte_index++)
          next_key[byte_index] = round_key[byte_index] ^ key_temp[byte_index];
        for (int byte_index = 4; byte_index < 16; byte_index++)
          next_key[byte_index] =
              round_key[byte_index] ^ next_key[byte_index - 4];

        for (int byte_index = 0; byte_index < 16; byte_index++) begin
          round_key[byte_index] = next_key[byte_index];
          state[byte_index] ^= next_key[byte_index];
        end
      end

      ciphertext = '0;
      for (int byte_index = 0; byte_index < 16; byte_index++)
        ciphertext[127 - byte_index*8 -: 8] = state[byte_index];
      aes128_encrypt = ciphertext;
    end
  endfunction

  function automatic [127:0] cmac_double(input logic [127:0] value);
    cmac_double = {value[126:0], 1'b0};
    if (value[127])
      cmac_double[7:0] ^= 8'h87;
  endfunction

  function automatic [63:0] ploam_mic_with_key(
    input logic [319:0] ploam_content,
    input logic [127:0] ploam_integrity_key
  );
    logic [127:0] subkey1;
    logic [127:0] subkey2;
    logic [127:0] chaining_value;
    logic [127:0] block1;
    logic [127:0] block2;
    logic [127:0] block3;
    logic [127:0] cmac;
    begin
      subkey1 = cmac_double(aes128_encrypt(128'd0, ploam_integrity_key));
      subkey2 = cmac_double(subkey1);

      // 41-byte input: downstream direction code followed by PLOAM octets
      // 1-40. The incomplete final block uses ISO/IEC 9797-1 padding method 2.
      block1 = {8'h01, ploam_content[319:200]};
      block2 = ploam_content[199:72];
      block3 = {ploam_content[71:0], 8'h80, 48'd0};

      chaining_value = aes128_encrypt(block1, ploam_integrity_key);
      chaining_value =
          aes128_encrypt(chaining_value ^ block2, ploam_integrity_key);
      cmac = aes128_encrypt(chaining_value ^ block3 ^ subkey2,
                            ploam_integrity_key);
      ploam_mic_with_key = cmac[127:64];
    end
  endfunction

  function automatic [63:0] downstream_ploam_mic(
    input logic [319:0] ploam_content
  );
    downstream_ploam_mic =
        ploam_mic_with_key(ploam_content,
                           128'h55555555555555555555555555555555);
  endfunction

  function automatic [63:0] upstream_ploam_mic(
    input logic [319:0] ploam_content,
    input logic [127:0] ploam_integrity_key
  );
    logic [127:0] subkey1;
    logic [127:0] subkey2;
    logic [127:0] chaining_value;
    logic [127:0] block1;
    logic [127:0] block2;
    logic [127:0] block3;
    logic [127:0] cmac;
    begin
      subkey1 = cmac_double(aes128_encrypt(128'd0, ploam_integrity_key));
      subkey2 = cmac_double(subkey1);
      block1 = {8'h02, ploam_content[319:200]};
      block2 = ploam_content[199:72];
      block3 = {ploam_content[71:0], 8'h80, 48'd0};
      chaining_value = aes128_encrypt(block1, ploam_integrity_key);
      chaining_value =
          aes128_encrypt(chaining_value ^ block2, ploam_integrity_key);
      cmac = aes128_encrypt(chaining_value ^ block3 ^ subkey2,
                            ploam_integrity_key);
      upstream_ploam_mic = cmac[127:64];
    end
  endfunction

  // XGS-PON 10G upstream FEC reference encoder: shortened RS(248,216),
  // derived from RS(255,223), with 32 parity symbols and GF(2^8)
  // primitive polynomial x^8+x^4+x^3+x^2+1 (0x11d).
  function automatic [7:0] rs_gf_multiply(
    input logic [7:0] multiplicand,
    input logic [7:0] multiplier
  );
    logic [7:0] product;
    logic [7:0] value;
    logic [7:0] factor;
    begin
      product = 0;
      value = multiplicand;
      factor = multiplier;
      for (int bit_index = 0; bit_index < 8; bit_index++) begin
        if (factor[0])
          product ^= value;
        value = value[7] ? ((value << 1) ^ 8'h1d) : (value << 1);
        factor >>= 1;
      end
      rs_gf_multiply = product;
    end
  endfunction

  function automatic [7:0] rs_alpha_power(input integer exponent);
    logic [7:0] value;
    begin
      value = 8'h01;
      for (int power_index = 0; power_index < exponent; power_index++)
        value = value[7] ? ((value << 1) ^ 8'h1d) : (value << 1);
      rs_alpha_power = value;
    end
  endfunction

  function automatic [255:0] rs_248_216_parity(
    input logic [1727:0] data_symbols,
    input integer data_length
  );
    logic [7:0] generator [0:32];
    logic [7:0] next_generator [0:32];
    logic [7:0] parity [0:31];
    logic [7:0] feedback;
    logic [255:0] result;
    begin
      for (int index = 0; index <= 32; index++)
        generator[index] = 0;
      generator[0] = 1;

      // g(x) = product (x + alpha^i), i=0..31, coefficients high first.
      for (int root = 0; root < 32; root++) begin
        for (int index = 0; index <= 32; index++)
          next_generator[index] = 0;
        for (int index = 0; index <= root; index++) begin
          next_generator[index] ^= generator[index];
          next_generator[index + 1] ^=
              rs_gf_multiply(generator[index], rs_alpha_power(root));
        end
        for (int index = 0; index <= 32; index++)
          generator[index] = next_generator[index];
      end

      for (int index = 0; index < 32; index++)
        parity[index] = 0;

      // A shortened final block is equivalent to prepending zero symbols;
      // those leading zeros leave the initially-zero parity state unchanged.
      for (int symbol = 0; symbol < data_length; symbol++) begin
        feedback =
            data_symbols[1727 - symbol*8 -: 8] ^ parity[0];
        for (int index = 0; index < 31; index++)
          parity[index] =
              parity[index + 1] ^
              rs_gf_multiply(feedback, generator[index + 1]);
        parity[31] = rs_gf_multiply(feedback, generator[32]);
      end

      result = 0;
      for (int index = 0; index < 32; index++)
        result[255 - index*8 -: 8] = parity[index];
      rs_248_216_parity = result;
    end
  endfunction

  function automatic [767:0] upstream_fec_digest(
    input logic [31:0] payload_prefix
  );
    logic [1727:0] block_data;
    logic [31:0] payload_word;
    logic [767:0] digest;
    integer block_length;
    integer global_byte;
    begin
      digest = 0;
      for (int block = 0; block < 3; block++) begin
        block_data = 0;
        block_length = (block < 2) ? 216 : 88;
        for (int block_byte = 0; block_byte < block_length; block_byte++) begin
          global_byte = block * 216 + block_byte;
          payload_word = payload_prefix | (global_byte / 4);
          block_data[1727 - block_byte*8 -: 8] =
              payload_word[31 - (global_byte % 4)*8 -: 8];
        end
        digest[767 - block*256 -: 256] =
            rs_248_216_parity(block_data, block_length);
      end
      upstream_fec_digest = digest;
    end
  endfunction

  // Known-answer tests from G.9807.1 Annex C.A Tables C.A.2 and C.A.3.
  initial begin
    logic [1727:0] rs_golden_data;
    if (hec_encode_64(64'h58472d504f4e0000) !== 64'h58472d504f4e0a55)
      $fatal(1, "64-bit HEC encoder failed Annex C.A known-answer test");
    if (hec_encode_32(32'h58470000) !== 32'h58470e66)
      $fatal(1, "32-bit HEC encoder failed Annex C.A known-answer test");
    if (aes128_encrypt(128'h00112233445566778899aabbccddeeff,
                       128'h000102030405060708090a0b0c0d0e0f) !==
                       128'h69c4e0d86a7b0430d8cdb78070b4c55a)
      $fatal(1, "AES-128 failed FIPS-197 known-answer test");
    if (ploam_mic_with_key(
          320'h00130a03044501000000000000000000000000000000000000000000000000000000000000000000,
          128'he256ce76785c78717c7b3044ab28e2cd) !==
        64'h46398756280814e6)
      $fatal(1, "PLOAM MIC failed G.9807.1 C.IV.8 known-answer test: got %016h",
             ploam_mic_with_key(
               320'h00130a03044501000000000000000000000000000000000000000000000000000000000000000000,
               128'he256ce76785c78717c7b3044ab28e2cd));
    rs_golden_data = 0;
    for (int symbol = 0; symbol < 216; symbol++)
      rs_golden_data[1727 - symbol*8 -: 8] = symbol + 1;
    if (rs_248_216_parity(rs_golden_data, 216) !==
        256'h6d8d8921884d6b212e3cd68e6854723152bd9ef745f5702060c4e2ec0bef181a)
      $fatal(1, "RS(248,216) encoder failed G.9807.1 C.IV.1 golden vector: got %064h",
             rs_248_216_parity(rs_golden_data, 216));
  end

  initial begin : rs_error_injection_tests
    logic [1727:0] data_symbols;
    logic [255:0] parity_symbols;
    logic [1983:0] clean_codeword;
    integer full_error_positions [0:16];
    integer short_error_positions [0:15];

    rs_injected_codeword = 0;
    rs_injected_length = 0;
    #1;

    // Build a full 248-byte codeword.
    data_symbols = 0;
    for (int symbol = 0; symbol < 216; symbol++)
      data_symbols[1727-symbol*8 -: 8] = symbol + 1;
    parity_symbols = rs_248_216_parity(data_symbols, 216);
    clean_codeword = 0;
    clean_codeword[1983 -: 1728] = data_symbols;
    clean_codeword[255:0] = parity_symbols;
    // Exercise the correction limit with 16 errors distributed across data
    // and parity. Distinct non-zero magnitudes avoid a symmetric test vector.
    full_error_positions[0] = 0;
    full_error_positions[1] = 7;
    full_error_positions[2] = 17;
    full_error_positions[3] = 31;
    full_error_positions[4] = 48;
    full_error_positions[5] = 63;
    full_error_positions[6] = 79;
    full_error_positions[7] = 96;
    full_error_positions[8] = 112;
    full_error_positions[9] = 135;
    full_error_positions[10] = 151;
    full_error_positions[11] = 174;
    full_error_positions[12] = 199;
    full_error_positions[13] = 216;
    full_error_positions[14] = 231;
    full_error_positions[15] = 247;
    full_error_positions[16] = 54;
    rs_injected_codeword = clean_codeword;
    for (int error_index = 0; error_index < 16; error_index++)
      rs_injected_codeword[
          1983-full_error_positions[error_index]*8 -: 8] ^=
          (8'h11 + error_index*8'h0d);
    rs_injected_length = 248;
    #1;
    if (!rs_symbol_corrected || rs_uncorrectable ||
        (rs_corrected_codeword !== clean_codeword))
      $fatal(1, "RS full-codeword 16-symbol correction failed");

    // The shortened 88+32-byte final codeword has the same 16-symbol limit.
    data_symbols = 0;
    for (int symbol = 0; symbol < 88; symbol++)
      data_symbols[1727-symbol*8 -: 8] = 8'h80 + symbol;
    parity_symbols = rs_248_216_parity(data_symbols, 88);
    clean_codeword = 0;
    clean_codeword[1983 -: 704] = data_symbols[1727 -: 704];
    clean_codeword[1279 -: 256] = parity_symbols;
    short_error_positions[0] = 1;
    short_error_positions[1] = 5;
    short_error_positions[2] = 12;
    short_error_positions[3] = 19;
    short_error_positions[4] = 27;
    short_error_positions[5] = 34;
    short_error_positions[6] = 43;
    short_error_positions[7] = 51;
    short_error_positions[8] = 62;
    short_error_positions[9] = 73;
    short_error_positions[10] = 84;
    short_error_positions[11] = 88;
    short_error_positions[12] = 96;
    short_error_positions[13] = 105;
    short_error_positions[14] = 112;
    short_error_positions[15] = 119;
    rs_injected_codeword = clean_codeword;
    for (int error_index = 0; error_index < 16; error_index++)
      rs_injected_codeword[
          1983-short_error_positions[error_index]*8 -: 8] ^=
          (8'ha7 ^ error_index*8'h13);
    rs_injected_length = 120;
    #1;
    if (!rs_symbol_corrected || rs_uncorrectable ||
        (rs_corrected_codeword !== clean_codeword))
      $fatal(1, "RS shortened-codeword 16-symbol correction failed");

    // Seventeen errors exceed t=16 and must never leak a miscorrection.
    data_symbols = 0;
    for (int symbol = 0; symbol < 216; symbol++)
      data_symbols[1727-symbol*8 -: 8] = symbol + 1;
    parity_symbols = rs_248_216_parity(data_symbols, 216);
    clean_codeword = 0;
    clean_codeword[1983 -: 1728] = data_symbols;
    clean_codeword[255:0] = parity_symbols;
    rs_injected_codeword = clean_codeword;
    for (int error_index = 0; error_index < 17; error_index++)
      rs_injected_codeword[
          1983-full_error_positions[error_index]*8 -: 8] ^=
          (8'h31 + error_index*8'h07);
    rs_injected_length = 248;
    #1;
    if (rs_symbol_corrected || !rs_uncorrectable)
      $fatal(1, "RS 17-symbol error was not flagged uncorrectable");
    rs_error_injection_tests_passed = 1'b1;
  end

  initial begin : ploamu_builder_tests
    logic [319:0] expected_content;
    logic [63:0] expected_mic;

    ploamu_onu_id = 10'h334;
    ploamu_sequence_number = 8'h5a;
    ploamu_vendor_id = 32'h12345678;
    ploamu_vssn = 32'h87654321;
    ploamu_random_delay = 32'h00001234;
    ploamu_registration_id =
        288'h524547495354524154494f4e2d49442d3030310000000000000000000000000000000000;
    ploamu_completion_code = 8'h00;
    ploamu_integrity_key = 128'h55555555555555555555555555555555;

    // Autonomous activation response: unassigned ONU-ID, SeqNo zero, serial
    // number, random delay, XGS-PON upstream-rate capability, and default-key
    // upstream MIC.
    ploamu_message_select = 2'd0;
    #1;
    expected_content = 0;
    expected_content[319 -: 16] = 16'h03ff;
    expected_content[303 -: 8] = 8'h01;
    expected_content[295 -: 8] = 8'h00;
    expected_content[287 -: 32] = ploamu_vendor_id;
    expected_content[255 -: 32] = ploamu_vssn;
    expected_content[223 -: 32] = ploamu_random_delay;
    expected_content[31:24] = 8'h02;
    expected_mic = upstream_ploam_mic(expected_content,
                                      ploamu_integrity_key);
    if (ploamu_message !== {expected_content, expected_mic})
      $fatal(1, "Serial_Number_ONU PLOAMu construction failed");

    // Registration repeats the downstream Request_Registration SeqNo.
    ploamu_message_select = 2'd1;
    #1;
    expected_content = 0;
    expected_content[319 -: 16] = {6'd0, ploamu_onu_id};
    expected_content[303 -: 8] = 8'h02;
    expected_content[295 -: 8] = ploamu_sequence_number;
    expected_content[287:0] = ploamu_registration_id;
    expected_mic = upstream_ploam_mic(expected_content,
                                      ploamu_integrity_key);
    if (ploamu_message !== {expected_content, expected_mic})
      $fatal(1, "Registration PLOAMu construction failed");

    // Positive acknowledgement repeats the downstream SeqNo and pads all
    // unused content bytes with zero.
    ploamu_message_select = 2'd2;
    #1;
    expected_content = 0;
    expected_content[319 -: 16] = {6'd0, ploamu_onu_id};
    expected_content[303 -: 8] = 8'h09;
    expected_content[295 -: 8] = ploamu_sequence_number;
    expected_content[287 -: 8] = 8'h00;
    expected_mic = upstream_ploam_mic(expected_content,
                                      ploamu_integrity_key);
    if (ploamu_message !== {expected_content, expected_mic})
      $fatal(1, "Acknowledgement PLOAMu construction failed");
    ploamu_builder_tests_passed = 1'b1;
  end

  initial begin : tcont_and_dba_tests
    tcont_enqueue_id = 0;
    tcont_s_valid = 0;
    tcont_s_data = 0;
    tcont_s_keep = 4'hf;
    tcont_s_last = 0;
    tcont_grant_valid = 0;
    tcont_grant_id = 0;
    tcont_grant_words = 0;
    tcont_m_ready = 1;
    dba_frame_start = 0;
    dba_report_valid = 0;
    dba_report_alloc_id = 0;
    dba_report_bytes = 0;
    dba_report_profile = 0;
    dba_grant_ready = 0;

    wait (!gtwiz_reset);

    // Queue two words for T-CONT0 and three independently for T-CONT1.
    for (int word_index = 0; word_index < 2; word_index++) begin
      @(negedge gtwiz_clk);
      tcont_enqueue_id = 0;
      tcont_s_data = 32'h100 + word_index;
      tcont_s_last = (word_index == 1);
      tcont_s_valid = 1;
      @(posedge gtwiz_clk);
    end
    @(negedge gtwiz_clk);
    tcont_s_valid = 0;
    for (int word_index = 0; word_index < 3; word_index++) begin
      @(negedge gtwiz_clk);
      tcont_enqueue_id = 1;
      tcont_s_data = 32'h200 + word_index;
      tcont_s_last = (word_index == 2);
      tcont_s_valid = 1;
      @(posedge gtwiz_clk);
    end
    @(negedge gtwiz_clk);
    tcont_s_valid = 0;
    if ((tcont_occupancy_words[15:0] != 2) ||
        (tcont_occupancy_words[31:16] != 3))
      $fatal(1, "T-CONT occupancy reporting failed");

    // A two-word grant drains only T-CONT1 and terminates at the grant
    // boundary, leaving its third queued word intact.
    tcont_grant_id = 1;
    tcont_grant_words = 2;
    tcont_grant_valid = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    tcont_grant_valid = 0;
    for (int word_index = 0; word_index < 2; word_index++) begin
      wait (tcont_m_valid);
      if ((tcont_m_data !== (32'h200 + word_index)) ||
          (tcont_m_last !== (word_index == 1)))
        $fatal(1, "T-CONT grant-bounded dequeue failed");
      @(posedge gtwiz_clk);
      @(negedge gtwiz_clk);
    end
    if ((tcont_occupancy_words[15:0] != 2) ||
        (tcont_occupancy_words[31:16] != 1))
      $fatal(1, "T-CONT independent queue accounting failed");

    // Reset the DBA frame cursor, then turn 100 and 1000 byte reports into
    // 7- and capped 32-unit grants separated by four guard units.
    dba_frame_start = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    dba_frame_start = 0;
    dba_report_alloc_id = 14'h111;
    dba_report_bytes = 100;
    dba_report_profile = 1;
    dba_report_valid = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    dba_report_valid = 0;
    if (!dba_grant_valid || (dba_grant_alloc_id != 14'h111) ||
        (dba_grant_start != 0) || (dba_grant_size != 7) ||
        (dba_grant_profile != 1))
      $fatal(1, "DBA rounded grant generation failed");
    dba_grant_ready = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    dba_grant_ready = 0;

    dba_report_alloc_id = 14'h222;
    dba_report_bytes = 1000;
    dba_report_profile = 2;
    dba_report_valid = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    dba_report_valid = 0;
    if (!dba_grant_valid || (dba_grant_alloc_id != 14'h222) ||
        (dba_grant_start != 11) || (dba_grant_size != 32) ||
        (dba_grant_profile != 2))
      $fatal(1, "DBA capped non-overlapping grant generation failed");
    dba_grant_ready = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    dba_grant_ready = 0;
    tcont_dba_tests_passed = 1'b1;
  end

  initial begin : activation_state_machine_tests
    activation_dsync = 0;
    activation_profile_learned = 0;
    activation_sn_grant = 0;
    activation_assign_onu_id = 0;
    activation_assigned_onu_id = 10'h155;
    activation_ranging_grant = 0;
    activation_ranging_time = 0;
    activation_to1_expired = 0;
    activation_lods = 0;
    activation_to2_expired = 0;
    activation_deactivate = 0;
    activation_disable = 0;
    activation_enable = 0;

    wait (!gtwiz_reset);
    @(negedge gtwiz_clk);
    if ((activation_state != 0) || (activation_onu_id != 10'h3ff) ||
        activation_upstream_allowed)
      $fatal(1, "Activation O1/Off-Sync reset state failed");

    activation_dsync = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_dsync = 0;
    if (activation_state != 1)
      $fatal(1, "Activation O1/Profile Learning transition failed");

    activation_profile_learned = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_profile_learned = 0;
    if ((activation_state != 2) || !activation_quiet_window ||
        activation_upstream_allowed)
      $fatal(1, "Activation O2-3 quiet-window state failed");

    activation_sn_grant = 1;
    #1;
    if (!activation_serial_request || !activation_upstream_allowed)
      $fatal(1, "Serial-number grant response gating failed");
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_sn_grant = 0;

    activation_assign_onu_id = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_assign_onu_id = 0;
    if ((activation_state != 3) || (activation_onu_id != 10'h155) ||
        !activation_quiet_window)
      $fatal(1, "Activation O4 Ranging transition failed");

    activation_ranging_grant = 1;
    #1;
    if (!activation_registration_request || !activation_upstream_allowed)
      $fatal(1, "Directed ranging grant response gating failed");
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_ranging_grant = 0;

    // TO1 aborts ranging but retains learned burst profiles.
    activation_to1_expired = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_to1_expired = 0;
    if ((activation_state != 2) || (activation_onu_id != 10'h3ff))
      $fatal(1, "Activation TO1 retry transition failed");

    activation_assign_onu_id = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_assign_onu_id = 0;
    activation_ranging_time = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_ranging_time = 0;
    if ((activation_state != 4) || !activation_operational ||
        !activation_upstream_allowed || activation_quiet_window)
      $fatal(1, "Activation O5 Operation transition failed");

    // A transient LODS enters O6 and blocks transmission; re-sync before TO2
    // returns directly to operation.
    activation_lods = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_lods = 0;
    if ((activation_state != 5) || activation_upstream_allowed)
      $fatal(1, "Activation O6 Intermittent LODS transition failed");
    activation_dsync = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_dsync = 0;
    if (activation_state != 4)
      $fatal(1, "Activation O6 recovery failed");

    activation_lods = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_lods = 0;
    activation_to2_expired = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_to2_expired = 0;
    if ((activation_state != 0) || (activation_onu_id != 10'h3ff))
      $fatal(1, "Activation O6 TO2 expiry transition failed");

    activation_disable = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_disable = 0;
    if ((activation_state != 6) || activation_upstream_allowed ||
        (activation_onu_id != 10'h3ff))
      $fatal(1, "Activation O7 Emergency Stop transition failed");
    activation_enable = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    activation_enable = 0;
    if (activation_state != 0)
      $fatal(1, "Activation emergency-enable reset failed");
    activation_fsm_tests_passed = 1'b1;
  end

  initial begin : xgem_port_filter_tests
    xgem_provision_valid = 1'b0;
    xgem_provision_add = 1'b0;
    xgem_provision_port_id = 16'd0;
    xgem_s_valid = 1'b0;
    xgem_s_data = 32'd0;
    xgem_s_keep = 4'd0;
    xgem_s_last = 1'b0;
    xgem_m_ready = 1'b1;

    wait (!gtwiz_reset);
    @(negedge gtwiz_clk);
    xgem_provision_port_id = 16'h1234;
    xgem_provision_add = 1'b1;
    xgem_provision_valid = 1'b1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    xgem_provision_valid = 1'b0;

    // Provisioned unicast and the broadcast Port-ID must pass unchanged.
    exercise_xgem_frame(16'h1234, 0, 1'b0, 0);
    exercise_xgem_frame(16'hffff, 0, 1'b0, 0);

    // A well-formed but unprovisioned packet must be silently discarded.
    exercise_xgem_frame(16'h5678, 0, 1'b0, 1);

    // One- and two-bit header faults are corrected before Port-ID/PLI use.
    exercise_xgem_frame(16'h1234, 1, 1'b0, 0);
    exercise_xgem_frame(16'h1234, 2, 1'b0, 0);

    // An uncorrectable header and a PLI/TLAST mismatch may not leak.  A clean
    // packet immediately afterward proves the collection state recovers.
    exercise_xgem_frame(16'h1234, 3, 1'b0, 2);
    exercise_xgem_frame(16'h1234, 0, 1'b0, 0);
    exercise_xgem_frame(16'h1234, 0, 1'b1, 2);
    xgem_filter_tests_passed = 1'b1;
  end

  initial begin : downstream_hec_fault_tests
    logic [63:0] psbd_oc;
    logic [63:0] bwmap;
    logic [63:0] xgem;
    logic [31:0] hlend;

    hec64_fault_input = '0;
    hec32_fault_input = '0;
    wait (!gtwiz_reset);

    psbd_oc = hec_encode_64({8'h0c, 32'h12345678, 2'b00, 9'h1ff,
                             13'd0});
    bwmap = hec_encode_64({14'h333, 2'b00, 16'h0040, 16'h0020,
                           1'b0, 2'b01, 13'd0});
    xgem = hec_encode_64({14'd4, 2'b00, 16'h1234, 18'd0, 1'b1,
                          13'd0});
    hlend = hec_encode_32({11'd5, 8'd1, 13'd0});

    // PSBd OC: correct a body-bit error.
    hec64_fault_input = psbd_oc ^ (64'b1 << 42);
    #1;
    if (!hec64_fault_valid || !hec64_fault_corrected ||
        (hec64_fault_output != psbd_oc))
      $fatal(1, "PSBd OC single-bit HEC correction failed");

    // HLend: correct two transmitted bits in the shortened code.
    hec32_fault_input = {32'd0, hlend ^ (32'b1 << 7) ^ (32'b1 << 24)};
    #1;
    if (!hec32_fault_valid || !hec32_fault_corrected ||
        (hec32_fault_output[31:0] != hlend))
      $fatal(1, "HLend two-bit HEC correction failed");

    // BWmap: correct one body bit and one check bit.
    hec64_fault_input = bwmap ^ (64'b1 << 31) ^ (64'b1 << 3);
    #1;
    if (!hec64_fault_valid || !hec64_fault_corrected ||
        (hec64_fault_output != bwmap))
      $fatal(1, "BWmap two-bit HEC correction failed");

    // XGEM: three errors exceed the BCH correction capability.
    hec64_fault_input =
        xgem ^ (64'b1 << 52) ^ (64'b1 << 27) ^ (64'b1 << 3);
    #1;
    if (hec64_fault_valid || hec64_fault_corrected ||
        !hec64_fault_uncorrectable)
      $fatal(1, "XGEM uncorrectable HEC fault was accepted");

    // A following clean structure must validate, proving stateless recovery.
    hec64_fault_input = xgem;
    #1;
    if (!hec64_fault_valid || hec64_fault_corrected ||
        hec64_fault_uncorrectable || (hec64_fault_output != xgem))
      $fatal(1, "HEC corrector did not recover after uncorrectable input");
    hec_fault_tests_passed = 1'b1;
  end

  initial begin : bwmap_attribute_tests
    bwattr_allocation = 0;
    bwattr_activation_state = 0;
    bwattr_onu_id = 10'h155;
    bwattr_provisioned = 0;
    wait (!gtwiz_reset);

    // Operational allocation: retain every attribute and reserve upstream
    // words for both DBRu and PLOAMu.
    bwattr_activation_state = 3'd4;
    bwattr_provisioned = 1'b1;
    bwattr_allocation =
        {14'h123, 1'b1, 1'b1, 16'h0055, 16'd20, 1'b1, 2'd2, 13'd0};
    #1;
    if (!bwattr_valid || !bwattr_normal || bwattr_discovery ||
        bwattr_ranging || (bwattr_alloc_id != 14'h123) ||
        !bwattr_dbru || !bwattr_ploamu ||
        (bwattr_start_time != 16'h0055) ||
        (bwattr_grant_size != 16'd20) ||
        !bwattr_fwi ||
        (bwattr_burst_profile != 2'd2) ||
        (bwattr_payload_words != 18'd67))
      $fatal(1, "Complete operational BWmap attribute decode failed");

    // A serial-number discovery opportunity is the default Alloc-ID and must
    // carry PLOAMu, but must not request DBRu before registration.
    bwattr_activation_state = 3'd2;
    bwattr_provisioned = 1'b0;
    bwattr_allocation =
        {14'h3fff, 1'b0, 1'b1, 16'd0, 16'd4, 1'b0, 2'd0, 13'd0};
    #1;
    if (!bwattr_valid || !bwattr_discovery || bwattr_normal ||
        bwattr_ranging || (bwattr_payload_words != 18'd4))
      $fatal(1, "Serial-number discovery allocation semantics failed");
    bwattr_allocation[49] = 1'b1;
    #1;
    if (bwattr_valid)
      $fatal(1, "Discovery allocation incorrectly admitted DBRu");

    // Ranging is directed to the assigned ONU-ID and similarly transports
    // the Registration PLOAMu. A grant for another ONU must not pass.
    bwattr_activation_state = 3'd3;
    bwattr_allocation =
        {4'd0, 10'h155, 1'b0, 1'b1, 16'd7, 16'd8, 1'b0, 2'd1, 13'd0};
    #1;
    if (!bwattr_valid || !bwattr_ranging || bwattr_discovery ||
        bwattr_normal || (bwattr_burst_profile != 2'd1))
      $fatal(1, "Directed ranging allocation semantics failed");
    bwattr_allocation[59:50] = 10'h156;
    #1;
    if (bwattr_valid || bwattr_ranging)
      $fatal(1, "Ranging allocation for another ONU was admitted");

    // Reserved StartTime, zero GrantSize, and an overhead-only undersized
    // allocation are malformed and cannot reach scheduling.
    bwattr_activation_state = 3'd4;
    bwattr_provisioned = 1'b1;
    bwattr_allocation =
        {14'h123, 1'b0, 1'b0, 16'hffff, 16'd8, 1'b0, 2'd3, 13'd0};
    #1;
    if (bwattr_valid)
      $fatal(1, "Reserved BWmap StartTime was admitted");
    bwattr_allocation[47:32] = 16'd3;
    bwattr_allocation[31:16] = 16'd0;
    #1;
    if (bwattr_valid)
      $fatal(1, "Zero-sized BWmap grant was admitted");
    bwattr_allocation =
        {14'h123, 1'b0, 1'b1, 16'd3, 16'd1, 1'b0, 2'd3, 13'd0};
    #1;
    if (bwattr_valid || (bwattr_payload_words != 0))
      $fatal(1, "Undersized PLOAMu allocation was admitted");

    bwmap_attribute_tests_passed = 1'b1;
  end

  initial begin : security_lifecycle_tests
    localparam logic [127:0] DEFAULT_IK = {16{8'h55}};
    localparam logic [127:0] KEY0 =
        128'h00112233445566778899aabbccddeeff;
    localparam logic [127:0] KEY1 =
        128'hffeeddccbbaa99887766554433221100;

    security_derive_valid = 0;
    security_secure_msk_valid = 0;
    security_secure_msk = 0;
    security_registration_id = 0;
    security_serial_number = 0;
    security_pon_tag = 0;
    security_commit_tx = 0;
    security_commit_rx = 0;
    security_ds_seq_valid = 0;
    security_ds_broadcast = 0;
    security_ds_seq = 0;
    security_us_advance = 0;
    security_key_install = 0;
    security_key_broadcast = 0;
    security_key_index = 0;
    security_key_value = 0;
    security_key_confirm = 0;
    security_ds_key_broadcast = 0;
    security_ds_key_index = 0;
    security_us_key_broadcast = 0;
    security_us_key_index = 0;

    wait (!gtwiz_reset);
    @(negedge gtwiz_clk);
    if ((security_active_tx_ik != DEFAULT_IK) ||
        (security_active_rx_ik != DEFAULT_IK))
      $fatal(1, "Security context did not start with default PLOAM_IK");

    // G.9807.1 C.IV.7 known-answer derivation from a secure MSK.
    security_secure_msk_valid = 1;
    security_secure_msk = 128'h112233445566778899aabbccddeeff00;
    security_serial_number = 64'h564e445200112233;
    security_pon_tag = 64'h4f4c542344556677;
    security_derive_valid = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_derive_valid = 0;
    if (!security_derived_valid ||
        (security_msk != 128'h112233445566778899aabbccddeeff00) ||
        (security_sk != 128'h795fcf6cb215224087430600dd170f07) ||
        (security_pending_ploam_ik !=
         128'he256ce76785c78717c7b3044ab28e2cd) ||
        (security_kek != 128'h6f9c99b8361768937e453b165f609710))
      $fatal(1, "G.9807.1 dynamic shared-key derivation failed");

    // Pending keys switch independently in each direction.
    if ((security_active_tx_ik != DEFAULT_IK) ||
        (security_active_rx_ik != DEFAULT_IK))
      $fatal(1, "Pending PLOAM_IK became active prematurely");
    security_commit_tx = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_commit_tx = 0;
    if ((security_active_tx_ik != security_pending_ploam_ik) ||
        (security_active_rx_ik != DEFAULT_IK))
      $fatal(1, "Transmit-only PLOAM_IK commit failed");
    security_commit_rx = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_commit_rx = 0;
    if (security_active_rx_ik != security_pending_ploam_ik)
      $fatal(1, "Receive PLOAM_IK commit failed");

    // Unicast and broadcast downstream sequence spaces are independent.
    security_ds_seq_valid = 1;
    security_ds_seq = 1;
    security_ds_broadcast = 0;
    #1;
    if (!security_ds_accept || security_ds_replay)
      $fatal(1, "Initial unicast PLOAM sequence was rejected");
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    #1;
    if (security_ds_accept || !security_ds_replay)
      $fatal(1, "Replayed unicast PLOAM sequence was accepted");
    security_ds_broadcast = 1;
    #1;
    if (!security_ds_accept)
      $fatal(1, "Independent broadcast PLOAM sequence was rejected");
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_ds_seq_valid = 0;

    // Install makes a data key valid for receive; confirmation separately
    // enables transmit. During switching both indexed keys remain selectable.
    security_key_broadcast = 0;
    security_key_index = 0;
    security_key_value = KEY0;
    security_key_install = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_key_install = 0;
    security_ds_key_index = 1;
    security_us_key_index = 1;
    #1;
    if (!security_ds_key_valid || (security_ds_key != KEY0) ||
        security_us_key_valid)
      $fatal(1, "Data key receive-before-confirm semantics failed");
    security_key_confirm = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_key_confirm = 0;
    #1;
    if (!security_us_key_valid || (security_us_key != KEY0))
      $fatal(1, "Confirmed upstream encryption-key selection failed");

    security_key_index = 1;
    security_key_value = KEY1;
    security_key_install = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_key_install = 0;
    security_key_confirm = 1;
    @(posedge gtwiz_clk);
    @(negedge gtwiz_clk);
    security_key_confirm = 0;
    security_ds_key_index = 2;
    security_us_key_index = 2;
    #1;
    if (!security_ds_key_valid || !security_us_key_valid ||
        (security_ds_key != KEY1) || (security_us_key != KEY1))
      $fatal(1, "Second encryption key did not activate");
    security_ds_key_index = 1;
    security_us_key_index = 1;
    #1;
    if (!security_ds_key_valid || !security_us_key_valid ||
        (security_ds_key != KEY0) || (security_us_key != KEY0))
      $fatal(1, "Old encryption key was not retained during switching");
    security_ds_key_index = 3;
    security_us_key_index = 3;
    #1;
    if (security_ds_key_valid || security_us_key_valid)
      $fatal(1, "Reserved encryption key index was accepted");

    security_lifecycle_tests_passed = 1;
  end

  // ==========================================================================
  // Stimulus Generator & Data Sender
  // ==========================================================================
  initial begin
    // --- Variables for file reading and sending
    integer file_handle;
    integer status;
    integer line_count = 0;
    integer completion_wait_cycles;
    // 一個超大的 reg 來暫存從檔案讀取的一整行十六進制數據
    reg [LINE_TOTAL_BYTES*8-1:0] line_buffer;
    logic [C_AXIS_DATA_WIDTH-1:0] current_word;
    logic [C_AXIS_DATA_WIDTH-1:0] allocation_word0;
    logic [63:0] allocation_with_hec;
    logic [319:0] ploam_content;
    logic [63:0] ploam_mic;
    logic [63:0] xgem_header;
    
    
    int num_words_per_line = 0;

    // --- Initialize signals
    s_axis_olt_tvalid <= 1'b0;
    s_axis_olt_tdata  <= '0;
    s_axis_olt_tkeep  <= '0;
    s_axis_olt_tlast  <= 1'b0;
    e2e_dba_frame_start = 1'b0;
    e2e_dba_report_valid = 1'b0;
    e2e_dba_report_alloc_id = '0;
    e2e_dba_report_bytes = '0;
    e2e_dba_report_profile = '0;
    e2e_dba_grant_ready = 1'b0;
    e2e_dba_allocation[0] = '0;
    e2e_dba_allocation[1] = '0;

    // Wait for reset to de-assert
    @(negedge olt_tx_reset);
    #10us;

    $display("[%0t] TB: Reset de-asserted. Starting stimulus.", $time);

    // --- Open the hex file
    file_handle = $fopen(FILENAME, "r");
    if (file_handle == 0) begin
      $error("[%0t] TB: Could not open file '%s'.", $time, FILENAME);
      $finish;
    end

    // --- Read file line by line
    while (!$feof(file_handle) && line_count < PAT_NUM) begin
      // %h format specifier reads hexadecimal data
      status = $fscanf(file_handle, "%h\n", line_buffer);
      if (status == 1) begin
        line_count++;
        $display("[%0t] TB: Reading line %0d from file.", $time, line_count);

        // Reports from the actual per-ONU T-CONT queues drive the OLT DBA.
        // Its two allocations are then inserted into this frame's BWmap.
        if (line_count == 5)
          begin
            build_e2e_dba_bwmap();
          end

        // --- Calculate number of words to send for this line
        num_words_per_line = LINE_TOTAL_BYTES / C_AXIS_KEEP_WIDTH;

        // --- Send data word by word
        for (int i = 0; i < num_words_per_line;) begin
          // Wait for DUT to be ready
          // while (!s_axis_tready) begin
          //     // $display("[%0t] TB: Waiting for s_axis_tready to be high.", $time);
          //     @(posedge aclk);
          // end
          
          // Prepare data and control signals
//          if(line_count == 1 && i == 18) s_axis_tvalid <= 1'b0;
//          else s_axis_tvalid <= 1'b1;
          s_axis_olt_tvalid <= 1'b1;
          // Extract the word from the line buffer.
          // The data is sliced from MSB to LSB.
          current_word = line_buffer[LINE_TOTAL_BYTES*8 - 1 - i*C_AXIS_DATA_WIDTH -: C_AXIS_DATA_WIDTH];
          current_word = two_onu_ds_word(line_count, i, current_word);

          // Recompute HEC after applying the frame overlays. This covers HLend
          // and all eight allocation structures, not only the two new grants.
          if (i == 0) begin
            current_word = hec_encode_32(current_word);
          end
          else if ((i >= 1) && (i <= 16)) begin
            if (i[0]) begin
              allocation_word0 = current_word;
            end
            else begin
              allocation_with_hec =
                  hec_encode_64({allocation_word0, current_word});
              current_word = allocation_with_hec[31:0];
            end
          end

          // The single PLOAMd message occupies words 17-28. Its MIC protects
          // content words 17-26 and is transmitted in words 27-28.
          if ((i >= 17) && (i <= 26))
            ploam_content[319 - (i - 17)*32 -: 32] = current_word;
          else if (i == 27) begin
            ploam_mic = downstream_ploam_mic(ploam_content);
            current_word = ploam_mic[63:32];
          end
          else if (i == 28)
            current_word = ploam_mic[31:0];

          // Four packetized XGEM frames begin immediately after the FS header:
          // ONU1 unicast, ONU2 unicast, rejected unicast, then broadcast/LF.
          if ((i >= 29) && (i <= 40)) begin
            case ((i - 29) / 3)
              0: xgem_header =
                  hec_encode_64({14'd4, 2'b00, 16'h1001,
                                 18'd0, 1'b0, 13'd0});
              1: xgem_header =
                  hec_encode_64({14'd4, 2'b00, 16'h1002,
                                 18'd0, 1'b0, 13'd0});
              2: xgem_header =
                  hec_encode_64({14'd4, 2'b00, 16'h2222,
                                 18'd0, 1'b0, 13'd0});
              default: xgem_header =
                  hec_encode_64({14'd4, 2'b00, 16'hffff,
                                 18'd0, 1'b1, 13'd0});
            endcase
            case ((i - 29) % 3)
              0: current_word = xgem_header[63:32];
              1: current_word = xgem_header[31:0];
              default: begin
                case ((i - 29) / 3)
                  0: current_word = 32'ha1000000 | line_count;
                  1: current_word = 32'hb2000000 | line_count;
                  2: current_word = 32'hde000000 | line_count;
                  default: current_word = 32'hbc000000 | line_count;
                endcase
              end
            endcase
          end

          s_axis_olt_tdata  <= current_word;
          s_axis_olt_tkeep  <= {C_AXIS_KEEP_WIDTH{1'b1}}; // Assume all bytes are valid
          s_axis_olt_tlast  <= (i == num_words_per_line - 1); // Assert tlast on the last word
          @(posedge olt_tx_usrclk2);
          
          // onu_xgem_filter currently exports the downstream FS header only:
          // HLend, BWmap and PLOAMd. Payload and trailer are consumed internally.
          if(s_axis_olt_tready) begin
            if ((line_count == 5) && (i == 0))
              e2e_grants_enabled = 1'b1;
            if(i < DS_HEADER_WORDS) begin
              golden_ds.push_back(current_word);
              golden_ds_onu2.push_back(current_word);
            end
            if (((i >= 29) && (i <= 31)) ||
                ((i >= 38) && (i <= 40)))
              golden_xgem_onu1.push_back(current_word);
            if (((i >= 32) && (i <= 34)) ||
                ((i >= 38) && (i <= 40)))
              golden_xgem_onu2.push_back(current_word);
            i++;
          end

        end
        // De-assert tvalid after the last word of the line is sent
        s_axis_olt_tvalid <= 1'b0;
        s_axis_olt_tlast  <= 1'b0;
        $display("[%0t] TB: Finished sending line %0d. Total words: %0d.", $time, line_count, num_words_per_line);
      end
    end

    // --- Close file
    $fclose(file_handle);
    $display("[%0t] TB: Finished reading file '%s'.", $time, FILENAME);
    ds_stimulus_done = 1'b1;

    // --- Wait until all data has been received and checked
    @(posedge olt_tx_usrclk2);
    while ((golden_ds.size() > 0) || (golden_ds_onu2.size() > 0) ||
           (golden_xgem_onu1.size() > 0) ||
           (golden_xgem_onu2.size() > 0)) begin
        @(posedge olt_tx_usrclk2);
    end
    
    // Both scoreboards drain independently while the final FS frame is sent.
    // Do not leave the non-continuous test source idle after TLAST: olt_PHY_encap
    // models a continuously transmitting OLT and immediately starts the next
    // PSBd, while this testbench intentionally supplies only PAT_NUM FS frames.
    repeat(2) @(posedge olt_tx_usrclk2);

    // The last frame's BWmap grants occur after its downstream header has
    // already passed both ONU scoreboards. Allow those final upstream bursts
    // to be scheduled, serialized, received, and checked.
    completion_wait_cycles = 0;
    while (((us_scheduled_burst_count < EXPECTED_US_BURSTS) ||
            (us_received_burst_count < EXPECTED_US_BURSTS)) &&
           (completion_wait_cycles < 100000)) begin
      @(posedge olt_tx_usrclk2);
      completion_wait_cycles++;
    end
    
    if ((ds_error_count == 0) && (ds_received_frame_count == PAT_NUM) &&
        (ds2_error_count == 0) && (ds2_received_frame_count == PAT_NUM) &&
        (ds_hec_checked_count == (PAT_NUM * 9)) &&
        (ds2_hec_checked_count == (PAT_NUM * 9)) &&
        (ds_mic_checked_count == PAT_NUM) &&
        (ds2_mic_checked_count == PAT_NUM) &&
        (ds_oc_checked_count >= PAT_NUM) &&
        (ds2_oc_checked_count >= PAT_NUM) &&
        (xgem_e2e_error_count == 0) &&
        (onu1_xgem_packet_count == (PAT_NUM * 2)) &&
        (onu2_xgem_packet_count == (PAT_NUM * 2)) &&
        (onu1_xgem_accept_count == (PAT_NUM * 2)) &&
        (onu2_xgem_accept_count == (PAT_NUM * 2)) &&
        (onu1_xgem_reject_count == (PAT_NUM * 2)) &&
        (onu2_xgem_reject_count == (PAT_NUM * 2)) &&
        (us_error_count == 0) &&
        (us_schedule_error_count == 0) &&
        (us_collision_count == 0) &&
        (onu1_scheduled_burst_count == 9) &&
        (onu2_scheduled_burst_count == 6) &&
        (onu1_profile_checked_count == DUAL_GRANT_FRAMES) &&
        (onu2_profile_checked_count == DUAL_GRANT_FRAMES) &&
        onu1_fec_reference_valid &&
        onu2_fec_reference_valid &&
        (upstream_fec_codeword_count == (DUAL_GRANT_FRAMES * 2 * 3)) &&
        (physical_fec_parity_word_count ==
         (DUAL_GRANT_FRAMES * 2 * 3 * 8)) &&
        (upstream_seed_checked_count == EXPECTED_US_BURSTS) &&
        (upstream_timing_checked_count == EXPECTED_US_BURSTS) &&
        (mac_sop_checked_count == mac_bwmap_schedule_count) &&
        (mac_sop_preamble_count == EXPECTED_US_BURSTS) &&
        (dynamic_preamble_word_count == EXPECTED_PREAMBLE_WORDS) &&
        (dynamic_delimiter_word_count ==
         (EXPECTED_US_BURSTS + (DUAL_GRANT_FRAMES * 2))) &&
        (upstream_seed_change_count > 0) &&
        (u_ONU.u_onu_phy_encap.profile_version[1] == 1) &&
        (u_ONU.u_onu_phy_encap.profile_version[2] == 1) &&
        (u_ONU2.u_onu_phy_encap.profile_version[1] == 1) &&
        (u_ONU2.u_onu_phy_encap.profile_version[2] == 1) &&
        (u_OLT.u_olt_sop_engine.profile_version[1] == 1) &&
        (u_OLT.u_olt_sop_engine.profile_version[2] == 1) &&
        (u_ONU.u_onu_phy_encap.profile_delimiter[1] ==
         64'hd122334455667788) &&
        (u_ONU.u_onu_phy_encap.profile_delimiter[2] ==
         64'he155667788000000) &&
        (u_ONU2.u_onu_phy_encap.profile_preamble[1] ==
         64'h1122334455667788) &&
        (u_ONU2.u_onu_phy_encap.profile_preamble[2] ==
         64'haabbccddee000000) &&
        (u_ONU.u_onu_phy_encap.profile_preamble_count[1] == 8) &&
        (u_ONU.u_onu_phy_encap.profile_preamble_count[2] == 10) &&
        (u_ONU.u_onu_phy_encap.profile_delimiter_length[1] == 8) &&
        (u_ONU.u_onu_phy_encap.profile_preamble_length[2] == 5) &&
        (u_OLT.u_olt_sop_engine.profile_delimiter[1] ==
         64'hd122334455667788) &&
        (u_OLT.u_olt_sop_engine.profile_delimiter[2] ==
         64'he155667788000000) &&
        (dual_grant_received_count == (DUAL_GRANT_FRAMES * 2)) &&
        rs_error_injection_tests_passed &&
        ploamu_builder_tests_passed &&
        tcont_dba_tests_passed &&
        (e2e_dba_grant_count == 2) &&
        (onu1_tcont_dequeue_count > 0) &&
        (onu2_tcont_dequeue_count > 0) &&
        activation_fsm_tests_passed &&
        (u_ONU.activation_state == 3'd4) &&
        (u_ONU.activation_onu_id == 10'h333) &&
        (u_ONU2.activation_state == 3'd4) &&
        (u_ONU2.activation_onu_id == 10'h334) &&
        xgem_filter_tests_passed &&
        hec_fault_tests_passed &&
        bwmap_attribute_tests_passed &&
        security_lifecycle_tests_passed &&
        (us_received_burst_count == EXPECTED_US_BURSTS) &&
        (us_scheduled_burst_count == EXPECTED_US_BURSTS) &&
        (verification_assertion_failures == 0)) begin
      $display("============================================================");
      $display("TEST PASSED: DS ONU1/ONU2=%0d/%0d frames, US bursts=%0d",
               ds_received_frame_count, ds2_received_frame_count,
               us_received_burst_count);
      $display("HEC PASSED: ONU1/ONU2=%0d/%0d protected structures",
               ds_hec_checked_count, ds2_hec_checked_count);
      $display("PLOAM MIC PASSED: ONU1/ONU2=%0d/%0d messages",
               ds_mic_checked_count, ds2_mic_checked_count);
      $display("PSBd OC PASSED: ONU1/ONU2=%0d/%0d complete OC structures",
               ds_oc_checked_count, ds2_oc_checked_count);
      $display("BURST PROFILE PASSED: ONU1 profile %0d / ONU2 profile %0d, %0d grants each",
               ONU1_DUAL_BURST_PROFILE, ONU2_DUAL_BURST_PROFILE,
               DUAL_GRANT_FRAMES);
      $display("PROFILE CONTROL PASSED: profile 1/2 PLOAM versions installed at OLT and both ONUs");
      $display("UPSTREAM FEC PASSED: %0d RS(248,216) codewords checked",
               upstream_fec_codeword_count);
      $display("PHYSICAL FEC PASSED: %0d transmitted parity words checked",
               physical_fec_parity_word_count);
      $display("RS ERROR INJECTION PASSED: full/shortened 16-symbol corrected, 17-symbol rejected");
      $display("UPSTREAM PLOAM PASSED: Serial_Number_ONU, Registration, Acknowledgement, and MIC");
      $display("T-CONT/DBA PASSED: independent occupancy, grant-bounded dequeue, rounded/capped dynamic grants");
      $display("END-TO-END T-CONT/DBA PASSED: %0d reports/grants, ONU1/ONU2 dequeued %0d/%0d words",
               e2e_dba_grant_count, onu1_tcont_dequeue_count,
               onu2_tcont_dequeue_count);
      $display("ACTIVATION PASSED: O1/O2-3/O4/O5/O6/O7, quiet windows, grant responses, and timer recovery");
      $display("ACTIVATION INTEGRATION PASSED: ONU1/ONU2 reached O5 with ONU-IDs 0x333/0x334");
      $display("XGEM FILTER PASSED: provisioned and broadcast accepted; unprovisioned and malformed rejected");
      $display("DS HEC FAULT INJECTION PASSED: PSBd/HLend/BWmap/XGEM corrected or rejected; state recovered");
      $display("BWMAP ATTRIBUTES PASSED: DBRu/PLOAMu/FEC profile/timing/size and activation allocations");
      $display("SECURITY LIFECYCLE PASSED: MSK/SK/PLOAM_IK/KEK, replay, switching, and direction keys");
      $display("END-TO-END XGEM PASSED: ONU1/ONU2=%0d/%0d packets, %0d rejected at each ONU",
               onu1_xgem_packet_count, onu2_xgem_packet_count,
               onu1_xgem_reject_count);
      $display("UPSTREAM TIMING PASSED: %0d grants matched TEqD + StartTime; response setting is 34-36 us",
               upstream_timing_checked_count);
      $display("MAC SOP PASSED: %0d/%0d BWmap events generated SOP; %0d modeled bursts aligned with preamble",
               mac_sop_checked_count, mac_bwmap_schedule_count,
               mac_sop_preamble_count);
      $display("DYNAMIC OVERHEAD PASSED: %0d preamble words and %0d delimiters matched selected profiles",
               dynamic_preamble_word_count, dynamic_delimiter_word_count);
      $display("UPSTREAM SCRAMBLING PASSED: %0d SFC-derived preloads checked, %0d frame changes",
               upstream_seed_checked_count, upstream_seed_change_count);
      $display("============================================================");
    end
    else begin
      $display("============================================================");
      $display("TEST FAILED: DS1 err/frames=%0d/%0d/%0d DS2 err/frames=%0d/%0d/%0d, US data/schedule/collision errors=%0d/%0d/%0d received/scheduled=%0d/%0d ONU1/ONU2=%0d/%0d dual-received=%0d",
               ds_error_count, ds_received_frame_count, PAT_NUM,
               ds2_error_count, ds2_received_frame_count, PAT_NUM,
               us_error_count, us_schedule_error_count, us_collision_count,
               us_received_burst_count, us_scheduled_burst_count,
               onu1_scheduled_burst_count, onu2_scheduled_burst_count,
               dual_grant_received_count);
      $display("OVERHEAD DEBUG: words preamble/delimiter=%0d/%0d; ONU profile1 d=%016h p=%016h len=%0d/%0d repeat=%0d; profile2 d=%016h p=%016h len=%0d/%0d repeat=%0d; OLT d1/d2=%016h/%016h",
               dynamic_preamble_word_count, dynamic_delimiter_word_count,
               u_ONU.u_onu_phy_encap.profile_delimiter[1],
               u_ONU.u_onu_phy_encap.profile_preamble[1],
               u_ONU.u_onu_phy_encap.profile_delimiter_length[1],
               u_ONU.u_onu_phy_encap.profile_preamble_length[1],
               u_ONU.u_onu_phy_encap.profile_preamble_count[1],
               u_ONU.u_onu_phy_encap.profile_delimiter[2],
               u_ONU.u_onu_phy_encap.profile_preamble[2],
               u_ONU.u_onu_phy_encap.profile_delimiter_length[2],
               u_ONU.u_onu_phy_encap.profile_preamble_length[2],
               u_ONU.u_onu_phy_encap.profile_preamble_count[2],
               u_OLT.u_olt_sop_engine.profile_delimiter[1],
               u_OLT.u_olt_sop_engine.profile_delimiter[2]);
      $display("============================================================");
      $error("Self-checking regression failed");
    end
    $finish;
  end

  initial begin : preload_onu1_tcont
    e2e_onu1_s_valid = 1'b0;
    e2e_onu1_s_data = '0;
    e2e_onu1_s_last = 1'b0;
    @(negedge onu_tx_reset);
    repeat (64) @(posedge onu_tx_usrclk2);
    for (int word_index = 0;
         word_index < (6 * (GRANT_SIZE * 4 + 2));) begin
      @(negedge onu_tx_usrclk2);
      e2e_onu1_s_valid = 1'b1;
      e2e_onu1_s_data = word_index % (GRANT_SIZE * 4 + 2);
      e2e_onu1_s_last =
          ((word_index % (GRANT_SIZE * 4 + 2)) ==
           (GRANT_SIZE * 4 + 1));
      if (e2e_onu1_s_ready)
        word_index++;
    end
    @(negedge onu_tx_usrclk2);
    e2e_onu1_s_valid = 1'b0;
  end

  initial begin : preload_onu2_tcont
    e2e_onu2_s_valid = 1'b0;
    e2e_onu2_s_data = '0;
    e2e_onu2_s_last = 1'b0;
    @(negedge onu2_tx_reset);
    repeat (64) @(posedge onu2_tx_usrclk2);
    for (int word_index = 0;
         word_index < (6 * (GRANT_SIZE * 4 + 2));) begin
      @(negedge onu2_tx_usrclk2);
      e2e_onu2_s_valid = 1'b1;
      e2e_onu2_s_data =
          32'h20000000 | (word_index % (GRANT_SIZE * 4 + 2));
      e2e_onu2_s_last =
          ((word_index % (GRANT_SIZE * 4 + 2)) ==
           (GRANT_SIZE * 4 + 1));
      if (e2e_onu2_s_ready)
        word_index++;
    end
    @(negedge onu2_tx_usrclk2);
    e2e_onu2_s_valid = 1'b0;
  end

  always @(posedge onu_tx_usrclk2)
    if (!onu_tx_reset && e2e_onu1_m_valid)
      onu1_tcont_dequeue_count++;

  always @(posedge onu2_tx_usrclk2)
    if (!onu2_tx_reset && e2e_onu2_m_valid)
      onu2_tcont_dequeue_count++;

  // ==========================================================================
  // Data Checker & Receiver
  // ==========================================================================
  always @(posedge onu_rx_usrclk2) begin : onu1_xgem_e2e_checker
    logic [31:0] expected_word;
    if (!onu_rx_reset) begin
      if (u_ONU.xgem_client_accepted)
        onu1_xgem_accept_count++;
      if (u_ONU.xgem_client_rejected)
        onu1_xgem_reject_count++;
      if (u_ONU.xgem_client_malformed) begin
        $error("[%0t] ONU1 end-to-end XGEM packet reported malformed",
               $time);
        xgem_e2e_error_count++;
      end
      if (u_ONU.xgem_client_tvalid && u_ONU.xgem_client_tready) begin
        if (golden_xgem_onu1.size() == 0) begin
          $error("[%0t] ONU1 produced unexpected XGEM word 0x%08h",
                 $time, u_ONU.xgem_client_tdata);
          xgem_e2e_error_count++;
        end
        else begin
          expected_word = golden_xgem_onu1.pop_front();
          if ((u_ONU.xgem_client_tdata != expected_word) ||
              (u_ONU.xgem_client_tkeep != 4'hf) ||
              (u_ONU.xgem_client_tlast !=
               ((onu1_xgem_word_count % 3) == 2))) begin
            $error("[%0t] ONU1 XGEM mismatch: expected 0x%08h got 0x%08h keep=%h last=%0b",
                   $time, expected_word, u_ONU.xgem_client_tdata,
                   u_ONU.xgem_client_tkeep, u_ONU.xgem_client_tlast);
            xgem_e2e_error_count++;
          end
        end
        onu1_xgem_word_count++;
        if (u_ONU.xgem_client_tlast)
          onu1_xgem_packet_count++;
      end
    end
  end

  always @(posedge onu2_rx_usrclk2) begin : onu2_xgem_e2e_checker
    logic [31:0] expected_word;
    if (!onu2_rx_reset) begin
      if (u_ONU2.xgem_client_accepted)
        onu2_xgem_accept_count++;
      if (u_ONU2.xgem_client_rejected)
        onu2_xgem_reject_count++;
      if (u_ONU2.xgem_client_malformed) begin
        $error("[%0t] ONU2 end-to-end XGEM packet reported malformed",
               $time);
        xgem_e2e_error_count++;
      end
      if (u_ONU2.xgem_client_tvalid && u_ONU2.xgem_client_tready) begin
        if (golden_xgem_onu2.size() == 0) begin
          $error("[%0t] ONU2 produced unexpected XGEM word 0x%08h",
                 $time, u_ONU2.xgem_client_tdata);
          xgem_e2e_error_count++;
        end
        else begin
          expected_word = golden_xgem_onu2.pop_front();
          if ((u_ONU2.xgem_client_tdata != expected_word) ||
              (u_ONU2.xgem_client_tkeep != 4'hf) ||
              (u_ONU2.xgem_client_tlast !=
               ((onu2_xgem_word_count % 3) == 2))) begin
            $error("[%0t] ONU2 XGEM mismatch: expected 0x%08h got 0x%08h keep=%h last=%0b",
                   $time, expected_word, u_ONU2.xgem_client_tdata,
                   u_ONU2.xgem_client_tkeep, u_ONU2.xgem_client_tlast);
            xgem_e2e_error_count++;
          end
        end
        onu2_xgem_word_count++;
        if (u_ONU2.xgem_client_tlast)
          onu2_xgem_packet_count++;
      end
    end
  end

  always @(posedge onu_rx_usrclk2) begin : onu1_oc_checker
    if (!onu_rx_reset && u_ONU.phy_decap_oc_valid) begin
      if (!u_ONU.phy_decap_oc_hec_valid ||
          (u_ONU.phy_decap_oc_body != EXPECTED_OC_BODY)) begin
        $error("[%0t] ONU1 PSBd OC invalid: body=0x%013h HEC=%0b",
               $time, u_ONU.phy_decap_oc_body,
               u_ONU.phy_decap_oc_hec_valid);
        ds_error_count++;
      end
      else begin
        ds_oc_checked_count++;
      end
    end
  end

  always @(posedge onu2_rx_usrclk2) begin : onu2_oc_checker
    if (!onu2_rx_reset && u_ONU2.phy_decap_oc_valid) begin
      if (!u_ONU2.phy_decap_oc_hec_valid ||
          (u_ONU2.phy_decap_oc_body != EXPECTED_OC_BODY)) begin
        $error("[%0t] ONU2 PSBd OC invalid: body=0x%013h HEC=%0b",
               $time, u_ONU2.phy_decap_oc_body,
               u_ONU2.phy_decap_oc_hec_valid);
        ds2_error_count++;
      end
      else begin
        ds2_oc_checked_count++;
      end
    end
  end

  // StartTime is expressed in four-word (16-byte) units in this model. The
  // scheduler leaves its EqD wait two cycles after the terminal count and
  // presents us_fire one cycle after the selected block becomes current,
  // giving the exact latency below.
  always @(posedge onu_tx_usrclk2) begin : onu1_exact_timing_checker
    integer frame_slot;
    longint unsigned measured_cycles;
    longint unsigned expected_cycles;

    if (onu_tx_reset) begin
      onu1_timing_cycle = 0;
      onu1_frame_timing_valid = 0;
    end
    else begin
      onu1_timing_cycle++;
      if (u_ONU.ds_sop_tx) begin
        frame_slot = u_ONU.u_onu_phy_encap.frame_cnt;
        onu1_frame_start_cycle[frame_slot] = onu1_timing_cycle;
        onu1_frame_teqd_cycles[frame_slot] =
            u_ONU.u_onu_phy_encap.teqd_cyc_cnt;
        onu1_frame_timing_valid[frame_slot] = 1'b1;
      end
      if (u_ONU.u_onu_phy_encap.us_fire) begin
        frame_slot =
            u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tuser;
        if (!onu1_frame_timing_valid[frame_slot]) begin
          $error("[%0t] US TIMING: ONU1 grant has no matching DS frame start",
                 $time);
          us_schedule_error_count++;
        end
        else begin
          measured_cycles =
              onu1_timing_cycle-onu1_frame_start_cycle[frame_slot];
          expected_cycles =
              onu1_frame_teqd_cycles[frame_slot] +
              (u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19] * 4) - 1;
          if (measured_cycles != expected_cycles) begin
            $error("[%0t] US TIMING: ONU1 measured %0d cycles, expected %0d (TEqD=%0d StartTime=%0d)",
                   $time, measured_cycles, expected_cycles,
                   onu1_frame_teqd_cycles[frame_slot],
                   u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19]);
            us_schedule_error_count++;
          end
          else
            upstream_timing_checked_count++;
        end
      end
    end
  end

  always @(posedge onu2_tx_usrclk2) begin : onu2_exact_timing_checker
    integer frame_slot;
    longint unsigned measured_cycles;
    longint unsigned expected_cycles;

    if (onu2_tx_reset) begin
      onu2_timing_cycle = 0;
      onu2_frame_timing_valid = 0;
    end
    else begin
      onu2_timing_cycle++;
      if (u_ONU2.ds_sop_tx) begin
        frame_slot = u_ONU2.u_onu_phy_encap.frame_cnt;
        onu2_frame_start_cycle[frame_slot] = onu2_timing_cycle;
        onu2_frame_teqd_cycles[frame_slot] =
            u_ONU2.u_onu_phy_encap.teqd_cyc_cnt;
        onu2_frame_timing_valid[frame_slot] = 1'b1;
      end
      if (u_ONU2.u_onu_phy_encap.us_fire) begin
        frame_slot =
            u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tuser;
        if (!onu2_frame_timing_valid[frame_slot]) begin
          $error("[%0t] US TIMING: ONU2 grant has no matching DS frame start",
                 $time);
          us_schedule_error_count++;
        end
        else begin
          measured_cycles =
              onu2_timing_cycle-onu2_frame_start_cycle[frame_slot];
          expected_cycles =
              onu2_frame_teqd_cycles[frame_slot] +
              (u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19] * 4) - 1;
          if (measured_cycles != expected_cycles) begin
            $error("[%0t] US TIMING: ONU2 measured %0d cycles, expected %0d (TEqD=%0d StartTime=%0d)",
                   $time, measured_cycles, expected_cycles,
                   onu2_frame_teqd_cycles[frame_slot],
                   u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19]);
            us_schedule_error_count++;
          end
          else
            upstream_timing_checked_count++;
        end
      end
    end
  end

  initial begin : response_time_requirement
    if ((u_ONU.u_onu_phy_encap.BW_TREQ < RESPONSE_MIN_CYCLES) ||
        (u_ONU.u_onu_phy_encap.BW_TREQ > RESPONSE_MAX_CYCLES) ||
        (u_ONU2.u_onu_phy_encap.BW_TREQ < RESPONSE_MIN_CYCLES) ||
        (u_ONU2.u_onu_phy_encap.BW_TREQ > RESPONSE_MAX_CYCLES))
      $fatal(1, "ONU response time must be 34-36 us at 311.04 MHz");
  end

  always @(posedge onu_tx_usrclk2) begin
    if (!onu_tx_reset && u_ONU.u_onu_phy_encap.m_axis_tvalid) begin
      if (u_ONU.u_onu_phy_encap.send_state == 1) begin
        dynamic_preamble_word_count++;
        if ((u_ONU.u_onu_phy_encap.m_axis_tdata !==
             ((u_ONU.u_onu_phy_encap.active_preamble_length > 4) &&
              u_ONU.u_onu_phy_encap.preamble_cnt[0] ?
              u_ONU.u_onu_phy_encap.active_preamble[31:0] :
              u_ONU.u_onu_phy_encap.active_preamble[63:32])) ||
            (u_ONU.u_onu_phy_encap.m_axis_tkeep !==
             keep_for_overhead_word(
                 u_ONU.u_onu_phy_encap.active_preamble_length,
                 (u_ONU.u_onu_phy_encap.active_preamble_length > 4) &&
                 u_ONU.u_onu_phy_encap.preamble_cnt[0]))) begin
          $error("[%0t] BURST PROFILE: ONU1 preamble pattern/length mismatch",
                 $time);
          us_schedule_error_count++;
        end
      end
      if (u_ONU.u_onu_phy_encap.send_state == 2) begin
        dynamic_delimiter_word_count++;
        if ((u_ONU.u_onu_phy_encap.m_axis_tdata !==
             (u_ONU.u_onu_phy_encap.delimiter_word_index ?
              u_ONU.u_onu_phy_encap.active_delimiter[31:0] :
              u_ONU.u_onu_phy_encap.active_delimiter[63:32])) ||
            (u_ONU.u_onu_phy_encap.m_axis_tkeep !==
             keep_for_overhead_word(
                 u_ONU.u_onu_phy_encap.active_delimiter_length,
                 u_ONU.u_onu_phy_encap.delimiter_word_index))) begin
          $error("[%0t] BURST PROFILE: ONU1 delimiter pattern/length mismatch",
                 $time);
          us_schedule_error_count++;
        end
      end
    end
  end

  always @(posedge onu2_tx_usrclk2) begin
    if (!onu2_tx_reset && u_ONU2.u_onu_phy_encap.m_axis_tvalid) begin
      if (u_ONU2.u_onu_phy_encap.send_state == 1) begin
        dynamic_preamble_word_count++;
        if ((u_ONU2.u_onu_phy_encap.m_axis_tdata !==
             ((u_ONU2.u_onu_phy_encap.active_preamble_length > 4) &&
              u_ONU2.u_onu_phy_encap.preamble_cnt[0] ?
              u_ONU2.u_onu_phy_encap.active_preamble[31:0] :
              u_ONU2.u_onu_phy_encap.active_preamble[63:32])) ||
            (u_ONU2.u_onu_phy_encap.m_axis_tkeep !==
             keep_for_overhead_word(
                 u_ONU2.u_onu_phy_encap.active_preamble_length,
                 (u_ONU2.u_onu_phy_encap.active_preamble_length > 4) &&
                 u_ONU2.u_onu_phy_encap.preamble_cnt[0]))) begin
          $error("[%0t] BURST PROFILE: ONU2 preamble pattern/length mismatch",
                 $time);
          us_schedule_error_count++;
        end
      end
      if (u_ONU2.u_onu_phy_encap.send_state == 2) begin
        dynamic_delimiter_word_count++;
        if ((u_ONU2.u_onu_phy_encap.m_axis_tdata !==
             (u_ONU2.u_onu_phy_encap.delimiter_word_index ?
              u_ONU2.u_onu_phy_encap.active_delimiter[31:0] :
              u_ONU2.u_onu_phy_encap.active_delimiter[63:32])) ||
            (u_ONU2.u_onu_phy_encap.m_axis_tkeep !==
             keep_for_overhead_word(
                 u_ONU2.u_onu_phy_encap.active_delimiter_length,
                 u_ONU2.u_onu_phy_encap.delimiter_word_index))) begin
          $error("[%0t] BURST PROFILE: ONU2 delimiter pattern/length mismatch",
                 $time);
          us_schedule_error_count++;
        end
      end
    end
  end

  always @(posedge olt_tx_usrclk2) begin : mac_generated_sop_checker
    if (olt_tx_reset) begin
      olt_mac_cycle = 0;
      last_bwmap_schedule_cycle = 0;
      bwmap_schedule_pending = 0;
    end
    else begin
      olt_mac_cycle++;
      if (u_OLT.u_olt_sop_engine.schedule_fire) begin
        last_bwmap_schedule_cycle = olt_mac_cycle;
        bwmap_schedule_pending = 1'b1;
        mac_bwmap_schedule_count++;
      end
      if (u_OLT.u_olt_sop_engine.us_sop_out) begin
        if (!bwmap_schedule_pending ||
            ((olt_mac_cycle-last_bwmap_schedule_cycle) != 2)) begin
          $error("[%0t] MAC SOP: pulse was not generated two cycles after BWmap scheduling",
                 $time);
          us_schedule_error_count++;
        end
        if (((u_ONU.u_onu_phy_encap.send_state == 1) &&
             u_ONU.u_onu_phy_encap.m_axis_tvalid) ||
            ((u_ONU2.u_onu_phy_encap.send_state == 1) &&
             u_ONU2.u_onu_phy_encap.m_axis_tvalid))
          mac_sop_preamble_count++;
        mac_sop_checked_count++;
        bwmap_schedule_pending = 1'b0;
      end
    end
  end

  always @(posedge onu_tx_usrclk2) begin
    if (!onu_tx_reset &&
        u_ONU.u_onu_phy_encap.active_fec_enabled &&
        u_ONU.u_onu_phy_encap.fec_encoder_tvalid &&
        u_ONU.u_onu_phy_encap.fec_encoder_tready) begin
      if (((onu1_encoded_word_index >= 54) &&
           (onu1_encoded_word_index < 62)) ||
          ((onu1_encoded_word_index >= 116) &&
           (onu1_encoded_word_index < 124)) ||
          ((onu1_encoded_word_index >= 146) &&
           (onu1_encoded_word_index < 154))) begin
        int block_index;
        int parity_index;
        block_index = (onu1_encoded_word_index < 62) ? 0 :
                      (onu1_encoded_word_index < 124) ? 1 : 2;
        parity_index = onu1_encoded_word_index -
                       ((block_index == 0) ? 54 :
                        (block_index == 1) ? 116 : 146);
        if (u_ONU.u_onu_phy_encap.fec_encoder_tdata !==
            upstream_fec_digest(32'h00000000)
              [767-block_index*256-parity_index*32 -: 32]) begin
          $error("[%0t] PHYSICAL FEC: ONU1 block %0d parity word %0d mismatch",
                 $time, block_index, parity_index);
          us_schedule_error_count++;
        end
        physical_fec_parity_word_count++;
      end
      if (u_ONU.u_onu_phy_encap.fec_encoder_tlast)
        onu1_encoded_word_index = 0;
      else
        onu1_encoded_word_index++;
    end

    if (!onu_tx_reset && u_ONU.u_onu_phy_encap.us_fire) begin
      $display("[%0t] US SEED: ONU1 SFC=0x%013h OLT SFC=0x%013h",
               $time, u_ONU.phy_decap_sfc_out, u_OLT.olt_sfc);
      if (u_ONU.phy_decap_sfc_out !== u_OLT.olt_sfc) begin
        $error("[%0t] US SEED: ONU1 and OLT SFC differ", $time);
        us_schedule_error_count++;
      end
      if (last_upstream_seed_valid &&
          (u_ONU.phy_decap_sfc_out != last_upstream_seed))
        upstream_seed_change_count++;
      last_upstream_seed = u_ONU.phy_decap_sfc_out;
      last_upstream_seed_valid = 1'b1;
      upstream_seed_checked_count++;
      us_scheduled_burst_count++;
      onu1_scheduled_burst_count++;

      // ONU1's first three opportunities come from the activation frames.
      // Every later opportunity must be the first grant of a dual-ONU frame.
      if (onu1_scheduled_burst_count > 3) begin
        if (u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19] !==
            ONU1_DUAL_START_TIME) begin
          $error("[%0t] US TIMING: ONU1 dual grant %0d StartTime expected 0x%04h, got 0x%04h",
                 $time, onu1_scheduled_burst_count - 3,
                 ONU1_DUAL_START_TIME,
                 u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19]);
          us_schedule_error_count++;
        end
        if (u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[1:0] !==
            ONU1_DUAL_BURST_PROFILE) begin
          $error("[%0t] US PROFILE: ONU1 dual grant %0d expected profile %0d, got %0d",
                 $time, onu1_scheduled_burst_count - 3,
                 ONU1_DUAL_BURST_PROFILE,
                 u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[1:0]);
          us_schedule_error_count++;
        end
        if (u_ONU.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[1:0] == 0) begin
          $error("[%0t] US FEC: ONU1 dual grant selected a non-FEC profile",
                 $time);
          us_schedule_error_count++;
        end
        if (!onu1_fec_reference_valid) begin
          onu1_fec_reference = upstream_fec_digest(32'h00000000);
          onu1_fec_reference_valid = 1'b1;
        end
        else if (upstream_fec_digest(32'h00000000) !== onu1_fec_reference) begin
          $error("[%0t] US FEC: ONU1 parity changed for identical burst data",
                 $time);
          us_schedule_error_count++;
        end
        upstream_fec_codeword_count += 3;
        onu1_profile_checked_count++;
        if (onu1_scheduled_burst_count > (3 + DUAL_GRANT_FRAMES)) begin
          $error("[%0t] US OWNER: unexpected extra ONU1 dual-frame grant", $time);
          us_schedule_error_count++;
        end
      end
    end
  end

  always @(posedge onu2_tx_usrclk2) begin
    if (!onu2_tx_reset &&
        u_ONU2.u_onu_phy_encap.active_fec_enabled &&
        u_ONU2.u_onu_phy_encap.fec_encoder_tvalid &&
        u_ONU2.u_onu_phy_encap.fec_encoder_tready) begin
      if (((onu2_encoded_word_index >= 54) &&
           (onu2_encoded_word_index < 62)) ||
          ((onu2_encoded_word_index >= 116) &&
           (onu2_encoded_word_index < 124)) ||
          ((onu2_encoded_word_index >= 146) &&
           (onu2_encoded_word_index < 154))) begin
        int block_index;
        int parity_index;
        block_index = (onu2_encoded_word_index < 62) ? 0 :
                      (onu2_encoded_word_index < 124) ? 1 : 2;
        parity_index = onu2_encoded_word_index -
                       ((block_index == 0) ? 54 :
                        (block_index == 1) ? 116 : 146);
        if (u_ONU2.u_onu_phy_encap.fec_encoder_tdata !==
            upstream_fec_digest(32'h20000000)
              [767-block_index*256-parity_index*32 -: 32]) begin
          $error("[%0t] PHYSICAL FEC: ONU2 block %0d parity word %0d mismatch",
                 $time, block_index, parity_index);
          us_schedule_error_count++;
        end
        physical_fec_parity_word_count++;
      end
      if (u_ONU2.u_onu_phy_encap.fec_encoder_tlast)
        onu2_encoded_word_index = 0;
      else
        onu2_encoded_word_index++;
    end

    if (!onu2_tx_reset && u_ONU2.u_onu_phy_encap.us_fire) begin
      $display("[%0t] US SEED: ONU2 SFC=0x%013h OLT SFC=0x%013h",
               $time, u_ONU2.phy_decap_sfc_out, u_OLT.olt_sfc);
      if (u_ONU2.phy_decap_sfc_out !== u_OLT.olt_sfc) begin
        $error("[%0t] US SEED: ONU2 and OLT SFC differ", $time);
        us_schedule_error_count++;
      end
      if (last_upstream_seed_valid &&
          (u_ONU2.phy_decap_sfc_out != last_upstream_seed))
        upstream_seed_change_count++;
      last_upstream_seed = u_ONU2.phy_decap_sfc_out;
      last_upstream_seed_valid = 1'b1;
      upstream_seed_checked_count++;
      us_scheduled_burst_count++;
      onu2_scheduled_burst_count++;
      if (u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19] !==
          ONU2_DUAL_START_TIME) begin
        $error("[%0t] US TIMING: ONU2 grant %0d StartTime expected 0x%04h, got 0x%04h",
               $time, onu2_scheduled_burst_count, ONU2_DUAL_START_TIME,
               u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[34:19]);
        us_schedule_error_count++;
      end
      if (u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[1:0] !==
          ONU2_DUAL_BURST_PROFILE) begin
        $error("[%0t] US PROFILE: ONU2 grant %0d expected profile %0d, got %0d",
               $time, onu2_scheduled_burst_count,
               ONU2_DUAL_BURST_PROFILE,
               u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[1:0]);
        us_schedule_error_count++;
      end
      if (u_ONU2.u_onu_phy_encap.m_axis_fifo_bwmap_tdata[1:0] == 0) begin
        $error("[%0t] US FEC: ONU2 grant selected a non-FEC profile", $time);
        us_schedule_error_count++;
      end
      if (!onu2_fec_reference_valid) begin
        onu2_fec_reference = upstream_fec_digest(32'h20000000);
        onu2_fec_reference_valid = 1'b1;
      end
      else if (upstream_fec_digest(32'h20000000) !== onu2_fec_reference) begin
        $error("[%0t] US FEC: ONU2 parity changed for identical burst data",
               $time);
        us_schedule_error_count++;
      end
      upstream_fec_codeword_count += 3;
      onu2_profile_checked_count++;
      if (onu2_scheduled_burst_count > DUAL_GRANT_FRAMES) begin
        $error("[%0t] US OWNER: unexpected extra ONU2 grant", $time);
        us_schedule_error_count++;
      end
    end
  end

  always @(posedge gtwiz_clk) begin
    if (!gtwiz_reset && onu1_burst_active && onu2_burst_active) begin
      $error("[%0t] UPSTREAM COLLISION: ONU1 and ONU2 burst windows overlap", $time);
      us_collision_count++;
    end
  end

  initial begin
    logic [C_AXIS_DATA_WIDTH-1:0] expected_data;
    logic [C_AXIS_DATA_WIDTH-1:0] allocation_word0;
    logic [319:0] ploam_content;
    logic [63:0] expected_mic;
    
    m_axis_onu_tready <= 1'b1;

    @(negedge onu_rx_reset);
    forever begin
      @(posedge onu_rx_usrclk2);
      if (m_axis_onu_tvalid && m_axis_onu_tready &&
          (ds_received_frame_count < PAT_NUM)) begin
        if ((ds_received_word_count == 0) &&
            !hec_valid_32(m_axis_onu_tdata)) begin
          $error("[%0t] DS HEC: frame %0d invalid HLend HEC in 0x%08h",
                 $time, ds_received_frame_count + 1, m_axis_onu_tdata);
          ds_error_count++;
        end
        else if ((ds_received_word_count >= 1) &&
                 (ds_received_word_count <= 16)) begin
          if (ds_received_word_count[0]) begin
            allocation_word0 = m_axis_onu_tdata;
          end
          else if (!hec_valid_64({allocation_word0, m_axis_onu_tdata})) begin
            $error("[%0t] DS HEC: frame %0d allocation %0d invalid HEC in 0x%016h",
                   $time, ds_received_frame_count + 1,
                   ds_received_word_count / 2,
                   {allocation_word0, m_axis_onu_tdata});
            ds_error_count++;
          end
        end
        if ((ds_received_word_count == 0) ||
            ((ds_received_word_count >= 2) &&
             (ds_received_word_count <= 16) &&
             !ds_received_word_count[0]))
          ds_hec_checked_count++;

        if ((ds_received_word_count >= 17) &&
            (ds_received_word_count <= 26))
          ploam_content[319 - (ds_received_word_count - 17)*32 -: 32] =
              m_axis_onu_tdata;
        else if (ds_received_word_count == 27) begin
          expected_mic = downstream_ploam_mic(ploam_content);
          if (m_axis_onu_tdata !== expected_mic[63:32]) begin
            $error("[%0t] DS MIC: frame %0d upper MIC expected 0x%08h, got 0x%08h",
                   $time, ds_received_frame_count + 1,
                   expected_mic[63:32], m_axis_onu_tdata);
            ds_error_count++;
          end
        end
        else if (ds_received_word_count == 28) begin
          if (m_axis_onu_tdata !== expected_mic[31:0]) begin
            $error("[%0t] DS MIC: frame %0d lower MIC expected 0x%08h, got 0x%08h",
                   $time, ds_received_frame_count + 1,
                   expected_mic[31:0], m_axis_onu_tdata);
            ds_error_count++;
          end
          ds_mic_checked_count++;
        end

        if (golden_ds.size() == 0) begin
          $error("[%0t] DS CHECKER: unexpected word 0x%08h", $time, m_axis_onu_tdata);
          ds_error_count++;
        end
        else begin
          expected_data = golden_ds.pop_front();
          if (m_axis_onu_tdata !== expected_data) begin
            $error("[%0t] DS CHECKER: frame %0d word %0d expected 0x%08h, got 0x%08h",
                   $time, ds_received_frame_count + 1, ds_received_word_count,
                   expected_data, m_axis_onu_tdata);
            ds_error_count++;
          end
        end

        if (m_axis_onu_tkeep !== 4'hf) begin
          $error("[%0t] DS CHECKER: invalid TKEEP 0x%h", $time, m_axis_onu_tkeep);
          ds_error_count++;
        end

        ds_received_word_count++;
        if (m_axis_onu_tlast) begin
          if (ds_received_word_count != DS_HEADER_WORDS) begin
            $error("[%0t] DS CHECKER: frame length %0d words, expected %0d",
                   $time, ds_received_word_count, DS_HEADER_WORDS);
            ds_error_count++;
          end
          ds_received_frame_count++;
          $display("[%0t] DS CHECKER: frame %0d checked (%0d header words)",
                   $time, ds_received_frame_count, ds_received_word_count);
          ds_received_word_count = 0;
        end
      end
    end
  end

  initial begin
    logic [C_AXIS_DATA_WIDTH-1:0] expected_data;
    logic [C_AXIS_DATA_WIDTH-1:0] allocation_word0;
    logic [319:0] ploam_content;
    logic [63:0] expected_mic;

    m_axis_onu2_tready <= 1'b1;
    @(negedge onu2_rx_reset);
    forever begin
      @(posedge onu2_rx_usrclk2);
      if (m_axis_onu2_tvalid && m_axis_onu2_tready &&
          (ds2_received_frame_count < PAT_NUM)) begin
        if ((ds2_received_word_count == 0) &&
            !hec_valid_32(m_axis_onu2_tdata)) begin
          $error("[%0t] ONU2 DS HEC: frame %0d invalid HLend HEC in 0x%08h",
                 $time, ds2_received_frame_count + 1, m_axis_onu2_tdata);
          ds2_error_count++;
        end
        else if ((ds2_received_word_count >= 1) &&
                 (ds2_received_word_count <= 16)) begin
          if (ds2_received_word_count[0]) begin
            allocation_word0 = m_axis_onu2_tdata;
          end
          else if (!hec_valid_64({allocation_word0, m_axis_onu2_tdata})) begin
            $error("[%0t] ONU2 DS HEC: frame %0d allocation %0d invalid HEC in 0x%016h",
                   $time, ds2_received_frame_count + 1,
                   ds2_received_word_count / 2,
                   {allocation_word0, m_axis_onu2_tdata});
            ds2_error_count++;
          end
        end
        if ((ds2_received_word_count == 0) ||
            ((ds2_received_word_count >= 2) &&
             (ds2_received_word_count <= 16) &&
             !ds2_received_word_count[0]))
          ds2_hec_checked_count++;

        if ((ds2_received_word_count >= 17) &&
            (ds2_received_word_count <= 26))
          ploam_content[319 - (ds2_received_word_count - 17)*32 -: 32] =
              m_axis_onu2_tdata;
        else if (ds2_received_word_count == 27) begin
          expected_mic = downstream_ploam_mic(ploam_content);
          if (m_axis_onu2_tdata !== expected_mic[63:32]) begin
            $error("[%0t] ONU2 DS MIC: frame %0d upper MIC expected 0x%08h, got 0x%08h",
                   $time, ds2_received_frame_count + 1,
                   expected_mic[63:32], m_axis_onu2_tdata);
            ds2_error_count++;
          end
        end
        else if (ds2_received_word_count == 28) begin
          if (m_axis_onu2_tdata !== expected_mic[31:0]) begin
            $error("[%0t] ONU2 DS MIC: frame %0d lower MIC expected 0x%08h, got 0x%08h",
                   $time, ds2_received_frame_count + 1,
                   expected_mic[31:0], m_axis_onu2_tdata);
            ds2_error_count++;
          end
          ds2_mic_checked_count++;
        end

        if (golden_ds_onu2.size() == 0) begin
          $error("[%0t] ONU2 DS CHECKER: unexpected word 0x%08h",
                 $time, m_axis_onu2_tdata);
          ds2_error_count++;
        end
        else begin
          expected_data = golden_ds_onu2.pop_front();
          if (m_axis_onu2_tdata !== expected_data) begin
            $error("[%0t] ONU2 DS CHECKER: frame %0d word %0d expected 0x%08h, got 0x%08h",
                   $time, ds2_received_frame_count + 1,
                   ds2_received_word_count, expected_data, m_axis_onu2_tdata);
            ds2_error_count++;
          end
        end

        if (m_axis_onu2_tkeep !== 4'hf) begin
          $error("[%0t] ONU2 DS CHECKER: invalid TKEEP 0x%h",
                 $time, m_axis_onu2_tkeep);
          ds2_error_count++;
        end

        ds2_received_word_count++;
        if (m_axis_onu2_tlast) begin
          if (ds2_received_word_count != DS_HEADER_WORDS) begin
            $error("[%0t] ONU2 DS CHECKER: frame length %0d words, expected %0d",
                   $time, ds2_received_word_count, DS_HEADER_WORDS);
            ds2_error_count++;
          end
          ds2_received_frame_count++;
          $display("[%0t] ONU2 DS CHECKER: frame %0d checked (%0d header words)",
                   $time, ds2_received_frame_count, ds2_received_word_count);
          ds2_received_word_count = 0;
        end
      end
    end
  end


  // =============================== Upstream =================================

  logic [C_AXIS_DATA_WIDTH-1:0] golden_us[$];

  // ==========================================================================
  // Stimulus Generator & Data Sender
  // ==========================================================================
  initial begin
    // --- Variables for file reading and sending
    integer file_handle;
    integer status;
    integer line_count = 0;
    // 一個超大的 reg 來暫存從檔案讀取的一整行十六進制數據
    reg [LINE_TOTAL_BYTES*8-1:0] line_buffer;
    logic [C_AXIS_DATA_WIDTH-1:0] current_word;
    
    
    int num_words_per_line = 0;

    // --- Initialize signals
    s_axis_onu_tvalid <= 1'b0;
    s_axis_onu_tdata  <= '0;
    s_axis_onu_tkeep  <= '0;
    s_axis_onu_tlast  <= 1'b0;

    // Wait for reset to de-assert
    @(negedge onu_tx_reset);
    #20us;

//     $display("[%0t] TB: Reset de-asserted. Starting stimulus.", $time);

//     // --- Open the hex file
//     file_handle = $fopen(FILENAME, "r");
//     if (file_handle == 0) begin
//       $error("[%0t] TB: Could not open file '%s'.", $time, FILENAME);
//       $finish;
//     end

//     // --- Read file line by line
//     while (!$feof(file_handle) && line_count < PAT_NUM) begin
    while (1) begin
//       // %h format specifier reads hexadecimal data
//       status = $fscanf(file_handle, "%h\n", line_buffer);
//       if (status == 1) begin
//         line_count++;
//         $display("[%0t] TB: Reading line %0d from file.", $time, line_count);

//         // --- Calculate number of words to send for this line
//         num_words_per_line = LINE_TOTAL_BYTES / C_AXIS_KEEP_WIDTH;
        num_words_per_line = GRANT_SIZE * 4 + 2;

//         // --- Send data word by word
        for (int i = 0; i < num_words_per_line;) begin
//           // Wait for DUT to be ready
//           // while (!s_axis_tready) begin
//           //     // $display("[%0t] TB: Waiting for s_axis_tready to be high.", $time);
//           //     @(posedge aclk);
//           // end
          
//           // Prepare data and control signals
// //          if(line_count == 1 && i == 18) s_axis_tvalid <= 1'b0;
// //          else s_axis_tvalid <= 1'b1;
          s_axis_onu_tvalid <= 1'b1;
//           // Extract the word from the line buffer.
//           // The data is sliced from MSB to LSB.
//           current_word = line_buffer[LINE_TOTAL_BYTES*8 - 1 - i*C_AXIS_DATA_WIDTH -: C_AXIS_DATA_WIDTH];
          current_word = i;
          s_axis_onu_tdata  <= current_word;
          s_axis_onu_tkeep  <= {C_AXIS_KEEP_WIDTH{1'b1}}; // Assume all bytes are valid
          s_axis_onu_tlast  <= (i == num_words_per_line - 1); // Assert tlast on the last word
          @(posedge onu_tx_usrclk2);
          
          // Push sent data to golden queue for later comparison
          if(s_axis_onu_tready) begin
            golden_us.push_back(current_word);
            i++;
          end

        end
        s_axis_onu_tvalid <= 1'b0;
        s_axis_onu_tdata  <= '0;
        s_axis_onu_tkeep  <= '0;
        s_axis_onu_tlast  <= 1'b0;
        repeat(300) @(posedge onu_tx_usrclk2);
//         // De-assert tvalid after the last word of the line is sent
//         s_axis_olt_tvalid <= 1'b0;
//         s_axis_olt_tlast  <= 1'b0;
//         $display("[%0t] TB: Finished sending line %0d. Total words: %0d.", $time, line_count, num_words_per_line);
//       end
    end

//     // --- Close file
//     $fclose(file_handle);
//     $display("[%0t] TB: Finished reading file '%s'.", $time, FILENAME);

//     // --- Wait until all data has been received and checked
//     @(posedge olt_tx_usrclk2);
//     while (golden_ds.size() > 0) begin
//         @(posedge olt_tx_usrclk2);
//     end
    
//     // Final delay to ensure checker has finished its last transaction
//     repeat(10) @(posedge olt_tx_usrclk2);
    
//     // --- The checker task will report pass/fail
//     $finish;
  end

  // ONU2 uses a distinct payload prefix so the OLT checker can identify the
  // transmitting ONU after the two serial outputs are combined.
  initial begin
    integer num_words_per_burst;
    logic [C_AXIS_DATA_WIDTH-1:0] current_word;

    s_axis_onu2_tvalid <= 1'b0;
    s_axis_onu2_tdata  <= '0;
    s_axis_onu2_tkeep  <= '0;
    s_axis_onu2_tlast  <= 1'b0;

    @(negedge onu2_tx_reset);
    #20us;

    forever begin
      num_words_per_burst = GRANT_SIZE * 4 + 2;
      for (int i = 0; i < num_words_per_burst;) begin
        current_word = 32'h20000000 | i;
        s_axis_onu2_tvalid <= 1'b1;
        s_axis_onu2_tdata  <= current_word;
        s_axis_onu2_tkeep  <= {C_AXIS_KEEP_WIDTH{1'b1}};
        s_axis_onu2_tlast  <= (i == num_words_per_burst - 1);
        @(posedge onu2_tx_usrclk2);
        if (s_axis_onu2_tready) i++;
      end
      s_axis_onu2_tvalid <= 1'b0;
      s_axis_onu2_tdata  <= '0;
      s_axis_onu2_tkeep  <= '0;
      s_axis_onu2_tlast  <= 1'b0;
      repeat(300) @(posedge onu2_tx_usrclk2);
    end
  end

  // ==========================================================================
  // Data Checker & Receiver
  // ==========================================================================
  initial begin
    logic [31:0] expected_us_data;
    m_axis_olt_tready <= 1'b1;

    @(negedge olt_rx_reset);
    forever begin
      @(posedge olt_rx_usrclk2);
      if (m_axis_olt_tvalid && m_axis_olt_tready) begin
        expected_us_data = us_received_word_count[31:0];
        if ((us_received_burst_count >= 4) &&
            (us_received_burst_count[0] == 1'b0))
          expected_us_data = 32'h20000000 | us_received_word_count[31:0];

        // Bursts 1-3 are the original ONU1 activation traffic. Thereafter,
        // each downstream frame must be received in ONU1, ONU2 order.
        if ((us_received_word_count == 0) &&
            (us_received_burst_count >= 3)) begin
          if (((us_received_burst_count - 3) % 2) == 0) begin
            if (m_axis_olt_tdata[31:28] !== 4'h0) begin
              $error("[%0t] US OWNER: dual frame %0d first burst was not ONU1",
                     $time, ((us_received_burst_count - 3) / 2) + 1);
              us_error_count++;
            end
          end
          else if (m_axis_olt_tdata[31:28] !== 4'h2) begin
            $error("[%0t] US OWNER: dual frame %0d second burst was not ONU2",
                   $time, ((us_received_burst_count - 3) / 2) + 1);
            us_error_count++;
          end
        end

        if (m_axis_olt_tdata !== expected_us_data) begin
          $error("[%0t] US CHECKER: burst %0d word %0d expected 0x%08h, got 0x%08h",
                 $time, us_received_burst_count + 1, us_received_word_count,
                 expected_us_data, m_axis_olt_tdata);
          us_error_count++;
        end
        if (m_axis_olt_tkeep !== 4'hf) begin
          $error("[%0t] US CHECKER: invalid TKEEP 0x%h", $time, m_axis_olt_tkeep);
          us_error_count++;
        end

        us_received_word_count++;
        if (m_axis_olt_tlast) begin
          if (us_received_burst_count >= 3) begin
            dual_grant_received_count++;
            if (((us_received_burst_count - 3) % 2) == 1)
              $display("[%0t] US FRAME CHECKER: dual-grant frame %0d received ONU1 then ONU2",
                       $time, ((us_received_burst_count - 3) / 2) + 1);
          end
          us_received_burst_count++;
          $display("[%0t] US CHECKER: burst %0d checked (%0d words)",
                   $time, us_received_burst_count, us_received_word_count);
          us_received_word_count = 0;
        end
      end
    end
  end

  `ifdef DUMP_FSDB  
    initial begin
        $fsdbDumpfile("test.fsdb");
        $fsdbDumpvars("+mda")  ;
    end
  `endif  


endmodule
