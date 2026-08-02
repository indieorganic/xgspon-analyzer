//===============================================================================
// Filename        : ONU_PL_top.sv
// Author          : Che-Wei Chang
// Created On      : 2026-06-08 14:00
//
// Description     : 1. Integrates:
//                      - scrambler
//                      - onu PHY encapsulator
//                      - GT wizard
//                      - onu bit aligner
//                      - onu PHY decapsulator
//                      - descrambler
//                      - onu RS decoder
//                      - onu xgem filter
//                   2. Remove the use of SOP
//                   3. Send upstream burst according to BWmap
//                   4. Downstream scramblering seed is from SFC (G.9807 C.10.1.4.1)
//                   5. Upstream scrambling seed is derived from SFC (G.9807 C.10.1.4.2)
//                   6. RS shortened last codeword for upstream (G.9807 C.10.1.3.2.2)
//                   7. Versioned Burst_Profile control (G.9807 C.11.3.3.1)
//
// Versions        : 1.0 - Fixed upstream scramblering seed
//                   1.1 - Completed downstream scrambling seed mechanism
//                   1.2 - BWmap-based upstream burst. Send BWmap and PLOAM to PS for SW debugging
//                   1.3 - Burst-time upstream scrambling with SFC preload
// 
// More Info       : 1. BCDR quick lock module requires sop input to work
//                      properly, see XAPP1252 for more info.
//                   2. In "operating state", OLT should know the exact time 
//                      upstream burst is arriving, and thus it can generate 
//                      sop for BCDR by itself. However, in "serial number
//                      acquisition" and "ranging" state, there should be a quiet
//                      window that the OLT have no idea when the upstream burst
//                      is arriving. See G.9807 C.12 and C.13 for more info.
//                   3. Upstream FEC should be able to turn on and off controlled
//                      by Burst_Profile PLOAM.
//                   4. Should extract downstream Burst_Profile PLOAM and feed
//                      preamble and delimiter info into onu PHY encap.
//                   5. ONU respond time must be 34-36 us. ONU should RS decode, 
//                      descramble, extract BWmap, select and send the requested 
//                      Alloc-ID payload within 36 us. The whole MAC including 
//                      T-CONT queues should be implemented in PL.
//===============================================================================

// `define RS // should also uncomment define RS in onu_PHY_encap and onu_bit_aligner

module ONU_PL_top #(
  parameter logic [31:0] ONU_VENDOR_ID = 32'h12345678,
  parameter logic [31:0] ONU_VSSN      = 32'h12345678,
  parameter logic [15:0] ONU_XGEM_PORT_ID = 16'h1001
) (

  // --------------------------------------------------------------------------
  // GT wizard clock/reset from PS
  // --------------------------------------------------------------------------
  input              gtwiz_clk,
  input              gtwiz_reset,
  input              mgtrefclk0_x0y1_p,
  input              mgtrefclk0_x0y1_n,
  input              ch0_gthrxn,
  input              ch0_gthrxp,
  output             ch0_gthtxn,
  output             ch0_gthtxp,
  
  // --------------------------------------------------------------------------
  // GT wizard user clock/reset to PS
  // --------------------------------------------------------------------------
  output             tx_usrclk2,
  output             tx_reset,
  output             rx_usrclk2,
  output             rx_reset,
  
  // --------------------------------------------------------------------------
  // SOP to OLT
  // --------------------------------------------------------------------------
  // output             sop_out,

  // --------------------------------------------------------------------------
  // FS frame AXI-Stream slave from PS
  // --------------------------------------------------------------------------
  input              s_axis_tvalid,
  output             s_axis_tready,
  input      [31:0]  s_axis_tdata,
  input      [3:0]   s_axis_tkeep,
  input              s_axis_tlast,

  // --------------------------------------------------------------------------
  // FS Frame AXI4-Stream 32b write master to PS HP/HPC
  // --------------------------------------------------------------------------
  output             m_axis_tvalid,
  input              m_axis_tready,
  output     [31:0]  m_axis_tdata,
  output     [3:0]   m_axis_tkeep,
  output             m_axis_tlast
);

  wire [50:0] phy_decap_sfc_out;
  (* ASYNC_REG = "TRUE" *) logic [50:0] upstream_seed_sync1;
  (* ASYNC_REG = "TRUE" *) logic [50:0] upstream_seed_sync2;
  wire rx_data_good;
  logic downstream_profile_learned_rx;
  (* ASYNC_REG = "TRUE" *) logic downstream_sync_tx1;
  (* ASYNC_REG = "TRUE" *) logic downstream_sync_tx2;
  (* ASYNC_REG = "TRUE" *) logic profile_learned_tx1;
  (* ASYNC_REG = "TRUE" *) logic profile_learned_tx2;
  wire [2:0] activation_state;
  wire [9:0] activation_onu_id;
  wire activation_serial_number_request;
  wire activation_registration_request;
  wire activation_quiet_window;
  wire activation_operational;
  wire activation_upstream_allowed;

  // ==========================================================================
  // RS Encoder (AXIS32)
  // ==========================================================================
  // wire        rs_enc_tvalid;
  // wire        rs_enc_tready;
  // wire [31:0] rs_enc_tdata;
  // wire [3:0]  rs_enc_tkeep;
  // wire        rs_enc_tlast;

  // olt_RS_encoder u_rs_enc(
  //   .clock(tx_usrclk2),
  //   .reset(tx_reset),

  //   .s_axis_tvalid(s_axis_tvalid),
  //   .s_axis_tready(s_axis_tready),
  //   .s_axis_tdata(s_axis_tdata),
  //   .s_axis_tkeep(s_axis_tkeep),
  //   .s_axis_tlast(s_axis_tlast),
    
  //   .m_axis_tvalid(rs_enc_tvalid),
  //   .m_axis_tready(rs_enc_tready),
  //   .m_axis_tdata(rs_enc_tdata),
  //   .m_axis_tkeep(rs_enc_tkeep),
  //   .m_axis_tlast(rs_enc_tlast)
  // );
  
  // ==========================================================================
  // ONU T-CONT Manager (AXIS32)
  // ==========================================================================
  // onu_tcont_manager u_onu_tcont_manager(
  //   .clock(tx_usrclk2),
  //   .reset(tx_reset),

  //   // from bwmap engine

  //   .s_axis_tvalid(s_axis_tvalid),
  //   .s_axis_tready(s_axis_tready),
  //   .s_axis_tdata(s_axis_tdata),
  //   // .s_axis_tkeep(rs_enc_tkeep),
  //   .s_axis_tlast(s_axis_tlast),
    
  //   .m_axis_tvalid(m_axis_tvalid),
  //   .m_axis_tready(m_axis_tready),
  //   .m_axis_tdata(m_axis_tdata),
  //   // .s_axis_tkeep(rs_enc_tkeep),
  //   .m_axis_tlast(m_axis_tlast)

  // );


  // // ==========================================================================
  // // Scambler (AXIS32)
  // onu_tcont_engine u_onu_tcont_engine(
  //   .clock(),
  //   .reset(),

  // );

  // onu_framing_engine u_onu_framing_engine(); // Add FS header / AO / FS tailer

  // ==========================================================================
  // Alloc-ID Manager
  // ==========================================================================
  wire        tx_ds_alloc_id_tvalid;
  wire        tx_ds_alloc_id_tready;
  wire [15:0] tx_ds_alloc_id_tdata; // { type(assign/deallocate/deactivate ONU), alloc-id }
  wire        tx_ds_bwmap_tvalid;
  wire        tx_ds_bwmap_tready;
  wire [63:0] tx_ds_bwmap_tdata;
  wire        tx_ds_filtered_bwmap_tvalid;
  wire        tx_ds_filtered_bwmap_tready;
  wire [63:0] tx_ds_filtered_bwmap_tdata;
  wire        phy_bwmap_tready;
  wire [13:0] decoded_alloc_id;
  wire decoded_dbru, decoded_ploamu;
  wire [15:0] decoded_start_time, decoded_grant_size;
  wire decoded_fwi;
  wire [1:0] decoded_burst_profile;
  wire decoded_discovery, decoded_ranging, decoded_normal;
  wire decoded_allocation_valid;
  wire [17:0] decoded_payload_words;
  wire provisioned_allocation =
      tx_ds_filtered_bwmap_tvalid &&
      (tx_ds_filtered_bwmap_tdata == tx_ds_bwmap_tdata);

  xgspon_bwmap_allocation u_bwmap_allocation_decoder (
    .allocation(tx_ds_bwmap_tdata),
    .activation_state(activation_state),
    .onu_id(activation_onu_id),
    .provisioned_alloc_id(provisioned_allocation),
    .alloc_id(decoded_alloc_id),
    .dbru(decoded_dbru),
    .ploamu(decoded_ploamu),
    .start_time(decoded_start_time),
    .grant_size(decoded_grant_size),
    .fwi(decoded_fwi),
    .burst_profile(decoded_burst_profile),
    .discovery(decoded_discovery),
    .ranging(decoded_ranging),
    .normal(decoded_normal),
    .allocation_valid(decoded_allocation_valid),
    .payload_words(decoded_payload_words)
  );

  wire        activation_sn_grant =
      tx_ds_bwmap_tvalid && decoded_allocation_valid && decoded_discovery;
  wire        activation_ranging_grant =
      tx_ds_bwmap_tvalid && decoded_allocation_valid && decoded_ranging;
  wire        activation_bwmap_valid =
      activation_serial_number_request ||
      activation_registration_request;
  wire [63:0] selected_bwmap_data =
      activation_operational ? tx_ds_filtered_bwmap_tdata :
                               tx_ds_bwmap_tdata;
  wire selected_bwmap_valid =
      activation_operational ? tx_ds_filtered_bwmap_tvalid :
                               (activation_bwmap_valid &&
                                decoded_allocation_valid);

  onu_alloc_id_manager u_onu_alloc_id_manager( // maintain Alloc-IDs
    .clock(tx_usrclk2),
    .reset(tx_reset),

    // from PLOAM Engine
    .s_axis_alloc_id_tvalid(tx_ds_alloc_id_tvalid),
    .s_axis_alloc_id_tready(tx_ds_alloc_id_tready), 
    .s_axis_alloc_id_tdata(tx_ds_alloc_id_tdata), 

    // from BWmap Engine
    .s_axis_bwmap_tvalid(tx_ds_bwmap_tvalid),
    .s_axis_bwmap_tready(tx_ds_bwmap_tready),
    .s_axis_bwmap_tdata(tx_ds_bwmap_tdata),

    // to T-CONT Engine
    .m_axis_bwmap_tvalid(tx_ds_filtered_bwmap_tvalid),
    .m_axis_bwmap_tready(tx_ds_filtered_bwmap_tready),
    .m_axis_bwmap_tdata(tx_ds_filtered_bwmap_tdata)
    // to PHY Encap
  );

  // In O2/O4 an activation grant is consumed directly from the decoded
  // BWmap. In O5 only grants admitted by the provisioned Alloc-ID table pass.
  assign tx_ds_filtered_bwmap_tready =
      activation_operational ? phy_bwmap_tready :
      (((activation_state == 3'd3) && activation_ranging_grant) ?
       phy_bwmap_tready : 1'b1);

  // ==========================================================================
  // PHY Encapsulator (AXIS32)
  // ==========================================================================
  wire        phy_encap_tvalid;
  wire        phy_encap_tready;
  wire [31:0] phy_encap_tdata;
  // wire [3:0]  phy_encap_tkeep;
  wire        phy_encap_tlast;
  wire        tx_ds_eqd_tvalid;
  wire        tx_ds_eqd_tready;
  wire [31:0] tx_ds_eqd_tdata;
  wire [1:0]  tx_ds_eqd_tuser;
  wire        tx_burst_profile_tvalid;
  wire        tx_burst_profile_tready;
  wire [151:0] tx_burst_profile_tdata;
  wire        ds_sop_tx, ds_sop_rx;
  onu_PHY_encap u_onu_phy_encap(
    .clock(tx_usrclk2),
    .reset(tx_reset),
    .upstream_scrambler_seed(upstream_seed_sync2),
    .s_axis_burst_profile_tvalid(tx_burst_profile_tvalid),
    .s_axis_burst_profile_tready(tx_burst_profile_tready),
    .s_axis_burst_profile_tdata(tx_burst_profile_tdata),

    .s_axis_tvalid(s_axis_tvalid),
    .s_axis_tready(s_axis_tready),
    .s_axis_tdata(s_axis_tdata),
    .s_axis_tkeep(s_axis_tkeep),
    .s_axis_tlast(s_axis_tlast),
    
    // DS BWmap input
    .s_axis_bwmap_tvalid(selected_bwmap_valid),
    .s_axis_bwmap_tready(phy_bwmap_tready),
    // Preserve every BWmap attribute through the scheduler.
    .s_axis_bwmap_tdata(selected_bwmap_data),
    
    // DS EqD input
    .s_axis_eqd_tvalid(tx_ds_eqd_tvalid),
    .s_axis_eqd_tready(tx_ds_eqd_tready),
    .s_axis_eqd_tdata(tx_ds_eqd_tdata),
    .s_axis_eqd_tuser(tx_ds_eqd_tuser),

    .m_axis_tvalid(phy_encap_tvalid),
    // .m_axis_tready(phy_encap_tready),
    .m_axis_tready(1),
    .m_axis_tdata(phy_encap_tdata),
    // .m_axis_tkeep(phy_encap_tkeep),
    .m_axis_tlast(phy_encap_tlast),
    
    .ds_sop_in(ds_sop_tx)
    // .us_sop_out(sop_out)
  );

  xpm_cdc_pulse #(
      .DEST_SYNC_FF(4),   // DECIMAL; range: 2-10
      .INIT_SYNC_FF(0),   // DECIMAL; 0=disable simulation init values, 1=enable simulation init values
      .REG_OUTPUT(0),     // DECIMAL; 0=disable registered output, 1=enable registered output
      .RST_USED(1),       // DECIMAL; 0=no reset, 1=implement reset
      .SIM_ASSERT_CHK(0)  // DECIMAL; 0=disable simulation messages, 1=enable simulation messages
   )
   u_xpm_cdc_pulse_sop (
      .dest_pulse(ds_sop_tx), // 1-bit output: Outputs a pulse the size of one dest_clk period when a pulse transfer is correctly initiated on
                               // src_pulse input. This output is combinatorial unless REG_OUTPUT is set to 1.

      .dest_clk(tx_usrclk2),     // 1-bit input: Destination clock.
      .dest_rst(tx_reset),     // 1-bit input: optional; required when RST_USED = 1
      .src_clk(rx_usrclk2),       // 1-bit input: Source clock.
      .src_pulse(ds_sop_rx),   // 1-bit input: Rising edge of this signal initiates a pulse transfer to the destination clock domain. The minimum gap
                               // between each pulse transfer must be at the minimum 2*(larger(src_clk period, dest_clk period)). This is measured
                               // between the falling edge of a src_pulse to the rising edge of the next src_pulse. This minimum gap will guarantee
                               // that each rising edge of src_pulse will generate a pulse the size of one dest_clk period in the destination clock
                               // domain. When RST_USED = 1, pulse transfers will not be guaranteed while src_rst and/or dest_rst are asserted.

      .src_rst(rx_reset)        // 1-bit input: optional; required when RST_USED = 1
   );
// inputs: 
//    FS frame from scrambler
//    SFC, BWmap, burst profile from filter
// outputs:
//    phy frame to GTH
//    sop to OLT

  // onu_us_scheduler u_onu_us_scheduler(
  // );

  // ==========================================================================
  // GTH
  // ==========================================================================
  wire [31:0] userdata_rx;
  wire rx_reset_gt;
  gtwizard_ultrascale_0_onu_top u_gtwizard_ultrascale_0_onu_top (
    .mgtrefclk0_x0y1_p (mgtrefclk0_x0y1_p),
    .mgtrefclk0_x0y1_n (mgtrefclk0_x0y1_n),
    .ch0_gthrxn_in (ch0_gthrxn),
    .ch0_gthrxp_in (ch0_gthrxp),
    .ch0_gthtxn_out (ch0_gthtxn),
    .ch0_gthtxp_out (ch0_gthtxp),
    .hb_gtwiz_reset_clk_freerun_in (gtwiz_clk),
    .hb_gtwiz_reset_all_in (gtwiz_reset),
    .tx_usrclk2_out(tx_usrclk2),
    .tx_reset_out(tx_reset),
    .userdata_tx_in(phy_encap_tdata),
    .rx_usrclk2_out(rx_usrclk2),
    .rx_reset_out(rx_reset_gt),
    .userdata_rx_out(userdata_rx),
    .rx_data_good(rx_data_good)
  );

  assign rx_reset = rx_reset_gt || ~rx_data_good;
  
  // ==========================================================================
  // Bit Aligner
  // ==========================================================================
  wire        aligned_valid;
  wire [31:0] aligned_data;
  onu_bit_aligner u_onu_bit_aligner (
    .clk(rx_usrclk2),
    .rst(rx_reset_gt),
    .rxdata_in(userdata_rx),
    .aligned_data(aligned_data),
    .aligned_valid(aligned_valid),
    .locked(rx_data_good),
    .ds_sop_out(ds_sop_rx)
  );

  // ==========================================================================
  // PHY Decapsulator (AXIS32)
  // ==========================================================================
  wire        phy_decap_tvalid;
  wire        phy_decap_tready;
  wire [31:0] phy_decap_tdata;
  // wire [3:0]  phy_decap_tkeep;
  wire        phy_decap_tlast;
  wire        phy_decap_sfc_valid;
  wire        phy_decap_oc_valid;
  wire [50:0] phy_decap_oc_body;
  wire        phy_decap_oc_hec_valid;
  wire        phy_decap_oc_hec_corrected;
  wire        phy_decap_oc_hec_uncorrectable;

  always_ff @(posedge tx_usrclk2) begin
    if (tx_reset) begin
      upstream_seed_sync1 <= 51'd0;
      upstream_seed_sync2 <= 51'd0;
    end
    else begin
      upstream_seed_sync1 <= phy_decap_sfc_out;
      upstream_seed_sync2 <= upstream_seed_sync1;
    end
  end
  onu_PHY_decap u_onu_phy_decap(
    .clock(rx_usrclk2),
    .reset(rx_reset),

    .s_axis_tvalid(aligned_valid),
    .s_axis_tready(),
    .s_axis_tdata(aligned_data),
    .s_axis_tkeep(4'hf),
    .s_axis_tlast(1'b0),
    
    .m_axis_tvalid(phy_decap_tvalid),
    .m_axis_tready(phy_decap_tready),
    .m_axis_tdata(phy_decap_tdata),
    // .m_axis_tkeep(phy_decap_tkeep),
    .m_axis_tlast(phy_decap_tlast),
    
    .sfc_valid(phy_decap_sfc_valid),
    .sfc_out(phy_decap_sfc_out),
    .oc_valid(phy_decap_oc_valid),
    .oc_body(phy_decap_oc_body),
    .oc_hec_valid(phy_decap_oc_hec_valid),
    .oc_hec_corrected(phy_decap_oc_hec_corrected),
    .oc_hec_uncorrectable(phy_decap_oc_hec_uncorrectable)
  );

  // ==========================================================================
  // De-scambler (AXIS32)
  // ==========================================================================
  wire        descrambler_tvalid;
  wire        descrambler_tready;
  wire [31:0] descrambler_tdata;
  wire [3:0]  descrambler_tkeep;
  wire        descrambler_tlast;

  ds_descrambler32 u_descrambler(
    .clk(rx_usrclk2),
    .rst(rx_reset),

    .frame_start(phy_decap_sfc_valid),
    .seed_in(phy_decap_sfc_out),

    .s_axis_tvalid(phy_decap_tvalid),
    .s_axis_tready(phy_decap_tready),
    .s_axis_tdata(phy_decap_tdata),
    // .s_axis_tkeep(scrambler_tkeep),
    .s_axis_tlast(phy_decap_tlast),
    
    .m_axis_tvalid(descrambler_tvalid),
    .m_axis_tready(descrambler_tready),
    .m_axis_tdata(descrambler_tdata),
    // .m_axis_tkeep(descrambler_tkeep),
    .m_axis_tlast(descrambler_tlast)
  );

  // ==========================================================================
  // RS Decoder (AXIS32)
  // ==========================================================================
  wire        rs_dec_tvalid;
  wire        rs_dec_tready;
  wire framing_engine_2_rs_dec_tready;
  wire xgem_2_rs_dec_tready;
  wire [31:0] rs_dec_tdata;
  wire [3:0]  rs_dec_tkeep;
  wire        rs_dec_tlast;

  assign rs_dec_tready = framing_engine_2_rs_dec_tready & xgem_2_rs_dec_tready;
`ifdef RS
  onu_RS_decoder u_rs_dec(
    .clock(rx_usrclk2),
    .reset(rx_reset),

    .s_axis_tvalid(descrambler_tvalid),
    .s_axis_tready(descrambler_tready),
    .s_axis_tdata(descrambler_tdata),
    .s_axis_tkeep(4'hF),
    .s_axis_tlast(descrambler_tlast),
    
    .m_axis_tvalid(rs_dec_tvalid),
    .m_axis_tready(rs_dec_tready),
    .m_axis_tdata(rs_dec_tdata),
    .m_axis_tkeep(rs_dec_tkeep),
    .m_axis_tlast(rs_dec_tlast)
  );
`else
  assign rs_dec_tvalid = descrambler_tvalid;
  assign descrambler_tready = rs_dec_tready;
  assign rs_dec_tdata = descrambler_tdata;
  assign rs_dec_tkeep = 4'hF;
  assign rs_dec_tlast = descrambler_tlast;
`endif 
  // ==========================================================================
  // DS Framing Engine (AXIS32)
  // ==========================================================================
  wire        ds_bwmap_tvalid;
  wire        ds_bwmap_tready;
  wire [31:0] ds_bwmap_tdata;
  wire        ds_bwmap_tlast;
  wire        ds_ploam_tvalid;
  wire        ds_ploam_tready;
  wire [31:0] ds_ploam_tdata;
  wire        ds_ploam_tlast;
  wire        ds_xgem_tvalid;
  wire        ds_xgem_tready;
  wire [31:0] ds_xgem_tdata;
  wire [3:0]  ds_xgem_tkeep;
  wire        ds_xgem_tlast;
  wire        hlend_hec_corrected;
  wire        hlend_hec_uncorrectable;
  onu_ds_framing_engine u_onu_ds_framing_engine(
    .clock(rx_usrclk2),
    .reset(rx_reset),

    .s_axis_tvalid(rs_dec_tvalid),
    // .s_axis_tready(rs_dec_tready),
    .s_axis_tready(framing_engine_2_rs_dec_tready),
    .s_axis_tdata(rs_dec_tdata),
    .s_axis_tkeep(rs_dec_tkeep),
    .s_axis_tlast(rs_dec_tlast),

    .m_axis_bwmap_tvalid(ds_bwmap_tvalid),
    .m_axis_bwmap_tready(ds_bwmap_tready),
    .m_axis_bwmap_tdata(ds_bwmap_tdata),
    .m_axis_bwmap_tlast(ds_bwmap_tlast),

    .m_axis_ploam_tvalid(ds_ploam_tvalid),
    .m_axis_ploam_tready(ds_ploam_tready),
    .m_axis_ploam_tdata(ds_ploam_tdata),
    .m_axis_ploam_tlast(ds_ploam_tlast),

    .m_axis_xgem_tvalid(ds_xgem_tvalid),
    .m_axis_xgem_tready(ds_xgem_tready),
    .m_axis_xgem_tdata(ds_xgem_tdata),
    .m_axis_xgem_tkeep(ds_xgem_tkeep),
    .m_axis_xgem_tlast(ds_xgem_tlast),
    .hlend_hec_corrected(hlend_hec_corrected),
    .hlend_hec_uncorrectable(hlend_hec_uncorrectable)
  );
  wire xgem_client_tvalid;
  wire xgem_client_tready = 1'b1;
  wire [31:0] xgem_client_tdata;
  wire [3:0] xgem_client_tkeep;
  wire xgem_client_tlast;
  wire xgem_client_accepted;
  wire xgem_client_rejected;
  wire xgem_client_malformed;
  wire xgem_hec_corrected;
  wire xgem_hec_uncorrectable;
  wire xgem_packet_fifo_valid;
  wire xgem_packet_fifo_ready;
  wire [36:0] xgem_packet_fifo_data;

  simple_fifo #(
    .WIDTH(37),
    .DEPTH(64)
  ) u_xgem_packet_fifo (
    .clock(rx_usrclk2),
    .reset(rx_reset),
    .wvalid(ds_xgem_tvalid),
    .wready(ds_xgem_tready),
    .wdata({ds_xgem_tdata, ds_xgem_tkeep, ds_xgem_tlast}),
    .rvalid(xgem_packet_fifo_valid),
    .rready(xgem_packet_fifo_ready),
    .rdata(xgem_packet_fifo_data)
  );

  onu_xgem_port_filter #(
    .DEFAULT_PORT_VALID(1'b1),
    .DEFAULT_PORT_ID(ONU_XGEM_PORT_ID)
  ) u_onu_xgem_port_filter (
    .clock(rx_usrclk2),
    .reset(rx_reset),
    .provision_valid(1'b0),
    .provision_add(1'b0),
    .provision_port_id(16'd0),
    .s_axis_tvalid(xgem_packet_fifo_valid),
    .s_axis_tready(xgem_packet_fifo_ready),
    .s_axis_tdata(xgem_packet_fifo_data[36:5]),
    .s_axis_tkeep(xgem_packet_fifo_data[4:1]),
    .s_axis_tlast(xgem_packet_fifo_data[0]),
    .m_axis_tvalid(xgem_client_tvalid),
    .m_axis_tready(xgem_client_tready),
    .m_axis_tdata(xgem_client_tdata),
    .m_axis_tkeep(xgem_client_tkeep),
    .m_axis_tlast(xgem_client_tlast),
    .accepted(xgem_client_accepted),
    .rejected(xgem_client_rejected),
    .malformed(xgem_client_malformed),
    .hec_corrected(xgem_hec_corrected),
    .hec_uncorrectable(xgem_hec_uncorrectable)
  );

  // ==========================================================================
  // BWmap Engine (AXIS32)
  // ==========================================================================

  wire bwmap_hec_corrected;
  wire bwmap_hec_uncorrectable;
  onu_bwmap_engine u_onu_bwmap_engine(
    .s_clock(rx_usrclk2),
    .s_reset(rx_reset),

    .m_clock(tx_usrclk2),
    .m_reset(tx_reset),

    .s_axis_tvalid(ds_bwmap_tvalid),
    .s_axis_tready(ds_bwmap_tready),
    .s_axis_tdata(ds_bwmap_tdata), // 32-bit

    // to ONU PHY encap
    .m_axis_tvalid(tx_ds_bwmap_tvalid),
    .m_axis_tready(tx_ds_bwmap_tready),
    .m_axis_tdata(tx_ds_bwmap_tdata), // 64-bit
    .hec_corrected(bwmap_hec_corrected),
    .hec_uncorrectable(bwmap_hec_uncorrectable)
  
  );

  // ==========================================================================
  // PLOAM Engine (AXIS32)
  // ==========================================================================

  onu_ploam_engine #(
    .VENDOR_ID(ONU_VENDOR_ID),
    .VSSN(ONU_VSSN)
  ) u_onu_ploam_engine(
    .s_clock(rx_usrclk2),
    .s_reset(rx_reset),

    .m_clock(tx_usrclk2),
    .m_reset(tx_reset),

    .s_axis_tvalid(ds_ploam_tvalid),
    .s_axis_tready(ds_ploam_tready),
    .s_axis_tdata(ds_ploam_tdata),
    .s_axis_tlast(ds_ploam_tlast),

    // to us PHY encap
    // 
      //  to Alloc-ID Manager
      //  - Assign_ONU-ID
      //  - Deactivate_ONU-ID
      //  - Assign_Alloc-ID
    .m_axis_alloc_id_tvalid(tx_ds_alloc_id_tvalid),
    .m_axis_alloc_id_tready(tx_ds_alloc_id_tready),
    .m_axis_alloc_id_tdata(tx_ds_alloc_id_tdata),

    .m_axis_eqd_tvalid(tx_ds_eqd_tvalid),
    .m_axis_eqd_tready(tx_ds_eqd_tready),
    .m_axis_eqd_tdata(tx_ds_eqd_tdata),
    .m_axis_eqd_tuser(tx_ds_eqd_tuser),

    .m_axis_burst_profile_tvalid(tx_burst_profile_tvalid),
    .m_axis_burst_profile_tready(tx_burst_profile_tready),
    .m_axis_burst_profile_tdata(tx_burst_profile_tdata)
  );

  // ==========================================================================
  // Activation controller
  // ==========================================================================
  // A valid PSBd OC completes downstream profile learning. Keep this as a
  // level so it remains visible after crossing into the upstream MAC clock.
  always_ff @(posedge rx_usrclk2) begin
    if (rx_reset)
      downstream_profile_learned_rx <= 1'b0;
    else if (phy_decap_oc_valid && phy_decap_oc_hec_valid)
      downstream_profile_learned_rx <= 1'b1;
  end

  always_ff @(posedge tx_usrclk2) begin
    if (tx_reset) begin
      downstream_sync_tx1 <= 1'b0;
      downstream_sync_tx2 <= 1'b0;
      profile_learned_tx1 <= 1'b0;
      profile_learned_tx2 <= 1'b0;
    end
    else begin
      downstream_sync_tx1 <= rx_data_good;
      downstream_sync_tx2 <= downstream_sync_tx1;
      profile_learned_tx1 <= downstream_profile_learned_rx;
      profile_learned_tx2 <= profile_learned_tx1;
    end
  end

  onu_activation_fsm u_onu_activation_fsm (
    .clk(tx_usrclk2),
    .reset(tx_reset),
    .dsync(downstream_sync_tx2),
    .profile_learned(profile_learned_tx2),
    .sn_grant(activation_sn_grant),
    .assign_onu_id(tx_ds_alloc_id_tvalid &&
                   tx_ds_alloc_id_tready &&
                   (tx_ds_alloc_id_tdata[15:14] == 2'b00)),
    .assigned_onu_id(tx_ds_alloc_id_tdata[9:0]),
    .ranging_grant(activation_ranging_grant),
    .ranging_time_absolute(tx_ds_eqd_tvalid &&
                           tx_ds_eqd_tready &&
                           tx_ds_eqd_tuser[0]),
    .to1_expired(1'b0),
    .lods(!downstream_sync_tx2),
    .to2_expired(1'b0),
    .deactivate(tx_ds_alloc_id_tvalid &&
                tx_ds_alloc_id_tready &&
                (tx_ds_alloc_id_tdata[15:14] == 2'b11)),
    .disable_serial_number(1'b0),
    .enable_serial_number(1'b0),
    .activation_state(activation_state),
    .onu_id(activation_onu_id),
    .serial_number_request(activation_serial_number_request),
    .registration_request(activation_registration_request),
    .quiet_window(activation_quiet_window),
    .operational(activation_operational),
    .upstream_allowed(activation_upstream_allowed)
  );

  // ==========================================================================
  // ONU Filter (AXIS32)
  // ==========================================================================
  wire        filter_tvalid;
  wire        filter_tready;
  wire [31:0] filter_tdata;
  wire [3:0]  filter_tkeep;
  wire        filter_tlast;

  onu_xgem_filter u_xgem_filter(
    .clock(rx_usrclk2),
    .reset(rx_reset),

    .s_axis_tvalid(rs_dec_tvalid & framing_engine_2_rs_dec_tready),
    .s_axis_tready(xgem_2_rs_dec_tready),
    // .s_axis_tready(rs_dec_tready),
    .s_axis_tdata(rs_dec_tdata),
    .s_axis_tkeep(rs_dec_tkeep),
    .s_axis_tlast(rs_dec_tlast),
    
    .m_axis_tvalid(filter_tvalid),
    .m_axis_tready(filter_tready),
    .m_axis_tdata(filter_tdata),
    .m_axis_tkeep(filter_tkeep),
    .m_axis_tlast(filter_tlast)
  );
  
  assign m_axis_tvalid = filter_tvalid;
  assign filter_tready = m_axis_tready;
  assign m_axis_tdata = filter_tdata;
  assign m_axis_tkeep = filter_tkeep;
  assign m_axis_tlast = filter_tlast;

  // assign m_axis_tvalid = ds_xgem_tvalid;
  // assign ds_xgem_tready = m_axis_tready;
  // assign m_axis_tdata = ds_xgem_tdata;
  // assign m_axis_tkeep = ds_xgem_tkeep;
  // assign m_axis_tlast = ds_xgem_tlast;


endmodule
