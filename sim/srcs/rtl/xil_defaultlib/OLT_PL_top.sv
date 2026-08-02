//===============================================================================
// Filename        : OLT_PL_top.sv
// Author          : Che-Wei Chang
// Created On      : 2026-06-08 14:00
//
// Description     : 1. Integrates:
//                      - olt RS encoder
//                      - olt_SFC
//                      - scrambler
//                      - olt PHY encapsulator
//                      - GT wizard & BCDR
//                      - olt bit aligner
//                      - descrambler
//                   2. Downstream scramblering seed is from SFC (G.9807 C.10.1.4.1)
//                   3. Upstream descrambling seed is derived from SFC (G.9807 C.10.1.4.2)
//                   4. Handle shortened last upstream codeword (G.9807 C.10.1.3.2.2)
//                   5. Versioned Burst_Profile control (G.9807 C.11.3.3.1)
//                   6. TODO Remove the use of SOP
//
// Versions        : 1.0 - Fixed upstream scramblering seed
//                   1.1 - SFC-derived upstream burst descrambling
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
//                      delimiter info into olt bit aligner.
//===============================================================================

// `define RS

module OLT_PL_top (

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
  output              dbg_rx_up,


`ifdef FAKE_CLK
  input              fake_clk,
`endif

  // --------------------------------------------------------------------------
  // SOP from ONUs
  // --------------------------------------------------------------------------
  // input              sop_in,
  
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

  // ==========================================================================
  // BWmap Engine (AXIS32)
  // ==========================================================================

  // ==========================================================================
  // PLOAM Engine (AXIS32)
  // ==========================================================================

  // ==========================================================================
  // DS Framing ENgine (AXIS32)
  // ==========================================================================
  // olt_ds_framing_engine u_olt_ds_framing_engine(
  //   .clock(tx_usrclk2),
  //   .reset(tx_reset),

  //   // input from PS
  //   .s_axis_tvalid(s_axis_tvalid),
  //   .s_axis_tready(s_axis_tready),
  //   .s_axis_tdata(s_axis_tdata),
  //   .s_axis_tkeep(s_axis_tkeep),
  //   .s_axis_tlast(s_axis_tlast),

  //   // input from BWmap Engine

  //   // input from PLOAM Engine

  //   // output to RS enc
  //   .m_axis_tvalid(rs_enc_tvalid),
  //   .m_axis_tready(rs_enc_tready),
  //   .m_axis_tdata(rs_enc_tdata),
  //   .m_axis_tkeep(rs_enc_tkeep),
  //   .m_axis_tlast(rs_enc_tlast)
  // );

  // ==========================================================================
  // SOP Engine (AXIS32)
  // ==========================================================================
  wire ds_sop;
  wire us_sop;
  wire s_axis_sop_engine_tready;
  wire grant_size_send_tx;
  wire [84:0] grant_size_data_tx;
  wire grant_size_rcv_tx;
  wire grant_size_req_rx;
  wire [84:0] grant_size_data_rx;
  
  wire        rs_enc_tvalid;
  wire        rs_enc_tready;
  wire [31:0] rs_enc_tdata;
  wire [3:0]  rs_enc_tkeep;
  wire        rs_enc_tlast;

  (* mark_debug = "true", keep = "true" *) wire dbg_rx_up_int;
  assign dbg_rx_up = dbg_rx_up_int;

  SOP_engine u_olt_sop_engine(
    .clock(tx_usrclk2),
    .reset(tx_reset),

    .ds_sop_in(ds_sop),

    .s_axis_tvalid(s_axis_tvalid & rs_enc_tready),
    .s_axis_tready(s_axis_sop_engine_tready),
    .s_axis_tdata(s_axis_tdata),
    .s_axis_tkeep(s_axis_tkeep),
    .s_axis_tlast(s_axis_tlast),

    .us_sop_out(us_sop),

    .grant_size_out_send(grant_size_send_tx),
    .grant_size_out_data(grant_size_data_tx),
    .grant_size_out_rcv(grant_size_rcv_tx)
  );

  xpm_cdc_handshake #(
      .DEST_EXT_HSK(0),   // DECIMAL; 0=internal handshake, 1=external handshake
      .DEST_SYNC_FF(4),   // DECIMAL; range: 2-10
      .INIT_SYNC_FF(0),   // DECIMAL; 0=disable simulation init values, 1=enable simulation init values
      .SIM_ASSERT_CHK(0), // DECIMAL; 0=disable simulation messages, 1=enable simulation messages
      .SRC_SYNC_FF(4),    // DECIMAL; range: 2-10
      .WIDTH(85)           // DECIMAL; range: 1-1024
   )
   u_xpm_cdc_handshake_grant_size (
      .src_clk(tx_usrclk2),
      .dest_clk(rx_usrclk2),

      .src_in(grant_size_data_tx),     // WIDTH-bit input: Input bus that will be synchronized to the destination clock domain.
      .src_send(grant_size_send_tx),
      .src_rcv(grant_size_rcv_tx),

      .dest_out(grant_size_data_rx), // WIDTH-bit output: Input bus (src_in) synchronized to destination clock domain. This output is registered.
      .dest_req(grant_size_req_rx), // 1-bit output: Assertion of this signal indicates that new dest_out data has been received and is ready to be used or
      .dest_ack() 
   );

  // ==========================================================================
  // RS Encoder (AXIS32)
  // ==========================================================================

`ifdef RS
  olt_RS_encoder u_rs_enc(
    .clock(tx_usrclk2),
    .reset(tx_reset),

    .s_axis_tvalid(s_axis_tvalid),
    .s_axis_tready(s_axis_tready),
    .s_axis_tdata(s_axis_tdata),
    .s_axis_tkeep(s_axis_tkeep),
    .s_axis_tlast(s_axis_tlast),
    
    .m_axis_tvalid(rs_enc_tvalid),
    .m_axis_tready(rs_enc_tready & s_axis_sop_engine_tready),
    .m_axis_tdata(rs_enc_tdata),
    .m_axis_tkeep(rs_enc_tkeep),
    .m_axis_tlast(rs_enc_tlast)
  );
`else
  assign rs_enc_tvalid = s_axis_tvalid;
  assign s_axis_tready = rs_enc_tready & s_axis_sop_engine_tready;
  assign rs_enc_tdata = s_axis_tdata;
  assign rs_enc_tkeep = s_axis_tkeep;
  assign rs_enc_tlast = s_axis_tlast;
`endif 
  // ==========================================================================
  // RS Encoder (AXIS32)
  // ==========================================================================
  wire        olt_sfc_valid;
  wire [50:0] olt_sfc;

  olt_SFC u_olt_sfc (
    .clock(tx_usrclk2),
    .reset(tx_reset),

    .m_axis_tvalid(rs_enc_tvalid & s_axis_sop_engine_tready), // from RS encoder
    .s_axis_tready(rs_enc_tready), // from scrambler
    .m_axis_tlast(rs_enc_tlast), // from RS encoder

    .sfc_valid(olt_sfc_valid),   // 1-cycle pulse, aligned with s_axis_tvalid
    .sfc_out(olt_sfc) 
  );

  // ==========================================================================
  // Scambler (AXIS32)
  // ==========================================================================
  wire        scrambler_tvalid;
  wire        scrambler_tready;
  wire [31:0] scrambler_tdata;
  wire [3:0]  scrambler_tkeep;
  wire        scrambler_tlast;

  ds_scrambler32 u_scrambler(
    .clk(tx_usrclk2),
    .rst(tx_reset),

    .frame_start(olt_sfc_valid),
    .seed_in(olt_sfc),

    .s_axis_tvalid(rs_enc_tvalid & s_axis_sop_engine_tready),
    .s_axis_tready(rs_enc_tready),
    .s_axis_tdata(rs_enc_tdata),
    // .s_axis_tkeep(rs_enc_tkeep),
    .s_axis_tlast(rs_enc_tlast),
    
    .m_axis_tvalid(scrambler_tvalid),
    .m_axis_tready(scrambler_tready),
    .m_axis_tdata(scrambler_tdata),
    // .m_axis_tkeep(scrambler_tkeep),
    .m_axis_tlast(scrambler_tlast)
  );

  // ==========================================================================
  // PHY Encapsulator (AXIS32)
  // ==========================================================================
  wire        phy_encap_tvalid;
  wire        phy_encap_tready;
  wire [31:0] phy_encap_tdata;
  // wire [3:0]  phy_encap_tkeep;
  wire        phy_encap_tlast;
  olt_PHY_encap u_olt_phy_encap(
    .clock(tx_usrclk2),
    .reset(tx_reset),

    .s_axis_tvalid(scrambler_tvalid),
    .s_axis_tready(scrambler_tready),
    .s_axis_tdata(scrambler_tdata),
    // .s_axis_tkeep(4'hF),
    .s_axis_tlast(scrambler_tlast),
    
    .m_axis_tvalid(phy_encap_tvalid),
    // .m_axis_tready(phy_encap_tready),
    .m_axis_tready(1),
    .m_axis_tdata(phy_encap_tdata),
    // .m_axis_tkeep(phy_encap_tkeep),
    .m_axis_tlast(phy_encap_tlast),

    .ds_sop_out(ds_sop)
  );

  // ==========================================================================
  // GTH
  // ==========================================================================
  wire [31:0] userdata_rx;
  wire rx_data_good;
  gtwizard_ultrascale_0_olt_top u_gtwizard_ultrascale_0_olt_top (
`ifdef FAKE_CLK
    .fake_clk (fake_clk),
`endif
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
    .rx_reset_out(rx_reset),
    .userdata_rx_out(userdata_rx),
    .rx_data_good(rx_data_good),
    .dbg_rx_up(dbg_rx_up_int),
    .sop_in(us_sop)
  );
  
  // ==========================================================================
  // Bit Aligner
  // ==========================================================================
  wire        aligned_valid;
  wire [31:0] aligned_data;
  wire        aligned_last;
  wire        locked;
  olt_bit_aligner u_olt_bit_aligner (
    .clk(rx_usrclk2),
    .rst(rx_reset),
    .grant_size_in_valid(grant_size_req_rx),
    .grant_size_in(grant_size_data_rx[15:0]),
    .fec_enable_in(grant_size_data_rx[16]),
    .delimiter_length_in(grant_size_data_rx[20:17]),
    .delimiter_in(grant_size_data_rx[84:21]),
    .rxdata_in(userdata_rx),
    .aligned_data(aligned_data),
    .aligned_valid(aligned_valid),
    .aligned_last(aligned_last),
    .locked(locked)
  );
  
  assign rx_data_good = 1;
  
  reg rx_sop_state;
  wire rx_sop;
  always_ff @(posedge rx_usrclk2) begin
    if(rx_reset) rx_sop_state <= 0;
    else begin
      case (rx_sop_state)
        0: if(aligned_valid) rx_sop_state <= 1;
        1: if(aligned_valid && aligned_last) rx_sop_state <= 0;
      endcase
    end
  end
  assign rx_sop = (rx_sop_state==0) && aligned_valid;

  // // ==========================================================================
  // // PHY Decapsulator (AXIS32)
  // // ==========================================================================
  // wire        phy_decap_tvalid;
  // wire        phy_decap_tready;
  // wire [31:0] phy_decap_tdata;
  // // wire [3:0]  phy_decap_tkeep;
  // wire        phy_decap_tlast;
  // wire        phy_decap_sfc_valid;
  // wire [50:0] phy_decap_sfc_out;
  // onu_PHY_decap u_onu_phy_decap(
  //   .clock(rx_usrclk2),
  //   .reset(rx_reset),// || ~rx_data_good),
  //   // .clock(clock),
  //   // .reset(reset),

  //   .s_axis_tvalid(aligned_valid),
  //   .s_axis_tready(),
  //   .s_axis_tdata(aligned_data),
  //   .s_axis_tkeep(4'hf),
  //   .s_axis_tlast(1'b0),
  //   // .s_axis_tvalid(phy_encap_tvalid),
  //   // .s_axis_tready(phy_encap_tready),
  //   // .s_axis_tdata(phy_encap_tdata),
  //   // .s_axis_tkeep(4'hf),
  //   // .s_axis_tlast(1'b0),
    
  //   .m_axis_tvalid(phy_decap_tvalid),
  //   .m_axis_tready(phy_decap_tready),
  //   .m_axis_tdata(phy_decap_tdata),
  //   // .m_axis_tkeep(phy_decap_tkeep),
  //   .m_axis_tlast(phy_decap_tlast),
    
  //   .sfc_valid(phy_decap_sfc_valid),
  //   .sfc_out(phy_decap_sfc_out)
  // );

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

    .frame_start(rx_sop),
    .seed_in(olt_sfc),

    .s_axis_tvalid(aligned_valid),
    .s_axis_tready(),
    .s_axis_tdata(aligned_data),
    // .s_axis_tkeep(scrambler_tkeep),
    .s_axis_tlast(aligned_last),
    
    .m_axis_tvalid(descrambler_tvalid),
    .m_axis_tready(descrambler_tready),
    .m_axis_tdata(descrambler_tdata),
    // .m_axis_tkeep(descrambler_tkeep),
    .m_axis_tlast(descrambler_tlast)
  );

  // ==========================================================================
  // Upstream RS receive framing (AXIS32)
  // ==========================================================================
  wire        rs_dec_tvalid;
  wire        rs_dec_tready;
  wire [31:0] rs_dec_tdata;
  wire        rs_dec_tlast;

  xgspon_rs_decoder32 u_upstream_rs_decoder (
    .clk(rx_usrclk2),
    .rst(rx_reset),
    .fec_enable(grant_size_data_rx[16]),
    .grant_size(grant_size_data_rx[15:0]),
    .s_axis_tvalid(descrambler_tvalid),
    .s_axis_tready(descrambler_tready),
    .s_axis_tdata(descrambler_tdata),
    .s_axis_tlast(descrambler_tlast),
    .m_axis_tvalid(rs_dec_tvalid),
    .m_axis_tready(m_axis_tready),
    .m_axis_tdata(rs_dec_tdata),
    .m_axis_tlast(rs_dec_tlast)
  );

  assign m_axis_tvalid = rs_dec_tvalid;
  assign m_axis_tdata = rs_dec_tdata;
  assign m_axis_tkeep = {4{m_axis_tvalid}};
  assign m_axis_tlast = rs_dec_tlast;

endmodule
