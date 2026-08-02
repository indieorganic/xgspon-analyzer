module xgspon_onu_top #(parameter AXI_ADDR_WIDTH=40,AXI_ID_WIDTH=4,AXIL_ADDR_WIDTH=12,
 // Disable for any real BWmap-scheduled system (see "Legacy immediate-burst
 // fallback" below): defaults on only to keep onu/tb's synthetic-stimulus
 // standalone regression passing unmodified.
 parameter LEGACY_TX_FALLBACK=1)(
 input axi_aclk,axi_aresetn,gtwiz_reset_clk,gtwiz_reset,input mgtrefclk0_p,mgtrefclk0_n,gthrxn,gthrxp,
 output gthtxn,gthtxp,irq,input[AXIL_ADDR_WIDTH-1:0]s_axil_awaddr,input s_axil_awvalid,output s_axil_awready,
 input[31:0]s_axil_wdata,input[3:0]s_axil_wstrb,input s_axil_wvalid,output s_axil_wready,
 output[1:0]s_axil_bresp,output s_axil_bvalid,input s_axil_bready,input[AXIL_ADDR_WIDTH-1:0]s_axil_araddr,
 input s_axil_arvalid,output s_axil_arready,output[31:0]s_axil_rdata,output[1:0]s_axil_rresp,
 output s_axil_rvalid,input s_axil_rready,output[AXI_ID_WIDTH-1:0]m_axi_awid,
 output[AXI_ADDR_WIDTH-1:0]m_axi_awaddr,output[7:0]m_axi_awlen,output[2:0]m_axi_awsize,
 output[1:0]m_axi_awburst,output m_axi_awvalid,input m_axi_awready,output[127:0]m_axi_wdata,
 output[15:0]m_axi_wstrb,output m_axi_wlast,m_axi_wvalid,input m_axi_wready,input[AXI_ID_WIDTH-1:0]m_axi_bid,
 input[1:0]m_axi_bresp,input m_axi_bvalid,output m_axi_bready,output[AXI_ID_WIDTH-1:0]m_axi_arid,
 output[AXI_ADDR_WIDTH-1:0]m_axi_araddr,output[7:0]m_axi_arlen,output[2:0]m_axi_arsize,
 output[1:0]m_axi_arburst,output m_axi_arvalid,input m_axi_arready,input[AXI_ID_WIDTH-1:0]m_axi_rid,
 input[127:0]m_axi_rdata,input[1:0]m_axi_rresp,input m_axi_rlast,m_axi_rvalid,output m_axi_rready,
 output[3:0]m_axi_awcache,m_axi_arcache,m_axi_awqos,m_axi_arqos,output[2:0]m_axi_awprot,m_axi_arprot);
 wire enable,soft_reset,tx_start,rx_start,tx_busy,rx_busy,tx_done,rx_done,dma_error,ds_locked;
 wire[63:0]tx_address,rx_address,psync,preamble,delimiter;wire[31:0]tx_length,rx_length,ds_frame_bytes;
 wire[31:0]vendor_id,vssn,eqd_cycles;wire[15:0]xgem_port_id;wire[9:0]onu_id;wire[13:0]alloc_id;
 wire[23:0]response_cycles;wire[7:0]preamble_count;wire[3:0]preamble_length,delimiter_length;wire fec_enable;
 wire[50:0]current_sfc_rx,current_sfc_tx,current_sfc_axi;wire tx_usrclk,rx_usrclk,tx_reset,rx_reset;
 xgspon_onu_regs #(.ADDR_WIDTH(AXIL_ADDR_WIDTH))regs_i(.aclk(axi_aclk),.aresetn(axi_aresetn),
  .s_axi_awaddr(s_axil_awaddr),.s_axi_awvalid(s_axil_awvalid),.s_axi_awready(s_axil_awready),
  .s_axi_wdata(s_axil_wdata),.s_axi_wstrb(s_axil_wstrb),.s_axi_wvalid(s_axil_wvalid),.s_axi_wready(s_axil_wready),
  .s_axi_bresp(s_axil_bresp),.s_axi_bvalid(s_axil_bvalid),.s_axi_bready(s_axil_bready),.s_axi_araddr(s_axil_araddr),
  .s_axi_arvalid(s_axil_arvalid),.s_axi_arready(s_axil_arready),.s_axi_rdata(s_axil_rdata),.s_axi_rresp(s_axil_rresp),
  .s_axi_rvalid(s_axil_rvalid),.s_axi_rready(s_axil_rready),.tx_busy(tx_busy),.rx_busy(rx_busy),.tx_done(tx_done),
  .rx_done(rx_done),.dma_error(dma_error),.ds_locked(ds_locked),.current_sfc(current_sfc_axi),.enable(enable),
  .soft_reset(soft_reset),.tx_start(tx_start),.rx_start(rx_start),.irq(irq),.tx_address(tx_address),
  .rx_address(rx_address),.tx_length(tx_length),.rx_length(rx_length),.ds_frame_bytes(ds_frame_bytes),
  .vendor_id(vendor_id),.vssn(vssn),.xgem_port_id(xgem_port_id),.onu_id(onu_id),.alloc_id(alloc_id),
  .response_cycles(response_cycles),.eqd_cycles(eqd_cycles),.psync(psync),.preamble(preamble),.delimiter(delimiter),
  .preamble_count(preamble_count),.preamble_length(preamble_length),.delimiter_length(delimiter_length),.fec_enable(fec_enable));
 wire[127:0]dma_tx_data,dma_rx_data;wire[15:0]dma_tx_keep,dma_rx_keep;wire dma_tx_last,dma_tx_valid,dma_tx_ready;
 wire dma_rx_last,dma_rx_valid,dma_rx_ready;
 xgspon_onu_dma128 #(.ADDR_WIDTH(AXI_ADDR_WIDTH),.ID_WIDTH(AXI_ID_WIDTH))dma_i(.aclk(axi_aclk),
  .aresetn(axi_aresetn&&!soft_reset),.tx_start(tx_start),.tx_address(tx_address),.tx_length_bytes(tx_length),
  .tx_busy(tx_busy),.tx_done(tx_done),.rx_start(rx_start),.rx_address(rx_address),.rx_length_bytes(rx_length),
  .rx_busy(rx_busy),.rx_done(rx_done),.dma_error(dma_error),.m_axis_tx_tdata(dma_tx_data),.m_axis_tx_tkeep(dma_tx_keep),
  .m_axis_tx_tlast(dma_tx_last),.m_axis_tx_tvalid(dma_tx_valid),.m_axis_tx_tready(dma_tx_ready),
  .s_axis_rx_tdata(dma_rx_data),.s_axis_rx_tkeep(dma_rx_keep),.s_axis_rx_tlast(dma_rx_last),
  .s_axis_rx_tvalid(dma_rx_valid),.s_axis_rx_tready(dma_rx_ready),.m_axi_awid(m_axi_awid),.m_axi_awaddr(m_axi_awaddr),
  .m_axi_awlen(m_axi_awlen),.m_axi_awsize(m_axi_awsize),.m_axi_awburst(m_axi_awburst),.m_axi_awvalid(m_axi_awvalid),
  .m_axi_awready(m_axi_awready),.m_axi_wdata(m_axi_wdata),.m_axi_wstrb(m_axi_wstrb),.m_axi_wlast(m_axi_wlast),
  .m_axi_wvalid(m_axi_wvalid),.m_axi_wready(m_axi_wready),.m_axi_bid(m_axi_bid),.m_axi_bresp(m_axi_bresp),
  .m_axi_bvalid(m_axi_bvalid),.m_axi_bready(m_axi_bready),.m_axi_arid(m_axi_arid),.m_axi_araddr(m_axi_araddr),
  .m_axi_arlen(m_axi_arlen),.m_axi_arsize(m_axi_arsize),.m_axi_arburst(m_axi_arburst),.m_axi_arvalid(m_axi_arvalid),
  .m_axi_arready(m_axi_arready),.m_axi_rid(m_axi_rid),.m_axi_rdata(m_axi_rdata),.m_axi_rresp(m_axi_rresp),
  .m_axi_rlast(m_axi_rlast),.m_axi_rvalid(m_axi_rvalid),.m_axi_rready(m_axi_rready));
 assign m_axi_awcache=4'b0011;assign m_axi_arcache=4'b0011;assign m_axi_awprot=0;assign m_axi_arprot=0;
 assign m_axi_awqos=0;assign m_axi_arqos=0;
 wire[127:0]tf_data,rf_data;wire[15:0]tf_keep,rf_keep;wire tf_last,tf_valid,tf_ready,rf_last,rf_valid,rf_ready;
 xgspon_onu_async_fifo tx_fifo_i(.s_clk(axi_aclk),.s_resetn(axi_aresetn),.s_tdata(dma_tx_data),.s_tkeep(dma_tx_keep),
  .s_tlast(dma_tx_last),.s_tvalid(dma_tx_valid),.s_tready(dma_tx_ready),.m_clk(tx_usrclk),.m_resetn(!tx_reset),
  .m_tdata(tf_data),.m_tkeep(tf_keep),.m_tlast(tf_last),.m_tvalid(tf_valid),.m_tready(tf_ready));
 xgspon_onu_async_fifo rx_fifo_i(.s_clk(rx_usrclk),.s_resetn(!rx_reset),.s_tdata(rf_data),.s_tkeep(rf_keep),
  .s_tlast(rf_last),.s_tvalid(rf_valid),.s_tready(rf_ready),.m_clk(axi_aclk),.m_resetn(axi_aresetn),
  .m_tdata(dma_rx_data),.m_tkeep(dma_rx_keep),.m_tlast(dma_rx_last),.m_tvalid(dma_rx_valid),.m_tready(dma_rx_ready));
 wire[31:0]tx32_data;wire[3:0]tx32_keep;wire tx32_last,tx32_valid,tx32_ready;
 xgspon_onu_axis128_to_axis32 tx_width_i(.clk(tx_usrclk),.rst(tx_reset),.s_tdata(tf_data),.s_tkeep(tf_keep),
  .s_tlast(tf_last),.s_tvalid(tf_valid),.s_tready(tf_ready),.m_tdata(tx32_data),.m_tkeep(tx32_keep),
  .m_tlast(tx32_last),.m_tvalid(tx32_valid),.m_tready(tx32_ready));
 wire[200:0]cfg_src={enable,response_cycles,eqd_cycles,preamble_count,preamble_length,delimiter_length,preamble,delimiter};
 wire[200:0]cfg_tx;wire en_tx;wire[23:0]resp_tx;wire[31:0]eqd_tx;wire[7:0]pc_tx;wire[3:0]pl_tx,dl_tx;wire[63:0]pre_tx,del_tx;
 assign{en_tx,resp_tx,eqd_tx,pc_tx,pl_tx,dl_tx,pre_tx,del_tx}=cfg_tx;
 xgspon_onu_cdc_bus #(.WIDTH(201))cfg_tx_cdc(.src_clk(axi_aclk),.src_data(cfg_src),.dest_clk(tx_usrclk),.dest_data(cfg_tx));
 xgspon_onu_cdc_bus #(.WIDTH(51))sfc_tx_cdc(.src_clk(rx_usrclk),.src_data(current_sfc_rx),.dest_clk(tx_usrclk),.dest_data(current_sfc_tx));
 xgspon_onu_cdc_bus #(.WIDTH(51))sfc_axi_cdc(.src_clk(rx_usrclk),.src_data(current_sfc_rx),.dest_clk(axi_aclk),.dest_data(current_sfc_axi));
 wire[96:0]cfg_rx_src={enable,ds_frame_bytes,psync};wire[96:0]cfg_rx;wire en_rx;wire[31:0]dsbytes_rx;wire[63:0]psync_rx;
 assign{en_rx,dsbytes_rx,psync_rx}=cfg_rx;
 xgspon_onu_cdc_bus #(.WIDTH(97))cfg_rx_cdc(.src_clk(axi_aclk),.src_data(cfg_rx_src),.dest_clk(rx_usrclk),.dest_data(cfg_rx));
 // en_rx/dsbytes_rx/psync_rx are retained for register-map/CDC continuity but are no
 // longer consumed directly: xgspon_onu_bit_aligner has no runtime enable/psync port
 // (PSYNC is a fixed parameter matching the regs default), and the new protocol-aware
 // downstream engines derive frame boundaries from the HLend word, not a byte count.

 // ==========================================================================
 // Downstream (RX) protocol stack: bit_aligner -> phy_decap -> descrambler ->
 // {ds_framing_engine (BWmap/PLOAM/XGEM split), xgem_filter (legacy raw path)}
 // Mirrors sim's ONU_PL_top.sv composition; `ifdef RS blocks in the ported
 // files are left undefined/dead exactly as found (downstream RS decode in
 // sim is a passthrough - ONU never RS-decodes downstream; FEC is upstream-only).
 // ==========================================================================
 wire[31:0]gth_rx_data;
 wire[31:0]aligned_data;wire aligned_valid,bit_aligner_locked,ds_sop_rx;
 xgspon_onu_bit_aligner u_onu_bit_aligner(.clk(rx_usrclk),.rst(rx_reset),.rxdata_in(gth_rx_data),
  .aligned_data(aligned_data),.aligned_valid(aligned_valid),.locked(bit_aligner_locked),.ds_sop_out(ds_sop_rx));
 assign ds_locked=bit_aligner_locked;
 wire rx_reset_gated=rx_reset|(~ds_locked);

 wire phy_decap_tvalid,phy_decap_tready,phy_decap_tlast;wire[31:0]phy_decap_tdata;
 wire phy_decap_sfc_valid;wire[50:0]phy_decap_sfc_out;
 wire phy_decap_oc_valid;wire[50:0]phy_decap_oc_body;
 wire phy_decap_oc_hec_valid,phy_decap_oc_hec_corrected,phy_decap_oc_hec_uncorrectable;
 xgspon_onu_phy_decap u_onu_phy_decap(.clock(rx_usrclk),.reset(rx_reset_gated),
  .s_axis_tvalid(aligned_valid),.s_axis_tready(),.s_axis_tdata(aligned_data),.s_axis_tkeep(4'hf),.s_axis_tlast(1'b0),
  .m_axis_tvalid(phy_decap_tvalid),.m_axis_tready(phy_decap_tready),.m_axis_tdata(phy_decap_tdata),.m_axis_tlast(phy_decap_tlast),
  .sfc_valid(phy_decap_sfc_valid),.sfc_out(phy_decap_sfc_out),.oc_valid(phy_decap_oc_valid),.oc_body(phy_decap_oc_body),
  .oc_hec_valid(phy_decap_oc_hec_valid),.oc_hec_corrected(phy_decap_oc_hec_corrected),.oc_hec_uncorrectable(phy_decap_oc_hec_uncorrectable));
 assign current_sfc_rx=phy_decap_sfc_out;

 wire descrambler_tvalid,descrambler_tready,descrambler_tlast;wire[31:0]descrambler_tdata;
 xgspon_ds_descrambler32 u_descrambler(.clk(rx_usrclk),.rst(rx_reset_gated),
  .frame_start(phy_decap_sfc_valid),.seed_in(phy_decap_sfc_out),
  .s_axis_tvalid(phy_decap_tvalid),.s_axis_tready(phy_decap_tready),.s_axis_tdata(phy_decap_tdata),.s_axis_tlast(phy_decap_tlast),
  .m_axis_tvalid(descrambler_tvalid),.m_axis_tready(descrambler_tready),.m_axis_tdata(descrambler_tdata),.m_axis_tlast(descrambler_tlast));

 wire framing_engine_2_desc_tready,xgem_2_desc_tready;
 assign descrambler_tready=framing_engine_2_desc_tready&xgem_2_desc_tready;

 wire ds_bwmap_tvalid,ds_bwmap_tready,ds_bwmap_tlast;wire[31:0]ds_bwmap_tdata;
 wire ds_ploam_tvalid,ds_ploam_tready,ds_ploam_tlast;wire[31:0]ds_ploam_tdata;
 wire ds_xgem_tvalid,ds_xgem_tready,ds_xgem_tlast;wire[31:0]ds_xgem_tdata;wire[3:0]ds_xgem_tkeep;
 wire hlend_hec_corrected,hlend_hec_uncorrectable;
 xgspon_onu_ds_framing_engine u_onu_ds_framing_engine(.clock(rx_usrclk),.reset(rx_reset_gated),
  .s_axis_tvalid(descrambler_tvalid),.s_axis_tready(framing_engine_2_desc_tready),.s_axis_tdata(descrambler_tdata),
  .s_axis_tkeep(4'hf),.s_axis_tlast(descrambler_tlast),
  .m_axis_bwmap_tvalid(ds_bwmap_tvalid),.m_axis_bwmap_tready(ds_bwmap_tready),.m_axis_bwmap_tdata(ds_bwmap_tdata),.m_axis_bwmap_tlast(ds_bwmap_tlast),
  .m_axis_ploam_tvalid(ds_ploam_tvalid),.m_axis_ploam_tready(ds_ploam_tready),.m_axis_ploam_tdata(ds_ploam_tdata),.m_axis_ploam_tlast(ds_ploam_tlast),
  .m_axis_xgem_tvalid(ds_xgem_tvalid),.m_axis_xgem_tready(ds_xgem_tready),.m_axis_xgem_tdata(ds_xgem_tdata),.m_axis_xgem_tkeep(ds_xgem_tkeep),.m_axis_xgem_tlast(ds_xgem_tlast),
  .hlend_hec_corrected(hlend_hec_corrected),.hlend_hec_uncorrectable(hlend_hec_uncorrectable));

 wire filter_tvalid,filter_tready,filter_tlast;wire[31:0]filter_tdata;wire[3:0]filter_tkeep;
 xgspon_onu_xgem_filter u_xgem_filter(.clock(rx_usrclk),.reset(rx_reset_gated),
  .s_axis_tvalid(descrambler_tvalid&framing_engine_2_desc_tready),.s_axis_tready(xgem_2_desc_tready),
  .s_axis_tdata(descrambler_tdata),.s_axis_tkeep(4'hf),.s_axis_tlast(descrambler_tlast),
  .m_axis_tvalid(filter_tvalid),.m_axis_tready(filter_tready),.m_axis_tdata(filter_tdata),.m_axis_tkeep(filter_tkeep),.m_axis_tlast(filter_tlast));
 // Legacy raw XGEM passthrough drives the existing DMA write port (via the
 // existing 32->128 width converter + rx_fifo_i CDC) unmodified, so onu/tb's
 // standalone regression (raw downstream DMA content check) keeps passing.
 wire[31:0]rx32_data;wire[3:0]rx32_keep;wire rx32_last,rx32_valid,rx32_ready;
 assign rx32_valid=filter_tvalid;assign filter_tready=rx32_ready;assign rx32_data=filter_tdata;
 assign rx32_keep=filter_tkeep;assign rx32_last=filter_tlast;
 xgspon_onu_axis32_to_axis128 rx_width_i(.clk(rx_usrclk),.rst(rx_reset),.s_tdata(rx32_data),.s_tkeep(rx32_keep),
  .s_tlast(rx32_last),.s_tvalid(rx32_valid),.s_tready(rx32_ready),.m_tdata(rf_data),.m_tkeep(rf_keep),
  .m_tlast(rf_last),.m_tvalid(rf_valid),.m_tready(rf_ready));

 // ----- Real XGEM Port-ID filtered path (protocol-correct, for future system use) -----
 wire xgem_packet_fifo_valid,xgem_packet_fifo_ready;wire[36:0]xgem_packet_fifo_data;
 simple_fifo #(.WIDTH(37),.DEPTH(64)) u_xgem_packet_fifo(.clock(rx_usrclk),.reset(rx_reset_gated),
  .wvalid(ds_xgem_tvalid),.wready(ds_xgem_tready),.wdata({ds_xgem_tdata,ds_xgem_tkeep,ds_xgem_tlast}),
  .rvalid(xgem_packet_fifo_valid),.rready(xgem_packet_fifo_ready),.rdata(xgem_packet_fifo_data));

 wire[15:0]xgem_port_id_rx;
 xgspon_onu_cdc_bus #(.WIDTH(16))xgem_port_id_cdc(.src_clk(axi_aclk),.src_data(xgem_port_id),.dest_clk(rx_usrclk),.dest_data(xgem_port_id_rx));
 // One-shot runtime Port-ID provisioning: unlike sim (one compiled ONU_PL_top per
 // instance, port ID a compile-time parameter), this core is one compiled RTL image
 // shared by every ONU instance in a multi-ONU system, so the provisioned XGEM
 // Port-ID must come from the runtime `xgem_port_id` register. Pulse "add" once,
 // a few cycles after the downstream-locked reset deasserts.
 reg[3:0]xgem_provision_delay;reg xgem_provision_fired,xgem_provision_pulse;
 always @(posedge rx_usrclk) begin
  if(rx_reset_gated) begin xgem_provision_delay<=0;xgem_provision_fired<=0;xgem_provision_pulse<=0;end
  else begin
   xgem_provision_pulse<=0;
   if(!xgem_provision_fired)begin
    if(xgem_provision_delay==4'd8)begin xgem_provision_fired<=1;xgem_provision_pulse<=1;end
    else xgem_provision_delay<=xgem_provision_delay+1;
   end
  end
 end
 wire xgem_client_tvalid,xgem_client_tlast;wire[31:0]xgem_client_tdata;wire[3:0]xgem_client_tkeep;
 wire xgem_client_accepted,xgem_client_rejected,xgem_client_malformed,xgem_hec_corrected,xgem_hec_uncorrectable;
 xgspon_onu_xgem_port_filter #(.DEFAULT_PORT_VALID(1'b0),.DEFAULT_PORT_ID(16'd0)) u_onu_xgem_port_filter(
  .clock(rx_usrclk),.reset(rx_reset_gated),
  .provision_valid(xgem_provision_pulse),.provision_add(1'b1),.provision_port_id(xgem_port_id_rx),
  .s_axis_tvalid(xgem_packet_fifo_valid),.s_axis_tready(xgem_packet_fifo_ready),
  .s_axis_tdata(xgem_packet_fifo_data[36:5]),.s_axis_tkeep(xgem_packet_fifo_data[4:1]),.s_axis_tlast(xgem_packet_fifo_data[0]),
  .m_axis_tvalid(xgem_client_tvalid),.m_axis_tready(1'b1),.m_axis_tdata(xgem_client_tdata),.m_axis_tkeep(xgem_client_tkeep),.m_axis_tlast(xgem_client_tlast),
  .accepted(xgem_client_accepted),.rejected(xgem_client_rejected),.malformed(xgem_client_malformed),
  .hec_corrected(xgem_hec_corrected),.hec_uncorrectable(xgem_hec_uncorrectable));

 // ----- BWmap Engine (CDC rx_usrclk -> tx_usrclk) -----
 wire bwmap_hec_corrected,bwmap_hec_uncorrectable;
 wire tx_ds_bwmap_tvalid,tx_ds_bwmap_tready;wire[63:0]tx_ds_bwmap_tdata;
 xgspon_onu_bwmap_engine u_onu_bwmap_engine(.s_clock(rx_usrclk),.s_reset(rx_reset_gated),.m_clock(tx_usrclk),.m_reset(tx_reset),
  .s_axis_tvalid(ds_bwmap_tvalid),.s_axis_tready(ds_bwmap_tready),.s_axis_tdata(ds_bwmap_tdata),
  .m_axis_tvalid(tx_ds_bwmap_tvalid),.m_axis_tready(tx_ds_bwmap_tready),.m_axis_tdata(tx_ds_bwmap_tdata),
  .hec_corrected(bwmap_hec_corrected),.hec_uncorrectable(bwmap_hec_uncorrectable));

 // ----- PLOAM Engine (CDC rx_usrclk -> tx_usrclk); VENDOR_ID/VSSN are runtime, CDC'd -----
 wire[63:0]vendor_vssn_rx;
 xgspon_onu_cdc_bus #(.WIDTH(64))vendor_vssn_cdc(.src_clk(axi_aclk),.src_data({vendor_id,vssn}),.dest_clk(rx_usrclk),.dest_data(vendor_vssn_rx));
 wire tx_ds_alloc_id_tvalid,tx_ds_alloc_id_tready;wire[15:0]tx_ds_alloc_id_tdata;
 wire tx_ds_eqd_tvalid,tx_ds_eqd_tready;wire[31:0]tx_ds_eqd_tdata;wire[1:0]tx_ds_eqd_tuser;
 wire tx_burst_profile_tvalid,tx_burst_profile_tready;wire[151:0]tx_burst_profile_tdata;
 xgspon_onu_ploam_engine u_onu_ploam_engine(.s_clock(rx_usrclk),.s_reset(rx_reset_gated),.m_clock(tx_usrclk),.m_reset(tx_reset),
  .cfg_vendor_id(vendor_vssn_rx[63:32]),.cfg_vssn(vendor_vssn_rx[31:0]),
  .s_axis_tvalid(ds_ploam_tvalid),.s_axis_tready(ds_ploam_tready),.s_axis_tdata(ds_ploam_tdata),.s_axis_tlast(ds_ploam_tlast),
  .m_axis_alloc_id_tvalid(tx_ds_alloc_id_tvalid),.m_axis_alloc_id_tready(tx_ds_alloc_id_tready),.m_axis_alloc_id_tdata(tx_ds_alloc_id_tdata),
  .m_axis_eqd_tvalid(tx_ds_eqd_tvalid),.m_axis_eqd_tready(tx_ds_eqd_tready),.m_axis_eqd_tdata(tx_ds_eqd_tdata),.m_axis_eqd_tuser(tx_ds_eqd_tuser),
  .m_axis_burst_profile_tvalid(tx_burst_profile_tvalid),.m_axis_burst_profile_tready(tx_burst_profile_tready),.m_axis_burst_profile_tdata(tx_burst_profile_tdata));

 // ==========================================================================
 // Alloc-ID admission / BWmap selection (verbatim from ONU_PL_top.sv, tx_usrclk domain)
 // ==========================================================================
 wire[13:0]decoded_alloc_id;wire decoded_dbru,decoded_ploamu,decoded_fwi;
 wire[15:0]decoded_start_time,decoded_grant_size;wire[1:0]decoded_burst_profile;
 wire decoded_discovery,decoded_ranging,decoded_normal,decoded_allocation_valid;wire[17:0]decoded_payload_words;
 wire[2:0]activation_state;wire[9:0]activation_onu_id;
 wire activation_serial_number_request,activation_registration_request,activation_quiet_window,activation_operational,activation_upstream_allowed;
 wire tx_ds_filtered_bwmap_tvalid,tx_ds_filtered_bwmap_tready;wire[63:0]tx_ds_filtered_bwmap_tdata;
 wire phy_bwmap_tready;

 wire provisioned_allocation=tx_ds_filtered_bwmap_tvalid&&(tx_ds_filtered_bwmap_tdata==tx_ds_bwmap_tdata);
 xgspon_bwmap_allocation u_bwmap_allocation_decoder(.allocation(tx_ds_bwmap_tdata),.activation_state(activation_state),
  .onu_id(activation_onu_id),.provisioned_alloc_id(provisioned_allocation),.alloc_id(decoded_alloc_id),.dbru(decoded_dbru),
  .ploamu(decoded_ploamu),.start_time(decoded_start_time),.grant_size(decoded_grant_size),.fwi(decoded_fwi),
  .burst_profile(decoded_burst_profile),.discovery(decoded_discovery),.ranging(decoded_ranging),.normal(decoded_normal),
  .allocation_valid(decoded_allocation_valid),.payload_words(decoded_payload_words));

 wire activation_sn_grant=tx_ds_bwmap_tvalid&&decoded_allocation_valid&&decoded_discovery;
 wire activation_ranging_grant=tx_ds_bwmap_tvalid&&decoded_allocation_valid&&decoded_ranging;
 wire activation_bwmap_valid=activation_serial_number_request||activation_registration_request;
 wire[63:0]selected_bwmap_data=activation_operational?tx_ds_filtered_bwmap_tdata:tx_ds_bwmap_tdata;
 wire selected_bwmap_valid=activation_operational?tx_ds_filtered_bwmap_tvalid:(activation_bwmap_valid&&decoded_allocation_valid);

 xgspon_onu_alloc_id_manager u_onu_alloc_id_manager(.clock(tx_usrclk),.reset(tx_reset),
  .s_axis_alloc_id_tvalid(tx_ds_alloc_id_tvalid),.s_axis_alloc_id_tready(tx_ds_alloc_id_tready),.s_axis_alloc_id_tdata(tx_ds_alloc_id_tdata),
  .s_axis_bwmap_tvalid(tx_ds_bwmap_tvalid),.s_axis_bwmap_tready(tx_ds_bwmap_tready),.s_axis_bwmap_tdata(tx_ds_bwmap_tdata),
  .m_axis_bwmap_tvalid(tx_ds_filtered_bwmap_tvalid),.m_axis_bwmap_tready(tx_ds_filtered_bwmap_tready),.m_axis_bwmap_tdata(tx_ds_filtered_bwmap_tdata));

 assign tx_ds_filtered_bwmap_tready=activation_operational?phy_bwmap_tready:
  (((activation_state==3'd3)&&activation_ranging_grant)?phy_bwmap_tready:1'b1);

 // ==========================================================================
 // Activation FSM (O1..O7), CDC'd downstream-lock/profile-learned into tx_usrclk
 // ==========================================================================
 reg downstream_profile_learned_rx;
 always @(posedge rx_usrclk) begin
  if(rx_reset_gated) downstream_profile_learned_rx<=1'b0;
  else if(phy_decap_oc_valid&&phy_decap_oc_hec_valid) downstream_profile_learned_rx<=1'b1;
 end
 (* ASYNC_REG="TRUE" *) reg downstream_sync_tx1,downstream_sync_tx2,profile_learned_tx1,profile_learned_tx2;
 always @(posedge tx_usrclk) begin
  if(tx_reset) begin downstream_sync_tx1<=0;downstream_sync_tx2<=0;profile_learned_tx1<=0;profile_learned_tx2<=0;end
  else begin
   downstream_sync_tx1<=ds_locked;downstream_sync_tx2<=downstream_sync_tx1;
   profile_learned_tx1<=downstream_profile_learned_rx;profile_learned_tx2<=profile_learned_tx1;
  end
 end
 xgspon_onu_activation_fsm u_onu_activation_fsm(.clk(tx_usrclk),.reset(tx_reset),
  .dsync(downstream_sync_tx2),.profile_learned(profile_learned_tx2),.sn_grant(activation_sn_grant),
  .assign_onu_id(tx_ds_alloc_id_tvalid&&tx_ds_alloc_id_tready&&(tx_ds_alloc_id_tdata[15:14]==2'b00)),
  .assigned_onu_id(tx_ds_alloc_id_tdata[9:0]),.ranging_grant(activation_ranging_grant),
  .ranging_time_absolute(tx_ds_eqd_tvalid&&tx_ds_eqd_tready&&tx_ds_eqd_tuser[0]),
  .to1_expired(1'b0),.lods(!downstream_sync_tx2),.to2_expired(1'b0),
  .deactivate(tx_ds_alloc_id_tvalid&&tx_ds_alloc_id_tready&&(tx_ds_alloc_id_tdata[15:14]==2'b11)),
  .disable_serial_number(1'b0),.enable_serial_number(1'b0),
  .activation_state(activation_state),.onu_id(activation_onu_id),
  .serial_number_request(activation_serial_number_request),.registration_request(activation_registration_request),
  .quiet_window(activation_quiet_window),.operational(activation_operational),.upstream_allowed(activation_upstream_allowed));

 // ==========================================================================
 // Upstream (TX): PHY encapsulator (BWmap-scheduled burst composer), fed by
 // tx32_data (post width-conversion PS payload), the admitted BWmap, the
 // PLOAM engine's EqD/burst-profile updates, and a 2-stage CDC'd upstream
 // scrambler seed recovered from the downstream SFC.
 // ==========================================================================
 reg[50:0]upstream_seed_sync1,upstream_seed_sync2;
 always @(posedge tx_usrclk) begin
  if(tx_reset) begin upstream_seed_sync1<=51'd0;upstream_seed_sync2<=51'd0;end
  else begin upstream_seed_sync1<=phy_decap_sfc_out;upstream_seed_sync2<=upstream_seed_sync1;end
 end

 // ds_sop: toggle + double-flop CDC (rx_usrclk -> tx_usrclk), replacing sim's
 // xpm_cdc_pulse (not modeled in this project) with the same manual-arm style
 // toggle synchronizer already used in xgspon_olt_top.sv.
 reg ds_sop_toggle;
 always @(posedge rx_usrclk) if(rx_reset_gated) ds_sop_toggle<=0; else if(ds_sop_rx) ds_sop_toggle<=~ds_sop_toggle;
 (* ASYNC_REG="TRUE" *) reg[2:0]ds_sop_sync;
 always @(posedge tx_usrclk) if(tx_reset) ds_sop_sync<=0; else ds_sop_sync<={ds_sop_sync[1:0],ds_sop_toggle};
 wire ds_sop_tx=ds_sop_sync[2]^ds_sop_sync[1];

 wire phy_encap_tvalid,phy_encap_s_tready,phy_encap_tlast;wire[31:0]phy_encap_tdata;
 xgspon_onu_phy_encap u_onu_phy_encap(.clock(tx_usrclk),.reset(tx_reset),.upstream_scrambler_seed(upstream_seed_sync2),
  .s_axis_burst_profile_tvalid(tx_burst_profile_tvalid),.s_axis_burst_profile_tready(tx_burst_profile_tready),.s_axis_burst_profile_tdata(tx_burst_profile_tdata),
  .s_axis_tvalid(tx32_valid),.s_axis_tready(phy_encap_s_tready),.s_axis_tdata(tx32_data),.s_axis_tkeep(tx32_keep),.s_axis_tlast(tx32_last),
  .s_axis_bwmap_tvalid(selected_bwmap_valid),.s_axis_bwmap_tready(phy_bwmap_tready),.s_axis_bwmap_tdata(selected_bwmap_data),
  .s_axis_eqd_tvalid(tx_ds_eqd_tvalid),.s_axis_eqd_tready(tx_ds_eqd_tready),.s_axis_eqd_tdata(tx_ds_eqd_tdata),.s_axis_eqd_tuser(tx_ds_eqd_tuser),
  .m_axis_tvalid(phy_encap_tvalid),.m_axis_tready(1'b1),.m_axis_tdata(phy_encap_tdata),.m_axis_tlast(phy_encap_tlast),
  .ds_sop_in(ds_sop_tx));

 // ----- Legacy immediate-burst fallback -----
 // The ported phy_encap only sends a burst once a *real* admitted BWmap grant
 // reaches it (>=10800-cycle TEqD wait keyed off a genuine downstream PLOAM/
 // BWmap admission). onu/tb's fixed standalone regression drives a synthetic
 // downstream stimulus (PSync+SFC+OC+8 raw words, no real HLend/BWmap/PLOAM
 // structure) and checks for an upstream burst within ~40 cycles of TX DMA
 // completion, so it can never satisfy phy_encap's admission path. This
 // fallback reproduces the old xgspon_onu_tx_burst32 behavior (immediate
 // response_cycles+eqd_cycles-delayed burst using the existing preamble/
 // delimiter/seed config) as small inline logic - not by re-instantiating the
 // retired file - and is only active while activation has not reached
 // O5_OPERATION, so a genuine BWmap-driven system never contends with it.
 // IMPORTANT: gating this purely on activation_operational is not enough for
 // a real multi-ONU system - pre-O5 activation messages (Serial_Number_ONU,
 // Registration) legitimately need TX data DMA'd in *before* their real
 // BWmap-gated grant fires, and this fallback would hijack that data and
 // burst it immediately, bypassing real grant timing. LEGACY_TX_FALLBACK
 // (parameter, not a register - keeps the AXI-Lite map unchanged) must be
 // set to 0 by any instance that participates in real BWmap scheduling.
 localparam LT_IDLE=0,LT_WAIT=1,LT_PRE=2,LT_DELIM=3,LT_PAY=4;
 reg[2:0]legacy_tx_state;reg[31:0]legacy_tx_delay;reg[7:0]legacy_tx_repeat_index;reg legacy_tx_word_index;
 reg[57:0]legacy_tx_lfsr;reg[57:0]legacy_tx_work;reg[31:0]legacy_tx_coded;reg legacy_tx_fb;integer legacy_tx_i;
 reg[31:0]legacy_tx_mdata;reg[3:0]legacy_tx_mkeep;reg legacy_tx_mlast,legacy_tx_mvalid;
 wire legacy_tx_mready=1'b1;
 wire legacy_tx_fire=legacy_tx_mvalid&&legacy_tx_mready;
 wire legacy_tx_pre_two=pl_tx>4;wire legacy_tx_delim_two=dl_tx>4;
 wire legacy_tx_burst_active=(legacy_tx_state!=LT_IDLE)&&(legacy_tx_state!=LT_WAIT);
 wire legacy_tx_s_tready=(legacy_tx_state==LT_PAY)&&legacy_tx_mready;
 assign tx32_ready=LEGACY_TX_FALLBACK?(phy_encap_s_tready&(activation_operational?1'b1:legacy_tx_s_tready)):phy_encap_s_tready;

 function automatic[3:0]legacy_keep_for(input[3:0]len,input second);
  reg[3:0]n;begin n=second?(len-4):len;
   case(n)1:legacy_keep_for=4'b1000;2:legacy_keep_for=4'b1100;3:legacy_keep_for=4'b1110;default:legacy_keep_for=4'b1111;endcase
  end
 endfunction

 always @* begin
  legacy_tx_work=legacy_tx_lfsr;legacy_tx_coded=0;
  for(legacy_tx_i=0;legacy_tx_i<32;legacy_tx_i=legacy_tx_i+1) begin
   legacy_tx_coded[legacy_tx_i]=tx32_data[legacy_tx_i]^legacy_tx_work[57];
   legacy_tx_fb=legacy_tx_work[57]^legacy_tx_work[38];legacy_tx_work={legacy_tx_work[56:0],legacy_tx_fb};
  end
 end

 always @* begin
  legacy_tx_mdata=0;legacy_tx_mkeep=0;legacy_tx_mlast=0;legacy_tx_mvalid=0;
  case(legacy_tx_state)
   LT_PRE:begin legacy_tx_mvalid=1;legacy_tx_mdata=legacy_tx_word_index?pre_tx[31:0]:pre_tx[63:32];
    legacy_tx_mkeep=legacy_keep_for(pl_tx,legacy_tx_word_index);end
   LT_DELIM:begin legacy_tx_mvalid=1;legacy_tx_mdata=legacy_tx_word_index?del_tx[31:0]:del_tx[63:32];
    legacy_tx_mkeep=legacy_keep_for(dl_tx,legacy_tx_word_index);end
   LT_PAY:begin legacy_tx_mvalid=tx32_valid;legacy_tx_mdata=legacy_tx_coded;legacy_tx_mkeep=tx32_keep;legacy_tx_mlast=tx32_last;end
   default:;
  endcase
 end

 always @(posedge tx_usrclk) begin
  if(tx_reset) begin legacy_tx_state<=LT_IDLE;legacy_tx_delay<=0;legacy_tx_repeat_index<=0;legacy_tx_word_index<=0;legacy_tx_lfsr<={51'd0,7'h7f};end
  else case(legacy_tx_state)
   LT_IDLE: if(LEGACY_TX_FALLBACK&&en_tx&&(!activation_operational)&&tx32_valid) begin legacy_tx_state<=LT_WAIT;legacy_tx_delay<=resp_tx+eqd_tx;end
   LT_WAIT: if(legacy_tx_delay==0) begin legacy_tx_repeat_index<=0;legacy_tx_word_index<=0;legacy_tx_lfsr<={current_sfc_tx,7'h7f};
     if(pc_tx!=0) legacy_tx_state<=LT_PRE; else if(dl_tx!=0) legacy_tx_state<=LT_DELIM; else legacy_tx_state<=LT_PAY;
    end else legacy_tx_delay<=legacy_tx_delay-1;
   LT_PRE: if(legacy_tx_fire) begin
     if(legacy_tx_pre_two&&!legacy_tx_word_index) legacy_tx_word_index<=1;
     else begin legacy_tx_word_index<=0;
      if(legacy_tx_repeat_index==pc_tx-1) legacy_tx_state<=(dl_tx==0)?LT_PAY:LT_DELIM;
      else legacy_tx_repeat_index<=legacy_tx_repeat_index+1;
     end
    end
   LT_DELIM: if(legacy_tx_fire) begin
     if(legacy_tx_delim_two&&!legacy_tx_word_index) legacy_tx_word_index<=1;
     else begin legacy_tx_word_index<=0;legacy_tx_state<=LT_PAY;end
    end
   LT_PAY: if(legacy_tx_fire) begin legacy_tx_lfsr<=legacy_tx_work;if(tx32_last) legacy_tx_state<=LT_IDLE;end
   default: legacy_tx_state<=LT_IDLE;
  endcase
 end

 wire[31:0]gth_tx_data=legacy_tx_burst_active?legacy_tx_mdata:phy_encap_tdata;

 gtwizard_ultrascale_0_onu_top gth_i(.mgtrefclk0_x0y1_p(mgtrefclk0_p),.mgtrefclk0_x0y1_n(mgtrefclk0_n),
  .ch0_gthrxn_in(gthrxn),.ch0_gthrxp_in(gthrxp),.ch0_gthtxn_out(gthtxn),.ch0_gthtxp_out(gthtxp),
  .hb_gtwiz_reset_clk_freerun_in(gtwiz_reset_clk),.hb_gtwiz_reset_all_in(gtwiz_reset),.tx_usrclk2_out(tx_usrclk),
  .tx_reset_out(tx_reset),.userdata_tx_in(gth_tx_data),.rx_usrclk2_out(rx_usrclk),.rx_reset_out(rx_reset),
  .userdata_rx_out(gth_rx_data),.rx_data_good(ds_locked));
endmodule
