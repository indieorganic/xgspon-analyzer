`timescale 1ns/1ps
// ==========================================================================
// System-level bring-up regression: one xgspon_olt_top + one xgspon_onu_top
// (ONU1 only -- a second ONU + combiner mux is a follow-on agent's job)
// talking over the new functional medium model in xgspon_medium_model.sv.
//
// Plays the "PS software" role for BOTH DUTs using the same AXI4-Lite
// (axil_write/axil_read) and AXI4 memory-BFM style already proven in
// olt/tb/tb_xgspon_olt_top.sv and onu/tb/tb_xgspon_onu_top.sv.
//
// Milestone (see /home/harry/.claude/plans/radiant-sauteeing-mochi.md and the
// task brief): downstream-lock + one upstream burst round trip, both ends
// DMA'd through real AXI4-Lite/AXI4 register interfaces -- no hierarchical
// force of protocol data. The only hierarchical technique used anywhere in
// this file is the physical medium wiring itself (mirroring the existing
// dut.gth_i.inject_ds idiom), plus read-only hierarchical clock references
// needed to drive that medium.
//
// Bring-up strategy: get ONU1 to O2_SERIAL_NUMBER (downstream lock + PSBd OC
// profile learned) and admit one discovery/serial-number BWmap grant
// (Alloc-ID 0x3fff, PLOAMu set, DBRu clear) built into frame 1 of
// ds_frame.hex, exactly per doc/XCELIUM_SELF_CHECKING_SIMULATION.md's
// "Activation overlays"/"Two-ONU BWmap" sections and
// sim/.../xgspon_bwmap_allocation.sv's admission rule for O2-3. That is a
// legitimate, real, checkable first milestone per the task brief -- full O5
// operation is explicitly out of scope for this half.
// ==========================================================================

module tb_xgspon_system;

  localparam AW = 40;
  localparam IW = 4;
  localparam string DS_FRAME_HEX =
      "/data/XGS-PON_analyzer/xgspon_analyzer/tb/ds_frame.hex";
  localparam integer FS_FRAME_LEN = 135432;

  // ------------------------------------------------------------------------
  // DMA addressing plan (byte addresses, all AXI4 16-byte aligned)
  // ------------------------------------------------------------------------
  // MAX_FRAMES sizes the combined multi-frame TX buffer: all frames are
  // built up-front and DMA'd into the OLT in ONE continuous TX_START/
  // TX_LENGTH transfer, rather than one TX_START per frame. This was found
  // to matter empirically during Stage A bring-up: xgspon_olt_top's
  // phy_encap_ready_gate (its testbench-accommodation "stall between
  // frames" logic) introduces a real one-cycle gate-close/gate-reopen
  // transient at every re-triggered TX_START, which showed up downstream as
  // a duplicated PSync symbol (C5E51840 transmitted for two cycles instead
  // of one) at the start of the second and later frames -- harmless to an
  // ONU that is already locked (its periodic PSYNC0/PSYNC1 re-validation
  // uses an already-known bit offset and cnt phase), but fatal to a
  // bit_aligner doing a fresh cold search right at that exact boundary
  // (verified empirically: ONU2 joining mid-stream repeatedly found the
  // duplicated first PSync half, then failed ST_VERIFY because the second
  // half landed one cycle later than the FSM's fixed 1-cycle-apart check
  // expects). A single continuous multi-frame DMA transfer keeps tx32_valid
  // asserted continuously across frame boundaries, so the gate never closes
  // and this transient never occurs -- and it is also a more faithful match
  // to sim's own "continuously transmitting OLT" model.
  localparam integer MAX_FRAMES = 10;
  localparam [AW-1:0] OLT_TX_ADDR  = 40'h00_0000;   // combined multi-frame FS buffer
  localparam [AW-1:0] OLT_RX_BASE  = 40'h15_0000;   // captured upstream bursts (slotted)
  localparam integer  US_CAPTURE_SLOT_BYTES = 1024;
  localparam integer  MAX_US_CAPTURES = 20;
  localparam [AW-1:0] ONU1_TX_ADDR = 40'h00_0000;   // upstream payload
  localparam [AW-1:0] ONU1_RX_ADDR = 40'h00_1000;   // legacy DS header monitor (116B, reused per capture)
  localparam [AW-1:0] ONU2_TX_ADDR = 40'h00_0000;   // upstream payload
  localparam [AW-1:0] ONU2_RX_ADDR = 40'h00_1000;   // legacy DS header monitor (116B, reused per capture)
  localparam [31:0] ONU2_VSSN          = 32'h87654321; // matches sim's u_ONU2
  localparam [15:0] ONU2_XGEM_PORT_ID  = 16'h1002;      // matches sim's u_ONU2

  // Second discovery/serial-number grant, placed in frame 2's allocation
  // slot 0 (after ONU1's frame-1 Assign_ONU-ID has already moved ONU1 out
  // of O2-3, so only ONU2 -- still in O2 -- admits it: no collision).
  localparam [15:0] GRANT2_START_TIME = 16'h0000;
  localparam [15:0] GRANT2_SIZE       = 16'd4;

  // Discovery/serial-number grant we splice into frame 1's first allocation
  // slot: Alloc-ID 0x3fff, DBRu=0, PLOAMu=1, StartTime=0, GrantSize=4 (16-byte
  // units -> 16 words -> 64 bytes), FWI=0, BurstProfile=0 (FEC off, default
  // preamble/delimiter on both ends -- see report for why profile 0 sidesteps
  // a bit-position quirk in xgspon_olt_sop_engine's burst_profile capture).
  localparam [13:0] GRANT_ALLOC_ID   = 14'h3fff;
  localparam        GRANT_DBRU       = 1'b0;
  localparam        GRANT_PLOAMU     = 1'b1;
  localparam [15:0] GRANT_START_TIME = 16'h0000;
  localparam [15:0] GRANT_SIZE       = 16'd4;
  localparam        GRANT_FWI        = 1'b0;
  localparam [1:0]  GRANT_PROFILE    = 2'b00;
  localparam integer UPSTREAM_PAYLOAD_WORDS = GRANT_SIZE * 4; // 16 words = 64B
  localparam integer UPSTREAM_PAYLOAD_BYTES = UPSTREAM_PAYLOAD_WORDS * 4;
  localparam integer DS_HEADER_WORDS = 1 + (8*2) + (1*12); // HLend+8 allocs+1 PLOAM = 29
  localparam integer DS_HEADER_BYTES = DS_HEADER_WORDS * 4; // 116

  // ------------------------------------------------------------------------
  // Clocks / resets (shared PS-side domain for both DUTs; each DUT's own
  // gth_i free-runs its own tx_usrclk/rx_usrclk independently, per the
  // medium model's documented simplification)
  // ------------------------------------------------------------------------
  reg axi_aclk = 0, axi_aresetn = 0, gtwiz_reset_clk = 0, gtwiz_reset = 1;
  always #2.5 axi_aclk = ~axi_aclk;
  always #2   gtwiz_reset_clk = ~gtwiz_reset_clk;

  integer errors = 0;

  // ==========================================================================
  // OLT DUT + AXI4-Lite/AXI4 BFM
  // ==========================================================================
  reg  [11:0] olt_awaddr=0, olt_araddr=0; reg olt_awvalid=0, olt_arvalid=0;
  wire olt_awready, olt_arready;
  reg  [31:0] olt_wdata=0; reg [3:0] olt_wstrb=0; reg olt_wvalid=0; wire olt_wready;
  wire [1:0]  olt_bresp, olt_rresp; wire olt_bvalid, olt_rvalid;
  reg olt_bready=1, olt_rready=1; wire [31:0] olt_rdata; wire olt_irq;

  wire [IW-1:0] olt_mid_awid, olt_mid_arid; wire [AW-1:0] olt_ma_awaddr, olt_ma_araddr;
  wire [7:0] olt_ma_awlen, olt_ma_arlen; wire [2:0] olt_ma_awsize, olt_ma_arsize;
  wire [1:0] olt_ma_awburst, olt_ma_arburst; wire olt_ma_awvalid, olt_ma_arvalid;
  reg  olt_ma_awready=0, olt_ma_arready=0;
  wire [127:0] olt_ma_wdata; wire [15:0] olt_ma_wstrb; wire olt_ma_wlast, olt_ma_wvalid;
  reg  olt_ma_wready=0; reg [IW-1:0] olt_ma_bid=1, olt_ma_rid=0; reg [1:0] olt_ma_bresp=0, olt_ma_rresp=0;
  reg  olt_ma_bvalid=0; wire olt_ma_bready; reg [127:0] olt_ma_rdata=0; reg olt_ma_rlast=0, olt_ma_rvalid=0;
  wire olt_ma_rready;
  wire olt_gthtxn, olt_gthtxp;
  wire [3:0] olt_awcache, olt_arcache, olt_awqos, olt_arqos; wire [2:0] olt_awprot, olt_arprot;

  // 1.5MB models the OLT's whole reachable PS address space for this test:
  // OLT_TX_ADDR holds up to MAX_FRAMES*FS_FRAME_LEN of combined multi-frame
  // FS payload (1,354,320B for 10 frames), OLT_RX_BASE holds up to
  // MAX_US_CAPTURES separately-addressed captured-upstream-burst slots.
  byte unsigned olt_mem[0:1572863];
  byte unsigned onu1_mem[0:65535];
  byte unsigned onu2_mem[0:65535];
  byte unsigned ds_frame_raw[0:FS_FRAME_LEN-1];
  byte unsigned ds_frame_final[0:FS_FRAME_LEN-1];

  xgspon_olt_top #(.AXI_ADDR_WIDTH(AW), .AXI_ID_WIDTH(IW)) dut_olt (
    .axi_aclk(axi_aclk), .axi_aresetn(axi_aresetn),
    .gtwiz_reset_clk(gtwiz_reset_clk), .gtwiz_reset(gtwiz_reset),
    .mgtrefclk0_p(1'b0), .mgtrefclk0_n(1'b1), .gthrxn(1'b0), .gthrxp(1'b1),
    .gthtxn(olt_gthtxn), .gthtxp(olt_gthtxp), .irq(olt_irq),
    .s_axil_awaddr(olt_awaddr), .s_axil_awvalid(olt_awvalid), .s_axil_awready(olt_awready),
    .s_axil_wdata(olt_wdata), .s_axil_wstrb(olt_wstrb), .s_axil_wvalid(olt_wvalid), .s_axil_wready(olt_wready),
    .s_axil_bresp(olt_bresp), .s_axil_bvalid(olt_bvalid), .s_axil_bready(olt_bready),
    .s_axil_araddr(olt_araddr), .s_axil_arvalid(olt_arvalid), .s_axil_arready(olt_arready),
    .s_axil_rdata(olt_rdata), .s_axil_rresp(olt_rresp), .s_axil_rvalid(olt_rvalid), .s_axil_rready(olt_rready),
    .m_axi_awid(olt_mid_awid), .m_axi_awaddr(olt_ma_awaddr), .m_axi_awlen(olt_ma_awlen), .m_axi_awsize(olt_ma_awsize),
    .m_axi_awburst(olt_ma_awburst), .m_axi_awvalid(olt_ma_awvalid), .m_axi_awready(olt_ma_awready),
    .m_axi_wdata(olt_ma_wdata), .m_axi_wstrb(olt_ma_wstrb), .m_axi_wlast(olt_ma_wlast),
    .m_axi_wvalid(olt_ma_wvalid), .m_axi_wready(olt_ma_wready),
    .m_axi_bid(olt_ma_bid), .m_axi_bresp(olt_ma_bresp), .m_axi_bvalid(olt_ma_bvalid), .m_axi_bready(olt_ma_bready),
    .m_axi_arid(olt_mid_arid), .m_axi_araddr(olt_ma_araddr), .m_axi_arlen(olt_ma_arlen), .m_axi_arsize(olt_ma_arsize),
    .m_axi_arburst(olt_ma_arburst), .m_axi_arvalid(olt_ma_arvalid), .m_axi_arready(olt_ma_arready),
    .m_axi_rid(olt_ma_rid), .m_axi_rdata(olt_ma_rdata), .m_axi_rresp(olt_ma_rresp), .m_axi_rlast(olt_ma_rlast),
    .m_axi_rvalid(olt_ma_rvalid), .m_axi_rready(olt_ma_rready),
    .m_axi_awcache(olt_awcache), .m_axi_awprot(olt_awprot), .m_axi_awqos(olt_awqos),
    .m_axi_arcache(olt_arcache), .m_axi_arprot(olt_arprot), .m_axi_arqos(olt_arqos));

  task automatic olt_axil_write(input [11:0] address, input [31:0] value);
    begin
      @(posedge axi_aclk); olt_awaddr<=address; olt_wdata<=value; olt_wstrb<=4'hf; olt_awvalid<=1; olt_wvalid<=1;
      while(!(olt_awready && olt_wready)) @(posedge axi_aclk);
      @(posedge axi_aclk); olt_awvalid<=0; olt_wvalid<=0;
      while(!olt_bvalid) @(posedge axi_aclk);
      if (olt_bresp != 0) begin $error("OLT AXIL write error at %h", address); errors++; end
    end
  endtask
  task automatic olt_axil_read(input [11:0] address, output [31:0] value);
    begin
      @(posedge axi_aclk); olt_araddr<=address; olt_arvalid<=1;
      while(!olt_arready) @(posedge axi_aclk);
      @(posedge axi_aclk); olt_arvalid<=0;
      while(!olt_rvalid) @(posedge axi_aclk); value=olt_rdata;
      if (olt_rresp != 0) begin $error("OLT AXIL read error at %h", address); errors++; end
    end
  endtask

  reg olt_read_active=0; integer olt_read_addr, olt_read_count, olt_read_len;
  reg olt_write_active=0; integer olt_write_addr, olt_write_count, olt_write_len, oj;
  always @(posedge axi_aclk) begin
    olt_ma_arready <= !olt_read_active && !olt_ma_rvalid;
    if (olt_ma_arvalid && olt_ma_arready) begin
      olt_read_active<=1; olt_read_addr<=olt_ma_araddr; olt_read_count<=0; olt_read_len<=olt_ma_arlen;
    end
    if (olt_read_active && !olt_ma_rvalid) begin
      for (oj=0; oj<16; oj++) olt_ma_rdata[oj*8+:8] <= olt_mem[olt_read_addr+oj];
      olt_ma_rlast <= (olt_read_count==olt_read_len); olt_ma_rvalid<=1;
    end
    if (olt_ma_rvalid && olt_ma_rready) begin
      olt_ma_rvalid<=0;
      if (olt_ma_rlast) olt_read_active<=0;
      else begin olt_read_addr<=olt_read_addr+16; olt_read_count<=olt_read_count+1; end
    end
    olt_ma_awready <= !olt_write_active && !olt_ma_bvalid;
    if (olt_ma_awvalid && olt_ma_awready) begin
      olt_write_active<=1; olt_write_addr<=olt_ma_awaddr; olt_write_count<=0; olt_write_len<=olt_ma_awlen;
    end
    olt_ma_wready <= olt_write_active;
    if (olt_ma_wvalid && olt_ma_wready) begin
      for (oj=0; oj<16; oj++) if (olt_ma_wstrb[oj]) olt_mem[olt_write_addr+oj] <= olt_ma_wdata[oj*8+:8];
      if (olt_ma_wlast) begin
        if (olt_write_count != olt_write_len) begin $error("OLT: early WLAST"); errors++; end
        olt_write_active<=0; olt_ma_bvalid<=1;
      end else begin olt_write_addr<=olt_write_addr+16; olt_write_count<=olt_write_count+1; end
    end
    if (olt_ma_bvalid && olt_ma_bready) olt_ma_bvalid<=0;
  end
  assign olt_ma_bready = 1'b1;

  // ==========================================================================
  // ONU1 DUT + AXI4-Lite/AXI4 BFM
  // ==========================================================================
  reg  [11:0] onu1_awaddr=0, onu1_araddr=0; reg onu1_awvalid=0, onu1_arvalid=0;
  wire onu1_awready, onu1_arready;
  reg  [31:0] onu1_wdata=0; reg [3:0] onu1_wstrb=0; reg onu1_wvalid=0; wire onu1_wready;
  wire [1:0]  onu1_bresp, onu1_rresp; wire onu1_bvalid, onu1_rvalid;
  reg onu1_bready=1, onu1_rready=1; wire [31:0] onu1_rdata; wire onu1_irq;

  wire [IW-1:0] onu1_mid_awid, onu1_mid_arid; wire [AW-1:0] onu1_ma_awaddr, onu1_ma_araddr;
  wire [7:0] onu1_ma_awlen, onu1_ma_arlen; wire [2:0] onu1_ma_awsize, onu1_ma_arsize;
  wire [1:0] onu1_ma_awburst, onu1_ma_arburst; wire onu1_ma_awvalid, onu1_ma_arvalid;
  reg  onu1_ma_awready=0, onu1_ma_arready=0;
  wire [127:0] onu1_ma_wdata; wire [15:0] onu1_ma_wstrb; wire onu1_ma_wlast, onu1_ma_wvalid;
  reg  onu1_ma_wready=0; reg [IW-1:0] onu1_ma_bid=1, onu1_ma_rid=0; reg [1:0] onu1_ma_bresp=0, onu1_ma_rresp=0;
  reg  onu1_ma_bvalid=0; wire onu1_ma_bready; reg [127:0] onu1_ma_rdata=0; reg onu1_ma_rlast=0, onu1_ma_rvalid=0;
  wire onu1_ma_rready;
  wire onu1_gthtxn, onu1_gthtxp;
  wire [3:0] onu1_awcache, onu1_arcache, onu1_awqos, onu1_arqos; wire [2:0] onu1_awprot, onu1_arprot;

  xgspon_onu_top #(.AXI_ADDR_WIDTH(AW), .AXI_ID_WIDTH(IW), .LEGACY_TX_FALLBACK(0)) dut_onu1 (
    .axi_aclk(axi_aclk), .axi_aresetn(axi_aresetn),
    .gtwiz_reset_clk(gtwiz_reset_clk), .gtwiz_reset(gtwiz_reset),
    .mgtrefclk0_p(1'b0), .mgtrefclk0_n(1'b1), .gthrxn(1'b0), .gthrxp(1'b1),
    .gthtxn(onu1_gthtxn), .gthtxp(onu1_gthtxp), .irq(onu1_irq),
    .s_axil_awaddr(onu1_awaddr), .s_axil_awvalid(onu1_awvalid), .s_axil_awready(onu1_awready),
    .s_axil_wdata(onu1_wdata), .s_axil_wstrb(onu1_wstrb), .s_axil_wvalid(onu1_wvalid), .s_axil_wready(onu1_wready),
    .s_axil_bresp(onu1_bresp), .s_axil_bvalid(onu1_bvalid), .s_axil_bready(onu1_bready),
    .s_axil_araddr(onu1_araddr), .s_axil_arvalid(onu1_arvalid), .s_axil_arready(onu1_arready),
    .s_axil_rdata(onu1_rdata), .s_axil_rresp(onu1_rresp), .s_axil_rvalid(onu1_rvalid), .s_axil_rready(onu1_rready),
    .m_axi_awid(onu1_mid_awid), .m_axi_awaddr(onu1_ma_awaddr), .m_axi_awlen(onu1_ma_awlen), .m_axi_awsize(onu1_ma_awsize),
    .m_axi_awburst(onu1_ma_awburst), .m_axi_awvalid(onu1_ma_awvalid), .m_axi_awready(onu1_ma_awready),
    .m_axi_wdata(onu1_ma_wdata), .m_axi_wstrb(onu1_ma_wstrb), .m_axi_wlast(onu1_ma_wlast),
    .m_axi_wvalid(onu1_ma_wvalid), .m_axi_wready(onu1_ma_wready),
    .m_axi_bid(onu1_ma_bid), .m_axi_bresp(onu1_ma_bresp), .m_axi_bvalid(onu1_ma_bvalid), .m_axi_bready(onu1_ma_bready),
    .m_axi_arid(onu1_mid_arid), .m_axi_araddr(onu1_ma_araddr), .m_axi_arlen(onu1_ma_arlen), .m_axi_arsize(onu1_ma_arsize),
    .m_axi_arburst(onu1_ma_arburst), .m_axi_arvalid(onu1_ma_arvalid), .m_axi_arready(onu1_ma_arready),
    .m_axi_rid(onu1_ma_rid), .m_axi_rdata(onu1_ma_rdata), .m_axi_rresp(onu1_ma_rresp), .m_axi_rlast(onu1_ma_rlast),
    .m_axi_rvalid(onu1_ma_rvalid), .m_axi_rready(onu1_ma_rready),
    .m_axi_awcache(onu1_awcache), .m_axi_awprot(onu1_awprot), .m_axi_awqos(onu1_awqos),
    .m_axi_arcache(onu1_arcache), .m_axi_arprot(onu1_arprot), .m_axi_arqos(onu1_arqos));

  task automatic onu1_axil_write(input [11:0] address, input [31:0] value);
    begin
      @(posedge axi_aclk); onu1_awaddr<=address; onu1_wdata<=value; onu1_wstrb<=4'hf; onu1_awvalid<=1; onu1_wvalid<=1;
      while(!(onu1_awready && onu1_wready)) @(posedge axi_aclk);
      @(posedge axi_aclk); onu1_awvalid<=0; onu1_wvalid<=0;
      while(!onu1_bvalid) @(posedge axi_aclk);
      if (onu1_bresp != 0) begin $error("ONU1 AXIL write error at %h", address); errors++; end
    end
  endtask
  task automatic onu1_axil_read(input [11:0] address, output [31:0] value);
    begin
      @(posedge axi_aclk); onu1_araddr<=address; onu1_arvalid<=1;
      while(!onu1_arready) @(posedge axi_aclk);
      @(posedge axi_aclk); onu1_arvalid<=0;
      while(!onu1_rvalid) @(posedge axi_aclk); value=onu1_rdata;
      if (onu1_rresp != 0) begin $error("ONU1 AXIL read error at %h", address); errors++; end
    end
  endtask

  reg onu1_read_active=0; integer onu1_read_addr, onu1_read_count, onu1_read_len;
  reg onu1_write_active=0; integer onu1_write_addr, onu1_write_count, onu1_write_len, nj;
  always @(posedge axi_aclk) begin
    onu1_ma_arready <= !onu1_read_active && !onu1_ma_rvalid;
    if (onu1_ma_arvalid && onu1_ma_arready) begin
      onu1_read_active<=1; onu1_read_addr<=onu1_ma_araddr; onu1_read_count<=0; onu1_read_len<=onu1_ma_arlen;
    end
    if (onu1_read_active && !onu1_ma_rvalid) begin
      for (nj=0; nj<16; nj++) onu1_ma_rdata[nj*8+:8] <= onu1_mem[onu1_read_addr+nj];
      onu1_ma_rlast <= (onu1_read_count==onu1_read_len); onu1_ma_rvalid<=1;
    end
    if (onu1_ma_rvalid && onu1_ma_rready) begin
      onu1_ma_rvalid<=0;
      if (onu1_ma_rlast) onu1_read_active<=0;
      else begin onu1_read_addr<=onu1_read_addr+16; onu1_read_count<=onu1_read_count+1; end
    end
    onu1_ma_awready <= !onu1_write_active && !onu1_ma_bvalid;
    if (onu1_ma_awvalid && onu1_ma_awready) begin
      onu1_write_active<=1; onu1_write_addr<=onu1_ma_awaddr; onu1_write_count<=0; onu1_write_len<=onu1_ma_awlen;
    end
    onu1_ma_wready <= onu1_write_active;
    if (onu1_ma_wvalid && onu1_ma_wready) begin
      for (nj=0; nj<16; nj++) if (onu1_ma_wstrb[nj]) onu1_mem[onu1_write_addr+nj] <= onu1_ma_wdata[nj*8+:8];
      if (onu1_ma_wlast) begin
        if (onu1_write_count != onu1_write_len) begin $error("ONU1: early WLAST"); errors++; end
        onu1_write_active<=0; onu1_ma_bvalid<=1;
      end else begin onu1_write_addr<=onu1_write_addr+16; onu1_write_count<=onu1_write_count+1; end
    end
    if (onu1_ma_bvalid && onu1_ma_bready) onu1_ma_bvalid<=0;
  end
  assign onu1_ma_bready = 1'b1;

  // ==========================================================================
  // ONU2 DUT + AXI4-Lite/AXI4 BFM (mirrors the ONU1 block above verbatim).
  // Distinct identity (VSSN 0x87654321, XGEM Port-ID 0x1002) is provisioned
  // at runtime over AXI-Lite in the stimulus below -- matching
  // sim/srcs/rtl/xil_defaultlib/tb_xgspon_analyzer.sv's u_ONU2 instantiation
  // parameters, just via register writes instead of compile-time parameters
  // (this core is one shared RTL image per onu/rtl's own documented design).
  // ==========================================================================
  reg  [11:0] onu2_awaddr=0, onu2_araddr=0; reg onu2_awvalid=0, onu2_arvalid=0;
  wire onu2_awready, onu2_arready;
  reg  [31:0] onu2_wdata=0; reg [3:0] onu2_wstrb=0; reg onu2_wvalid=0; wire onu2_wready;
  wire [1:0]  onu2_bresp, onu2_rresp; wire onu2_bvalid, onu2_rvalid;
  reg onu2_bready=1, onu2_rready=1; wire [31:0] onu2_rdata; wire onu2_irq;

  wire [IW-1:0] onu2_mid_awid, onu2_mid_arid; wire [AW-1:0] onu2_ma_awaddr, onu2_ma_araddr;
  wire [7:0] onu2_ma_awlen, onu2_ma_arlen; wire [2:0] onu2_ma_awsize, onu2_ma_arsize;
  wire [1:0] onu2_ma_awburst, onu2_ma_arburst; wire onu2_ma_awvalid, onu2_ma_arvalid;
  reg  onu2_ma_awready=0, onu2_ma_arready=0;
  wire [127:0] onu2_ma_wdata; wire [15:0] onu2_ma_wstrb; wire onu2_ma_wlast, onu2_ma_wvalid;
  reg  onu2_ma_wready=0; reg [IW-1:0] onu2_ma_bid=1, onu2_ma_rid=0; reg [1:0] onu2_ma_bresp=0, onu2_ma_rresp=0;
  reg  onu2_ma_bvalid=0; wire onu2_ma_bready; reg [127:0] onu2_ma_rdata=0; reg onu2_ma_rlast=0, onu2_ma_rvalid=0;
  wire onu2_ma_rready;
  wire onu2_gthtxn, onu2_gthtxp;
  wire [3:0] onu2_awcache, onu2_arcache, onu2_awqos, onu2_arqos; wire [2:0] onu2_awprot, onu2_arprot;

  xgspon_onu_top #(.AXI_ADDR_WIDTH(AW), .AXI_ID_WIDTH(IW), .LEGACY_TX_FALLBACK(0)) dut_onu2 (
    .axi_aclk(axi_aclk), .axi_aresetn(axi_aresetn),
    .gtwiz_reset_clk(gtwiz_reset_clk), .gtwiz_reset(gtwiz_reset),
    .mgtrefclk0_p(1'b0), .mgtrefclk0_n(1'b1), .gthrxn(1'b0), .gthrxp(1'b1),
    .gthtxn(onu2_gthtxn), .gthtxp(onu2_gthtxp), .irq(onu2_irq),
    .s_axil_awaddr(onu2_awaddr), .s_axil_awvalid(onu2_awvalid), .s_axil_awready(onu2_awready),
    .s_axil_wdata(onu2_wdata), .s_axil_wstrb(onu2_wstrb), .s_axil_wvalid(onu2_wvalid), .s_axil_wready(onu2_wready),
    .s_axil_bresp(onu2_bresp), .s_axil_bvalid(onu2_bvalid), .s_axil_bready(onu2_bready),
    .s_axil_araddr(onu2_araddr), .s_axil_arvalid(onu2_arvalid), .s_axil_arready(onu2_arready),
    .s_axil_rdata(onu2_rdata), .s_axil_rresp(onu2_rresp), .s_axil_rvalid(onu2_rvalid), .s_axil_rready(onu2_rready),
    .m_axi_awid(onu2_mid_awid), .m_axi_awaddr(onu2_ma_awaddr), .m_axi_awlen(onu2_ma_awlen), .m_axi_awsize(onu2_ma_awsize),
    .m_axi_awburst(onu2_ma_awburst), .m_axi_awvalid(onu2_ma_awvalid), .m_axi_awready(onu2_ma_awready),
    .m_axi_wdata(onu2_ma_wdata), .m_axi_wstrb(onu2_ma_wstrb), .m_axi_wlast(onu2_ma_wlast),
    .m_axi_wvalid(onu2_ma_wvalid), .m_axi_wready(onu2_ma_wready),
    .m_axi_bid(onu2_ma_bid), .m_axi_bresp(onu2_ma_bresp), .m_axi_bvalid(onu2_ma_bvalid), .m_axi_bready(onu2_ma_bready),
    .m_axi_arid(onu2_mid_arid), .m_axi_araddr(onu2_ma_araddr), .m_axi_arlen(onu2_ma_arlen), .m_axi_arsize(onu2_ma_arsize),
    .m_axi_arburst(onu2_ma_arburst), .m_axi_arvalid(onu2_ma_arvalid), .m_axi_arready(onu2_ma_arready),
    .m_axi_rid(onu2_ma_rid), .m_axi_rdata(onu2_ma_rdata), .m_axi_rresp(onu2_ma_rresp), .m_axi_rlast(onu2_ma_rlast),
    .m_axi_rvalid(onu2_ma_rvalid), .m_axi_rready(onu2_ma_rready),
    .m_axi_awcache(onu2_awcache), .m_axi_awprot(onu2_awprot), .m_axi_awqos(onu2_awqos),
    .m_axi_arcache(onu2_arcache), .m_axi_arprot(onu2_arprot), .m_axi_arqos(onu2_arqos));

  task automatic onu2_axil_write(input [11:0] address, input [31:0] value);
    begin
      @(posedge axi_aclk); onu2_awaddr<=address; onu2_wdata<=value; onu2_wstrb<=4'hf; onu2_awvalid<=1; onu2_wvalid<=1;
      while(!(onu2_awready && onu2_wready)) @(posedge axi_aclk);
      @(posedge axi_aclk); onu2_awvalid<=0; onu2_wvalid<=0;
      while(!onu2_bvalid) @(posedge axi_aclk);
      if (onu2_bresp != 0) begin $error("ONU2 AXIL write error at %h", address); errors++; end
    end
  endtask
  task automatic onu2_axil_read(input [11:0] address, output [31:0] value);
    begin
      @(posedge axi_aclk); onu2_araddr<=address; onu2_arvalid<=1;
      while(!onu2_arready) @(posedge axi_aclk);
      @(posedge axi_aclk); onu2_arvalid<=0;
      while(!onu2_rvalid) @(posedge axi_aclk); value=onu2_rdata;
      if (onu2_rresp != 0) begin $error("ONU2 AXIL read error at %h", address); errors++; end
    end
  endtask

  reg onu2_read_active=0; integer onu2_read_addr, onu2_read_count, onu2_read_len;
  reg onu2_write_active=0; integer onu2_write_addr, onu2_write_count, onu2_write_len, pj;
  always @(posedge axi_aclk) begin
    onu2_ma_arready <= !onu2_read_active && !onu2_ma_rvalid;
    if (onu2_ma_arvalid && onu2_ma_arready) begin
      onu2_read_active<=1; onu2_read_addr<=onu2_ma_araddr; onu2_read_count<=0; onu2_read_len<=onu2_ma_arlen;
    end
    if (onu2_read_active && !onu2_ma_rvalid) begin
      for (pj=0; pj<16; pj++) onu2_ma_rdata[pj*8+:8] <= onu2_mem[onu2_read_addr+pj];
      onu2_ma_rlast <= (onu2_read_count==onu2_read_len); onu2_ma_rvalid<=1;
    end
    if (onu2_ma_rvalid && onu2_ma_rready) begin
      onu2_ma_rvalid<=0;
      if (onu2_ma_rlast) onu2_read_active<=0;
      else begin onu2_read_addr<=onu2_read_addr+16; onu2_read_count<=onu2_read_count+1; end
    end
    onu2_ma_awready <= !onu2_write_active && !onu2_ma_bvalid;
    if (onu2_ma_awvalid && onu2_ma_awready) begin
      onu2_write_active<=1; onu2_write_addr<=onu2_ma_awaddr; onu2_write_count<=0; onu2_write_len<=onu2_ma_awlen;
    end
    onu2_ma_wready <= onu2_write_active;
    if (onu2_ma_wvalid && onu2_ma_wready) begin
      for (pj=0; pj<16; pj++) if (onu2_ma_wstrb[pj]) onu2_mem[onu2_write_addr+pj] <= onu2_ma_wdata[pj*8+:8];
      if (onu2_ma_wlast) begin
        if (onu2_write_count != onu2_write_len) begin $error("ONU2: early WLAST"); errors++; end
        onu2_write_active<=0; onu2_ma_bvalid<=1;
      end else begin onu2_write_addr<=onu2_write_addr+16; onu2_write_count<=onu2_write_count+1; end
    end
    if (onu2_ma_bvalid && onu2_ma_bready) onu2_ma_bvalid<=0;
  end
  assign onu2_ma_bready = 1'b1;

  // ==========================================================================
  // Analyzer DUT (xgspon_ana_top) + AXI4-Lite/AXI4 write-only BFM (DS + US).
  // Passive listener: RX-only, never transmits (no gthtxn/gthtxp at its
  // boundary), no AXI4 read channel (m_axi_ds_*/m_axi_us_* are write-only
  // masters -- see ana/doc/XGSPON_ANALYZER_FPGA_CORE.md). The write-only BFM
  // shape below is adapted directly from ana/tb/tb_xgspon_ana_top.sv's own
  // ds_write_active/us_write_active blocks (the exact same pattern that
  // core's own standalone regression already proved), just targeting
  // dedicated ana_ds_mem/ana_us_mem arrays instead of that testbench's
  // single shared memory[].
  // ==========================================================================
  reg  [11:0] ana_awaddr=0, ana_araddr=0; reg ana_awvalid=0, ana_arvalid=0;
  wire ana_awready, ana_arready;
  reg  [31:0] ana_wdata=0; reg [3:0] ana_wstrb=0; reg ana_wvalid=0; wire ana_wready;
  wire [1:0]  ana_bresp, ana_rresp; wire ana_bvalid, ana_rvalid;
  reg ana_bready=1, ana_rready=1; wire [31:0] ana_rdata; wire ana_irq;

  wire [IW-1:0] ana_ds_awid; wire [AW-1:0] ana_ds_awaddr; wire [7:0] ana_ds_awlen; wire [2:0] ana_ds_awsize;
  wire [1:0] ana_ds_awburst; wire ana_ds_awvalid; reg ana_ds_awready=0;
  wire [127:0] ana_ds_wdata; wire [15:0] ana_ds_wstrb; wire ana_ds_wlast, ana_ds_wvalid; reg ana_ds_wready=0;
  reg [IW-1:0] ana_ds_bid=1; reg [1:0] ana_ds_bresp=0; reg ana_ds_bvalid=0; wire ana_ds_bready;
  wire [3:0] ana_ds_awcache; wire [2:0] ana_ds_awprot; wire [3:0] ana_ds_awqos;

  wire [IW-1:0] ana_us_awid; wire [AW-1:0] ana_us_awaddr; wire [7:0] ana_us_awlen; wire [2:0] ana_us_awsize;
  wire [1:0] ana_us_awburst; wire ana_us_awvalid; reg ana_us_awready=0;
  wire [127:0] ana_us_wdata; wire [15:0] ana_us_wstrb; wire ana_us_wlast, ana_us_wvalid; reg ana_us_wready=0;
  reg [IW-1:0] ana_us_bid=1; reg [1:0] ana_us_bresp=0; reg ana_us_bvalid=0; wire ana_us_bready;
  wire [3:0] ana_us_awcache; wire [2:0] ana_us_awprot; wire [3:0] ana_us_awqos;

  byte unsigned ana_ds_mem[0:4095];
  byte unsigned ana_us_mem[0:4095];

  xgspon_ana_top #(.AXI_ADDR_WIDTH(AW), .AXI_ID_WIDTH(IW)) dut_ana (
    .axi_aclk(axi_aclk), .axi_aresetn(axi_aresetn),
    .gtwiz_reset_clk(gtwiz_reset_clk), .gtwiz_reset(gtwiz_reset),
    .mgtrefclk0_ds_p(1'b0), .mgtrefclk0_ds_n(1'b1), .ds_gthrxn(1'b0), .ds_gthrxp(1'b1),
    .mgtrefclk0_us_p(1'b0), .mgtrefclk0_us_n(1'b1), .us_gthrxn(1'b0), .us_gthrxp(1'b1),
    .irq(ana_irq),
    .s_axil_awaddr(ana_awaddr), .s_axil_awvalid(ana_awvalid), .s_axil_awready(ana_awready),
    .s_axil_wdata(ana_wdata), .s_axil_wstrb(ana_wstrb), .s_axil_wvalid(ana_wvalid), .s_axil_wready(ana_wready),
    .s_axil_bresp(ana_bresp), .s_axil_bvalid(ana_bvalid), .s_axil_bready(ana_bready),
    .s_axil_araddr(ana_araddr), .s_axil_arvalid(ana_arvalid), .s_axil_arready(ana_arready),
    .s_axil_rdata(ana_rdata), .s_axil_rresp(ana_rresp), .s_axil_rvalid(ana_rvalid), .s_axil_rready(ana_rready),
    .m_axi_ds_awid(ana_ds_awid), .m_axi_ds_awaddr(ana_ds_awaddr), .m_axi_ds_awlen(ana_ds_awlen), .m_axi_ds_awsize(ana_ds_awsize),
    .m_axi_ds_awburst(ana_ds_awburst), .m_axi_ds_awvalid(ana_ds_awvalid), .m_axi_ds_awready(ana_ds_awready),
    .m_axi_ds_wdata(ana_ds_wdata), .m_axi_ds_wstrb(ana_ds_wstrb), .m_axi_ds_wlast(ana_ds_wlast),
    .m_axi_ds_wvalid(ana_ds_wvalid), .m_axi_ds_wready(ana_ds_wready),
    .m_axi_ds_bid(ana_ds_bid), .m_axi_ds_bresp(ana_ds_bresp), .m_axi_ds_bvalid(ana_ds_bvalid), .m_axi_ds_bready(ana_ds_bready),
    .m_axi_ds_awcache(ana_ds_awcache), .m_axi_ds_awprot(ana_ds_awprot), .m_axi_ds_awqos(ana_ds_awqos),
    .m_axi_us_awid(ana_us_awid), .m_axi_us_awaddr(ana_us_awaddr), .m_axi_us_awlen(ana_us_awlen), .m_axi_us_awsize(ana_us_awsize),
    .m_axi_us_awburst(ana_us_awburst), .m_axi_us_awvalid(ana_us_awvalid), .m_axi_us_awready(ana_us_awready),
    .m_axi_us_wdata(ana_us_wdata), .m_axi_us_wstrb(ana_us_wstrb), .m_axi_us_wlast(ana_us_wlast),
    .m_axi_us_wvalid(ana_us_wvalid), .m_axi_us_wready(ana_us_wready),
    .m_axi_us_bid(ana_us_bid), .m_axi_us_bresp(ana_us_bresp), .m_axi_us_bvalid(ana_us_bvalid), .m_axi_us_bready(ana_us_bready),
    .m_axi_us_awcache(ana_us_awcache), .m_axi_us_awprot(ana_us_awprot), .m_axi_us_awqos(ana_us_awqos));

  task automatic ana_axil_write(input [11:0] address, input [31:0] value);
    begin
      @(posedge axi_aclk); ana_awaddr<=address; ana_wdata<=value; ana_wstrb<=4'hf; ana_awvalid<=1; ana_wvalid<=1;
      while(!(ana_awready && ana_wready)) @(posedge axi_aclk);
      @(posedge axi_aclk); ana_awvalid<=0; ana_wvalid<=0;
      while(!ana_bvalid) @(posedge axi_aclk);
      if (ana_bresp != 0) begin $error("ANA AXIL write error at %h", address); errors++; end
    end
  endtask
  task automatic ana_axil_read(input [11:0] address, output [31:0] value);
    begin
      @(posedge axi_aclk); ana_araddr<=address; ana_arvalid<=1;
      while(!ana_arready) @(posedge axi_aclk);
      @(posedge axi_aclk); ana_arvalid<=0;
      while(!ana_rvalid) @(posedge axi_aclk); value=ana_rdata;
      if (ana_rresp != 0) begin $error("ANA AXIL read error at %h", address); errors++; end
    end
  endtask

  reg ana_ds_write_active=0; integer ana_ds_write_addr, ana_ds_write_count, ana_ds_write_len, adj;
  always @(posedge axi_aclk) begin
    ana_ds_awready <= !ana_ds_write_active && !ana_ds_bvalid;
    if (ana_ds_awvalid && ana_ds_awready) begin
      ana_ds_write_active<=1; ana_ds_write_addr<=ana_ds_awaddr; ana_ds_write_count<=0; ana_ds_write_len<=ana_ds_awlen;
    end
    ana_ds_wready <= ana_ds_write_active;
    if (ana_ds_wvalid && ana_ds_wready) begin
      for (adj=0; adj<16; adj=adj+1) if (ana_ds_wstrb[adj]) ana_ds_mem[ana_ds_write_addr+adj] <= ana_ds_wdata[adj*8+:8];
      if (ana_ds_wlast) begin
        if (ana_ds_write_count != ana_ds_write_len) begin $error("ANA DS: early WLAST"); errors++; end
        ana_ds_write_active<=0; ana_ds_bvalid<=1;
      end else begin ana_ds_write_addr<=ana_ds_write_addr+16; ana_ds_write_count<=ana_ds_write_count+1; end
    end
    if (ana_ds_bvalid && ana_ds_bready) ana_ds_bvalid<=0;
  end
  assign ana_ds_bready = 1'b1;

  reg ana_us_write_active=0; integer ana_us_write_addr, ana_us_write_count, ana_us_write_len, auj;
  always @(posedge axi_aclk) begin
    ana_us_awready <= !ana_us_write_active && !ana_us_bvalid;
    if (ana_us_awvalid && ana_us_awready) begin
      ana_us_write_active<=1; ana_us_write_addr<=ana_us_awaddr; ana_us_write_count<=0; ana_us_write_len<=ana_us_awlen;
    end
    ana_us_wready <= ana_us_write_active;
    if (ana_us_wvalid && ana_us_wready) begin
      for (auj=0; auj<16; auj=auj+1) if (ana_us_wstrb[auj]) ana_us_mem[ana_us_write_addr+auj] <= ana_us_wdata[auj*8+:8];
      if (ana_us_wlast) begin
        if (ana_us_write_count != ana_us_write_len) begin $error("ANA US: early WLAST"); errors++; end
        ana_us_write_active<=0; ana_us_bvalid<=1;
      end else begin ana_us_write_addr<=ana_us_write_addr+16; ana_us_write_count<=ana_us_write_count+1; end
    end
    if (ana_us_bvalid && ana_us_bready) ana_us_bvalid<=0;
  end
  assign ana_us_bready = 1'b1;

  // ==========================================================================
  // Medium: word-level pass-through via hierarchical procedural assignment.
  // Downstream is a broadcast tap: the OLT's transmitted word fans out to
  // both ONU1's and ONU2's rx_usrclk2_out-sampled userdata_rx_out (each ONU
  // free-runs its own independent rx_usrclk2, so each gets its own sampled
  // copy of the same source word).
  //
  // Upstream is an explicit optical-combiner mux, porting the exact
  // arbitration behavior documented in doc/XCELIUM_SELF_CHECKING_SIMULATION.md
  // ("Topology") and implemented in
  // sim/srcs/rtl/xil_defaultlib/tb_xgspon_analyzer.sv (onu1_burst_active/
  // onu2_burst_active/onu2_mux_hold/onu2_mux_release_count): ONU1 is the
  // default idle source; ONU2's burst-valid window (phy_encap_tvalid) steals
  // the medium and is held selected for 16 gtwiz_reset_clk cycles after its
  // valid window drops (so the modeled GTH serialization pipeline can drain
  // the tail of ONU2's burst before the medium snaps back to ONU1), and a
  // simultaneous-valid-window overlap is flagged as a real collision error.
  // gtwiz_reset_clk is the shared 250 MHz reset-domain clock common to every
  // instance's gth_i, matching sim's own gtwiz_clk arbitration clock exactly
  // (both are 250 MHz: sim's `#2000` at 1ps timescale, this project's `#2`
  // at 1ns timescale).
  // ==========================================================================
  // onu2_ds_connected: ONU2 joins the downstream medium only once the
  // stimulus says so (set after frame 1 has been fully sent -- see stimulus
  // below). This is a deliberate Stage-A sequencing choice, not a
  // limitation: frame 1's BWmap discovery-grant allocation is decoded (and
  // therefore admitted) BEFORE that same frame's PLOAM section reassigns
  // ONU1 out of O2-3 (allocation words precede the PLOAM words in every FS
  // frame), so if ONU2 were already downstream-locked and sitting in O2-3 at
  // that same moment, it would ALSO admit frame 1's broadcast discovery
  // grant (Alloc-ID 0x3fff does not discriminate by identity) and collide
  // with ONU1 on the shared upstream medium -- confirmed empirically during
  // bring-up. Real ONUs joining a live PON at different times naturally
  // avoid this; ONU2 "joining" only after frame 1 reproduces that without
  // modeling a full random-delay collision-avoidance scheme.
  logic onu2_ds_connected = 1'b0;
  always @(posedge dut_onu1.gth_i.rx_usrclk2_out)
    dut_onu1.gth_i.userdata_rx_out <= dut_olt.gth_i.userdata_tx_in;
  always @(posedge dut_onu2.gth_i.rx_usrclk2_out)
    if (onu2_ds_connected) dut_onu2.gth_i.userdata_rx_out <= dut_olt.gth_i.userdata_tx_in;

  wire onu1_burst_active = dut_onu1.phy_encap_tvalid;
  wire onu2_burst_active = dut_onu2.phy_encap_tvalid;
  logic onu2_mux_hold = 1'b0;
  logic [4:0] onu2_mux_release_count = '0;
  wire onu2_mux_select = onu2_burst_active || onu2_mux_hold;
  integer medium_collision_count = 0;

  always @(posedge gtwiz_reset_clk) begin
    if (gtwiz_reset) begin
      onu2_mux_hold <= 1'b0;
      onu2_mux_release_count <= '0;
    end
    else begin
      if (onu1_burst_active && onu2_burst_active) begin
        medium_collision_count <= medium_collision_count + 1;
        errors <= errors + 1;
      end
      if (onu2_burst_active) begin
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
  end

  always @(posedge dut_olt.gth_i.rx_usrclk2_out)
    dut_olt.gth_i.userdata_rx_out <=
        onu2_mux_select ? dut_onu2.gth_i.userdata_tx_in : dut_onu1.gth_i.userdata_tx_in;

  // dut_ana: passive analyzer, tapping both mediums the same way the real
  // endpoints do. DS tap sees the same broadcast source ONU1/ONU2 see
  // (always connected from time 0, unlike ONU2's onu2_ds_connected gating --
  // a real analyzer tap is plugged in before the link comes up). US tap sees
  // EXACTLY the same arbitrated signal the OLT's own gth_i.userdata_rx_out
  // receives (same onu2_mux_select expression, same sources): it's tapping
  // the same medium, not an independently-arbitrated copy. dut_ana's
  // presence does not affect onu2_mux_select's own arbitration -- it is a
  // passive listener that never transmits, so it contributes no
  // phy_encap_tvalid-equivalent signal to the mux logic above.
  always @(posedge dut_ana.gth_ds_i.rx_usrclk2_out)
    dut_ana.gth_ds_i.userdata_rx_out <= dut_olt.gth_i.userdata_tx_in;
  always @(posedge dut_ana.gth_us_i.rx_usrclk2_out)
    dut_ana.gth_us_i.userdata_rx_out <=
        onu2_mux_select ? dut_onu2.gth_i.userdata_tx_in : dut_onu1.gth_i.userdata_tx_in;

  // ==========================================================================
  // Byte-array helpers (shared by the OLT/ONU1 memories and the staging
  // frame buffer below)
  // ==========================================================================
  // Dedicated (non-generic) per-array helpers rather than a single generic
  // ref-array routine: olt_mem/onu1_mem/ds_frame_final are fixed-size
  // unpacked arrays of different sizes, and Xcelium rejects a `ref` formal
  // sized/shaped for one from being called with another (and separately,
  // an SV `define macro expanding to a begin/end block used bare in
  // statement position back-to-back with another such call turned out to
  // confuse this Xcelium version's preprocessor -- "expecting a semicolon"
  // regardless of trailing `;` or not). Plain per-array tasks/functions
  // sidestep both issues entirely.
  task automatic put_word_frame(input integer addr, input logic [31:0] value);
    begin
      ds_frame_final[addr]   = value[7:0];
      ds_frame_final[addr+1] = value[15:8];
      ds_frame_final[addr+2] = value[23:16];
      ds_frame_final[addr+3] = value[31:24];
    end
  endtask
  function automatic logic [31:0] get_word_frame(input integer addr);
    get_word_frame = {ds_frame_final[addr+3], ds_frame_final[addr+2],
                       ds_frame_final[addr+1], ds_frame_final[addr]};
  endfunction
  task automatic put_word_onu1(input integer addr, input logic [31:0] value);
    begin
      onu1_mem[addr]   = value[7:0];
      onu1_mem[addr+1] = value[15:8];
      onu1_mem[addr+2] = value[23:16];
      onu1_mem[addr+3] = value[31:24];
    end
  endtask
  function automatic logic [31:0] get_word_olt(input integer addr);
    get_word_olt = {olt_mem[addr+3], olt_mem[addr+2], olt_mem[addr+1], olt_mem[addr]};
  endfunction
  function automatic logic [31:0] get_word_ana_ds(input integer addr);
    get_word_ana_ds = {ana_ds_mem[addr+3], ana_ds_mem[addr+2], ana_ds_mem[addr+1], ana_ds_mem[addr]};
  endfunction
  function automatic logic [31:0] get_word_ana_us(input integer addr);
    get_word_ana_us = {ana_us_mem[addr+3], ana_us_mem[addr+2], ana_us_mem[addr+1], ana_us_mem[addr]};
  endfunction

  // ==========================================================================
  // ITU-T G.9807.1 Annex C.A HEC encoder -- copied from
  // sim/srcs/rtl/xil_defaultlib/tb_xgspon_analyzer.sv (hec_bch_remainder/
  // hec_encode_64/hec_encode_32), identical algorithm to
  // olt/rtl/xgspon_olt_phy_encap.sv's build_hec/bch_rem12_51.
  // g(x) = x^12 + x^10 + x^8 + x^5 + x^4 + x^3 + 1
  // ==========================================================================
  function automatic [11:0] hec_bch_remainder(input logic [50:0] body);
    logic [11:0] remainder;
    logic feedback;
    begin
      remainder = '0;
      for (int bit_index = 50; bit_index >= 0; bit_index--) begin
        feedback = body[bit_index] ^ remainder[11];
        remainder = {remainder[10:0], 1'b0};
        if (feedback) begin
          remainder[10] ^= 1'b1; remainder[8] ^= 1'b1; remainder[5] ^= 1'b1;
          remainder[4]  ^= 1'b1; remainder[3] ^= 1'b1; remainder[0] ^= 1'b1;
        end
      end
      hec_bch_remainder = remainder;
    end
  endfunction

  function automatic [63:0] hec_encode_64(input logic [63:0] structure);
    logic [63:0] encoded; logic [11:0] remainder;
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
      extended = hec_encode_64({32'd0, structure});
      hec_encode_32 = extended[31:0];
    end
  endfunction

  // ==========================================================================
  // ds_frame.hex line 1 loader -- reimplements the byte-order/nibble-pairing
  // rule of olt/sw/xgspon_olt.c's load_hex_line() / onu/sw/xgspon_onu.c's
  // hexload() directly in SystemVerilog: hex digit pairs in file order
  // become bytes in file order, then every 4-byte group is reversed so that
  // byte[addr] is the word's LSB and byte[addr+3] is its MSB (matching
  // get_word_frame/put_word_frame above and the AXI4 memory-BFM convention
  // already used by olt/tb and onu/tb).
  // ==========================================================================

  // Persistent file handle: successive calls to load_next_ds_frame_line()
  // pull consecutive lines (each exactly FS_FRAME_LEN hex-digit-pairs, with
  // whatever line-terminating characters separate them skipped automatically
  // since only hex nibbles are accumulated) out of the SAME 10-line
  // ds_frame.hex, matching tb_xgspon_analyzer.sv's own line-by-line
  // $fscanf loop over the same file (PAT_NUM=10 lines).
  integer ds_fh = 0;
  task automatic open_ds_frame_file;
    begin
      ds_fh = $fopen(DS_FRAME_HEX, "r");
      if (ds_fh == 0) begin
        $display("FATAL: could not open %s", DS_FRAME_HEX);
        $finish;
      end
    end
  endtask
  task automatic load_next_ds_frame_line(input integer frame_number);
    integer ch, nibble, count, high, j;
    begin
      count = 0; high = -1;
      while (count < FS_FRAME_LEN) begin
        ch = $fgetc(ds_fh);
        if (ch == -1) begin
          $display("FATAL: ds_frame.hex exhausted at byte %0d of %0d (frame %0d)",
                     count, FS_FRAME_LEN, frame_number);
          $finish;
        end
        nibble = -1;
        if (ch >= "0" && ch <= "9") nibble = ch - "0";
        else if (ch >= "a" && ch <= "f") nibble = ch - "a" + 10;
        else if (ch >= "A" && ch <= "F") nibble = ch - "A" + 10;
        if (nibble >= 0) begin
          if (high < 0) high = nibble;
          else begin
            ds_frame_raw[count] = {high[3:0], nibble[3:0]};
            count = count + 1;
            high = -1;
          end
        end
      end
      for (j = 0; j < FS_FRAME_LEN; j = j + 4) begin
        ds_frame_final[j]   = ds_frame_raw[j+3];
        ds_frame_final[j+1] = ds_frame_raw[j+2];
        ds_frame_final[j+2] = ds_frame_raw[j+1];
        ds_frame_final[j+3] = ds_frame_raw[j];
      end
      $display("[%0t] TB: loaded frame %0d (%0d bytes) from %s",
                 $time, frame_number, FS_FRAME_LEN, DS_FRAME_HEX);
    end
  endtask

  // Overlay the discovery/serial-number grant into allocation slot 0 (byte
  // offset 4..11) and unconditionally recompute the HLend HEC (byte 0..3),
  // mirroring tb_xgspon_analyzer.sv's own practice of always recomputing
  // HECs after applying header overlays. BWmap_len/PLOAM_cnt (the HLend
  // protected field) are left exactly as ds_frame.hex already provides them
  // (8 allocations, 1 PLOAM message) -- verified by direct inspection to
  // already be correct/consistent, no overlay needed there.
  // Frame 1: ONU1's discovery/serial-number grant in allocation slot 0.
  // Frame 2: ONU2's own discovery/serial-number grant, also in slot 0 (by
  // frame 2, ONU1 has already left O2-3 via frame 1's own unmodified
  // Assign_ONU-ID PLOAM content, so only ONU2 -- still in O2-3 -- admits it;
  // see onu2_ds_connected's comment above for why no collision results).
  // Both overlays unconditionally recompute the HLend HEC (byte 0..3) after
  // any allocation-slot overlay, mirroring tb_xgspon_analyzer.sv's own
  // practice.
  task automatic apply_frame_overlay(input integer frame_number);
    logic [31:0] hlend_word, hlend_word_hec, alloc_hi, alloc_lo;
    logic [63:0] alloc_pre, alloc_hec;
    begin
      if ((frame_number == 1) || (frame_number == 2)) begin
        if (frame_number == 1)
          alloc_pre = {GRANT_ALLOC_ID, GRANT_DBRU, GRANT_PLOAMU, GRANT_START_TIME,
                       GRANT_SIZE, GRANT_FWI, GRANT_PROFILE, 13'b0};
        else
          alloc_pre = {GRANT_ALLOC_ID, GRANT_DBRU, GRANT_PLOAMU, GRANT2_START_TIME,
                       GRANT2_SIZE, GRANT_FWI, GRANT_PROFILE, 13'b0};
        alloc_hec = hec_encode_64(alloc_pre);
        alloc_hi = alloc_hec[63:32];
        alloc_lo = alloc_hec[31:0];
        put_word_frame(4, alloc_hi);
        put_word_frame(8, alloc_lo);

        hlend_word = get_word_frame(0);
        hlend_word_hec = hec_encode_32(hlend_word);
        put_word_frame(0, hlend_word_hec);

        $display("[%0t] TB: frame %0d HLend=%08h alloc0_hi=%08h alloc0_lo=%08h (discovery grant)",
                  $time, frame_number, get_word_frame(0), alloc_hi, alloc_lo);
      end
    end
  endtask

  // ==========================================================================
  // Upstream payload pattern DMA'd into ONU1's TX buffer: 16 words (64
  // bytes), matching GRANT_SIZE*4 words so the OLT's bit_aligner ALLOC
  // capture window lines up exactly with what ONU1 actually transmits.
  // ==========================================================================
  function automatic [31:0] upstream_pattern(input integer idx);
    upstream_pattern = 32'hDEAD0000 + idx;
  endfunction
  // ONU2's own upstream payload pattern (distinct from ONU1's), matching the
  // spirit of doc/XCELIUM_SELF_CHECKING_SIMULATION.md's per-ONU AXI word
  // pattern convention (0x0....../0x2...... first-nibble split there; this
  // regression's own distinguishable base is used here since GRANT_SIZE and
  // payload framing differ from sim's).
  function automatic [31:0] upstream_pattern2(input integer idx);
    upstream_pattern2 = 32'hBEEF0000 + idx;
  endfunction
  localparam [AW-1:0] OLT_RX_ADDR2 = 40'h04_1000; // ONU2's captured upstream burst

  // ==========================================================================
  // Stimulus / checks
  // ==========================================================================
  integer i;

  // Poll the STICKY IRQ_STATUS register (0x014), not the live STATUS
  // register (0x00c): tx_done/rx_done in STATUS are single-cycle pulses on
  // axi_aclk (xgspon_olt_regs.sv/xgspon_onu_regs.sv: `tx_done<=1'b0;` is
  // unconditionally reasserted every cycle, only overridden the one cycle
  // the DMA actually finishes), and a multi-cycle AXI-Lite read handshake
  // can easily poll right past a single-cycle pulse. IRQ_STATUS ORs the
  // same event in every cycle and only clears on an explicit write, so
  // polling it cannot miss the event no matter how slow each poll is.
  // Same bit positions in both register maps' IRQ_STATUS (NOTE: this differs
  // from STATUS's bit positions): bit1=tx_done, bit2=rx_done, bit3=dma_error
  // (xgspon_olt_regs.sv/xgspon_onu_regs.sv both OR in
  // {1'b0,dma_error,rx_done,tx_done,1'b0}).
  task automatic olt_wait_status_bit(input integer bit_index, input integer timeout_iters, output bit found);
    reg [31:0] v; integer t;
    begin
      found = 0;
      for (t = 0; t < timeout_iters && !found; t = t + 1) begin
        olt_axil_read(12'h014, v);
        if (v[bit_index]) found = 1;
      end
    end
  endtask

  task automatic onu1_wait_status_bit(input integer bit_index, input integer timeout_iters, output bit found);
    reg [31:0] v; integer t;
    begin
      found = 0;
      for (t = 0; t < timeout_iters && !found; t = t + 1) begin
        onu1_axil_read(12'h014, v);
        if (v[bit_index]) found = 1;
      end
    end
  endtask

  task automatic onu2_wait_status_bit(input integer bit_index, input integer timeout_iters, output bit found);
    reg [31:0] v; integer t;
    begin
      found = 0;
      for (t = 0; t < timeout_iters && !found; t = t + 1) begin
        onu2_axil_read(12'h014, v);
        if (v[bit_index]) found = 1;
      end
    end
  endtask

  // Analyzer's IRQ_STATUS bit layout (per ana/doc/XGSPON_ANALYZER_FPGA_CORE.md's
  // register map) differs from OLT/ONU's: bit0=ds_done, bit1=us_done,
  // bit2=dma_error -- NOT the tx_done/rx_done/dma_error bit1/2/3 layout
  // OLT/ONU use. One combined mask-wait task (rather than two separate
  // single-bit polling tasks racing each other over the same shared AXI-Lite
  // bus) avoids two concurrent background tasks driving ana_araddr/ana_arvalid
  // at once.
  task automatic ana_wait_irq_mask(input [2:0] mask, input integer timeout_iters, output bit found);
    reg [31:0] v; integer t;
    begin
      found = 0;
      for (t = 0; t < timeout_iters && !found; t = t + 1) begin
        ana_axil_read(12'h014, v);
        if ((v[2:0] & mask) == mask) found = 1;
      end
    end
  endtask

  bit ana_done_flag = 1'b0;
  task automatic ana_wait_both_done;
    bit found;
    begin
      ana_wait_irq_mask(3'b011, 800000, found); // bit0 ds_done, bit1 us_done
      if (found) begin
        ana_done_flag = 1'b1;
        $display("[%0t] TB: analyzer DS_DONE+US_DONE observed", $time);
      end else
        $display("[%0t] TB: analyzer DS_DONE/US_DONE TIMEOUT", $time);
    end
  endtask

`ifdef DEBUG_ONU2
  always @(dut_onu1.u_xgem_filter.state)
    $display("[%0t] DBG onu1 filter state -> %0d (frame_beat_cnt=%0d)", $time,
               dut_onu1.u_xgem_filter.state, dut_onu1.u_xgem_filter.frame_beat_cnt);
  integer dbg_rxdone_n = 0;
  always @(posedge dut_onu1.axi_aclk)
    if (dut_onu1.rx_done && dbg_rxdone_n < 10) begin
      $display("[%0t] DBG onu1 rx_done pulse #%0d rx_busy=%0d mem[0..7]=%02h%02h%02h%02h%02h%02h%02h%02h",
                 $time, dbg_rxdone_n, dut_onu1.rx_busy,
                 onu1_mem[ONU1_RX_ADDR+0], onu1_mem[ONU1_RX_ADDR+1], onu1_mem[ONU1_RX_ADDR+2], onu1_mem[ONU1_RX_ADDR+3],
                 onu1_mem[ONU1_RX_ADDR+4], onu1_mem[ONU1_RX_ADDR+5], onu1_mem[ONU1_RX_ADDR+6], onu1_mem[ONU1_RX_ADDR+7]);
      dbg_rxdone_n = dbg_rxdone_n + 1;
    end
  integer dbg_rxstart_n = 0;
  always @(posedge dut_onu1.axi_aclk)
    if (dut_onu1.rx_start && dbg_rxstart_n < 10) begin
      $display("[%0t] DBG onu1 rx_start pulse #%0d rx_busy=%0d", $time, dbg_rxstart_n, dut_onu1.rx_busy);
      dbg_rxstart_n = dbg_rxstart_n + 1;
    end
  integer dbg_stall_n = 0;
  always @(posedge dut_onu1.rx_usrclk) begin
    if ((dut_onu1.u_xgem_filter.state == 4) && !dut_onu1.framing_engine_2_desc_tready && dbg_stall_n < 10) begin
      $display("[%0t] DBG onu1 STALL: framing_engine_2_desc_tready=0 xgem_2_desc_tready=%0d ds_xgem_tvalid=%0d ds_xgem_tready=%0d xgpf_valid=%0d xgpf_ready=%0d",
                 $time, dut_onu1.xgem_2_desc_tready, dut_onu1.ds_xgem_tvalid, dut_onu1.ds_xgem_tready,
                 dut_onu1.xgem_packet_fifo_valid, dut_onu1.xgem_packet_fifo_ready);
      dbg_stall_n = dbg_stall_n + 1;
    end
  end

  always @(dut_onu2.u_xgem_filter.state)
    $display("[%0t] DBG onu2 filter state -> %0d", $time, dut_onu2.u_xgem_filter.state);
  always @(dut_onu2.bit_aligner_locked)
    $display("[%0t] DBG onu2 locked -> %0d", $time, dut_onu2.bit_aligner_locked);
  integer dbg_ploam_n = 0;
  always @(posedge dut_onu1.rx_usrclk) begin
    if ((dut_onu1.u_xgem_filter.state == 2) && !dut_onu1.u_onu_ploam_engine.s_axis_tready && dbg_ploam_n < 10) begin
      $display("[%0t] DBG onu1 PLOAM-gate: alloc_rdy=%0d eqd_rdy=%0d bp_rdy=%0d ds_ploam_tvalid=%0d",
                 $time, dut_onu1.u_onu_ploam_engine.s_axis_fifo_alloc_id_tready,
                 dut_onu1.u_onu_ploam_engine.s_axis_fifo_eqd_tready,
                 dut_onu1.u_onu_ploam_engine.s_axis_fifo_burst_profile_tready,
                 dut_onu1.ds_ploam_tvalid);
      dbg_ploam_n = dbg_ploam_n + 1;
    end
  end
`endif
  // ==========================================================================
  // Bisection instrumentation for the frame-2 BWmap->PLOAM stall (see report):
  // times the OLT's phy_encap frame_boundary re-framing events, the ONU1
  // framing engine's own HLEND/BWMAP/PLOAM/PAYLOAD/TAILER state transitions,
  // and the exact cycle-by-cycle readiness of the BWmap CDC path while in
  // S_BWMAP, to determine whether the stall is TX-side (OLT late to send) or
  // RX-side (ONU slow to process what it already received).
  // ==========================================================================
`ifdef DEBUG_STALL
  always @(posedge dut_olt.tx_usrclk) begin
    if (dut_olt.phy_encap_i.frame_boundary)
      $display("[%0t] DBG olt frame_boundary payload_word_cnt=%0d state=%0d",
                 $time, dut_olt.phy_encap_i.payload_word_cnt, dut_olt.phy_encap_i.state);
  end
  always @(dut_onu1.u_onu_ds_framing_engine.state)
    $display("[%0t] DBG onu1 FRAMING state -> %0d (frame_beat_cnt=%0d bwmap_cnt=%0d BWmap_len=%0d ploam_cnt=%0d PLOAM_cnt=%0d)",
               $time, dut_onu1.u_onu_ds_framing_engine.state,
               dut_onu1.u_onu_ds_framing_engine.frame_beat_cnt,
               dut_onu1.u_onu_ds_framing_engine.bwmap_cnt, dut_onu1.u_onu_ds_framing_engine.BWmap_len,
               dut_onu1.u_onu_ds_framing_engine.ploam_cnt, dut_onu1.u_onu_ds_framing_engine.PLOAM_cnt);
  integer dbg_bwmap_stall_n = 0;
  always @(posedge dut_onu1.rx_usrclk) begin
    if ((dut_onu1.u_onu_ds_framing_engine.state == 3'd2) && dbg_bwmap_stall_n < 4000) begin
      if (!dut_onu1.ds_bwmap_tready) begin
        $display("[%0t] DBG onu1 BWMAP-gate: ds_bwmap_tready=0 bwmap_eng.s_axis_fifo_tready=%0d alloc_mgr.state=%0d alloc_mgr.s_bwmap_rdy=%0d tx_filtered_rdy=%0d activation_state=%0d phy_bwmap_tready=%0d",
                   $time, dut_onu1.u_onu_bwmap_engine.s_axis_fifo_tready,
                   dut_onu1.u_onu_alloc_id_manager.state, dut_onu1.u_onu_alloc_id_manager.s_axis_bwmap_tready,
                   dut_onu1.tx_ds_filtered_bwmap_tready, dut_onu1.activation_state, dut_onu1.phy_bwmap_tready);
        dbg_bwmap_stall_n = dbg_bwmap_stall_n + 1;
      end
    end
  end
  always @(dut_onu1.bit_aligner_locked)
    $display("[%0t] DBG onu1 locked -> %0d", $time, dut_onu1.bit_aligner_locked);

  // Extra bisection for the ONU2 upstream-burst-capture-window misalignment:
  // trace the OLT's bit_aligner lock/grant metadata and ONU2's phy_encap
  // send-state machine to see exactly where the OLT's capture window starts
  // relative to ONU2's real transmitted preamble/delimiter/payload.
  always @(posedge dut_olt.rx_usrclk) begin
    if (dut_olt.grant_size_in_valid)
      $display("[%0t] DBG olt grant_size_in_valid: grant_size_in=%0d fec=%0d delim_len=%0d delim=%016h",
                 $time, dut_olt.grant_size_in_mux, dut_olt.fec_enable_in_mux,
                 dut_olt.delimiter_length_in_mux, dut_olt.delimiter_in_mux);
  end
  always @(dut_olt.bit_aligner_i.state, dut_olt.bit_aligner_i.locked_state)
    $display("[%0t] DBG olt bit_aligner state=%0d locked_state=%0d lock_offset=%0d grant_size=%0d active_delim_len=%0d active_delim=%016h",
               $time, dut_olt.bit_aligner_i.state, dut_olt.bit_aligner_i.locked_state,
               dut_olt.bit_aligner_i.lock_offset_reg, dut_olt.bit_aligner_i.grant_size,
               dut_olt.bit_aligner_i.active_delimiter_length, dut_olt.bit_aligner_i.active_delimiter);
  always @(dut_onu2.u_onu_phy_encap.send_state)
    $display("[%0t] DBG onu2 phy_encap send_state -> %0d (active_preamble_length=%0d active_delimiter_length=%0d active_grant_size=%0d active_start_time=%0d)",
               $time, dut_onu2.u_onu_phy_encap.send_state,
               dut_onu2.u_onu_phy_encap.active_preamble_length, dut_onu2.u_onu_phy_encap.active_delimiter_length,
               dut_onu2.u_onu_phy_encap.active_grant_size, dut_onu2.u_onu_phy_encap.active_start_time);
  always @(posedge dut_onu2.tx_usrclk)
    if (dut_onu2.u_onu_phy_encap.us_fire)
      $display("[%0t] DBG onu2 us_fire alloc_id=%0h start_time=%0d grant_size=%0d",
                 $time, dut_onu2.u_onu_phy_encap.active_alloc_id,
                 dut_onu2.u_onu_phy_encap.active_start_time, dut_onu2.u_onu_phy_encap.active_grant_size);
  // Cycle-by-cycle medium/aligner dump over ONU2's real burst window, plus a
  // running count of how many aligned_valid cycles occur between lock and
  // aligned_last (should be exactly grant_size*4=16 for a correct capture).
  integer dbg_alloc_valid_cnt = 0;
  logic dbg_was_locked = 0;
  always @(posedge dut_olt.rx_usrclk) begin
    if (dut_olt.rx_locked && !dbg_was_locked) dbg_alloc_valid_cnt = 0;
    dbg_was_locked = dut_olt.rx_locked;
    if (dut_olt.aligned_valid) dbg_alloc_valid_cnt = dbg_alloc_valid_cnt + 1;
    if (dut_olt.aligned_valid && dut_olt.aligned_last)
      $display("[%0t] DBG aligned_last fired: total aligned_valid cycles since lock=%0d locked_state=%0d",
                 $time, dbg_alloc_valid_cnt, dut_olt.bit_aligner_i.locked_state);
    if ($time > 144_710 && $time < 144_810)
      $display("[%0t] DBG raw gth_rx_data=%08h state=%0d locked_state=%0d aligned_valid=%0d aligned_data=%08h aligned_last=%0d rx_sop=%0d descr_valid=%0d descr_data=%08h descr_last=%0d",
                 $time, dut_olt.gth_rx_data, dut_olt.bit_aligner_i.state, dut_olt.bit_aligner_i.locked_state,
                 dut_olt.aligned_valid, dut_olt.aligned_data, dut_olt.aligned_last, dut_olt.rx_sop,
                 dut_olt.descr_valid, dut_olt.descr_data, dut_olt.descr_last);
  end
`endif
  bit found_flag;

  // Search olt_mem[base .. base+window_bytes) for UPSTREAM_PAYLOAD_WORDS
  // consecutive words matching pattern_base+idx, word-aligned. Returns the
  // matching byte offset (relative to base) or -1 if not found.
  function automatic integer find_pattern_words(input integer base, input integer window_bytes,
                                                  input logic [31:0] pattern_base);
    integer off, k; bit match;
    begin
      find_pattern_words = -1;
      for (off = 0; off <= window_bytes - UPSTREAM_PAYLOAD_BYTES; off = off + 4) begin
        match = 1;
        for (k = 0; k < UPSTREAM_PAYLOAD_WORDS; k = k + 1)
          if (get_word_olt(base + off + k*4) !== (pattern_base + k)) match = 0;
        if (match && find_pattern_words < 0) find_pattern_words = off;
      end
    end
  endfunction

  // ==========================================================================
  // Background re-arm monitors. The OLT/ONU DMA engines are one-shot: each
  // RX_START pulse captures exactly one downstream header / one upstream
  // burst and then goes idle until re-armed. Real downstream frames (and the
  // upstream bursts they schedule) keep arriving continuously once TX_START
  // is issued for the combined multi-frame buffer, so a background task
  // re-arms each DMA immediately after every capture and stashes the
  // captured bytes into a growing per-source array, exactly mirroring what a
  // real interrupt-driven PS driver would do.
  // ==========================================================================
  byte unsigned ds1_capture[0:MAX_FRAMES-1][0:DS_HEADER_BYTES-1];
  byte unsigned ds2_capture[0:MAX_FRAMES-1][0:DS_HEADER_BYTES-1];
  integer ds1_capture_count = 0;
  integer ds2_capture_count = 0;
  integer us_capture_count = 0;
  integer us_capture_addr[0:MAX_US_CAPTURES-1];
  integer us_capture_bytes[0:MAX_US_CAPTURES-1];

  task automatic onu1_ds_monitor(input integer expected_count);
    bit found; integer b;
    begin
      while (ds1_capture_count < expected_count) begin
        onu1_wait_status_bit(2 /*rx_done*/, 400000, found);
        if (!found) begin
          $display("[%0t] TB: onu1_ds_monitor TIMEOUT waiting for capture #%0d", $time, ds1_capture_count);
          return;
        end
        for (b = 0; b < DS_HEADER_BYTES; b = b + 1)
          ds1_capture[ds1_capture_count][b] = onu1_mem[ONU1_RX_ADDR + b];
        ds1_capture_count = ds1_capture_count + 1;
        onu1_axil_write(12'h014, 32'h04); // clear rx_done only
        if (ds1_capture_count < expected_count)
          onu1_axil_write(12'h008, 32'h1 | 32'h8); // enable + rx_start (re-arm)
      end
    end
  endtask

  task automatic onu2_ds_monitor(input integer expected_count);
    bit found; integer b;
    begin
      while (ds2_capture_count < expected_count) begin
        onu2_wait_status_bit(2 /*rx_done*/, 400000, found);
        if (!found) begin
          $display("[%0t] TB: onu2_ds_monitor TIMEOUT waiting for capture #%0d", $time, ds2_capture_count);
          return;
        end
        for (b = 0; b < DS_HEADER_BYTES; b = b + 1)
          ds2_capture[ds2_capture_count][b] = onu2_mem[ONU2_RX_ADDR + b];
        ds2_capture_count = ds2_capture_count + 1;
        onu2_axil_write(12'h014, 32'h04); // clear rx_done only
        if (ds2_capture_count < expected_count)
          onu2_axil_write(12'h008, 32'h1 | 32'h8); // enable + rx_start (re-arm)
      end
    end
  endtask

  // capture_bytes must exactly equal the physical burst size the OLT's
  // automatic grant-scheduled bit_aligner will actually present for THIS
  // specific opportunity (xgspon_olt_dma128 blocks until exactly that many
  // bytes arrive), so the caller supplies it per expected burst via
  // us_next_capture_bytes (set before each opportunity fires).
  integer us_next_capture_bytes = 64;
  task automatic olt_us_monitor(input integer expected_count);
    bit found; integer next_addr;
    begin
      while (us_capture_count < expected_count) begin
        olt_wait_status_bit(2 /*rx_done*/, 800000, found);
        if (!found) begin
          $display("[%0t] TB: olt_us_monitor TIMEOUT waiting for burst #%0d", $time, us_capture_count);
          return;
        end
        olt_axil_write(12'h014, 32'h04); // clear rx_done only
        us_capture_addr[us_capture_count]  = OLT_RX_BASE + us_capture_count * US_CAPTURE_SLOT_BYTES;
        us_capture_bytes[us_capture_count] = us_next_capture_bytes;
        us_capture_count = us_capture_count + 1;
        if (us_capture_count < expected_count) begin
          next_addr = OLT_RX_BASE + us_capture_count * US_CAPTURE_SLOT_BYTES;
          olt_axil_write(12'h030, next_addr[31:0]); olt_axil_write(12'h034, 32'h0);
          olt_axil_write(12'h038, us_next_capture_bytes);
          olt_axil_write(12'h008, 32'h1 | 32'h8); // enable + rx_start (re-arm)
        end
      end
    end
  endtask

  // ==========================================================================
  // Stage A/B stimulus: NUM_FRAMES is 2 (Stage A: ONU1's frame-1 discovery
  // grant, ONU2's frame-2 discovery grant). Stage B raises this to 10 with
  // real activation/dual-grant overlays -- see apply_frame_overlay.
  //
  // ROOT CAUSE FOUND AND FIXED (see report for the full repro/timestamps):
  // frame 2's BWmap->PLOAM section transition used to take ~1.27ms instead
  // of the ~50ns frame 1 takes, for BOTH ONU1 and ONU2 identically. Bisected
  // with DBG_STALL instrumentation (still present below, `ifdef DEBUG_STALL)
  // to a scrambler/descrambler seed desync, NOT a framing-engine stall: the
  // downstream scrambler seed generator olt/rtl/xgspon_olt_sfc.sv only ever
  // advanced its SFC counter and re-seed ("first word of frame") pulse on a
  // *real* m_axis_tlast -- correct for one-DMA-per-frame, but in this
  // testbench's single continuous multi-frame DMA (see MAX_FRAMES comment
  // above) that real tlast only fires once, at the very end of the whole
  // transfer. xgspon_olt_phy_encap.sv had already been fixed (see its own
  // FS_FRAME_WORDS comment) to reinsert a fresh, correctly-incremented SFC
  // into every frame's PSBd using a periodic word counter instead of relying
  // on tlast -- but xgspon_olt_sfc.sv (a separate module, upstream of the
  // scrambler, driving its frame_start/seed_in) was never given the same
  // fix. Net effect: every ONU's descrambler correctly re-seeded itself once
  // per frame (from the freshly-advertised, HEC-valid SFC recovered from
  // each frame's real PSBd), while the OLT's actual scrambler kept
  // free-running the SAME LFSR state across the frame 1/frame 2 boundary
  // (never re-seeded) -- so frame 2's payload (including its HLend/BWmap/
  // PLOAM header) was scrambled with the wrong state and decoded to garbage
  // at every ONU. The framing engine's S_DROP state (entered on HLend HEC
  // failure) only exits on a real tlast, which in this multi-frame transfer
  // does not occur until the whole transfer's last word -- hence the
  // near-full-FS-frame-length stall (measured here as ~109us for a 2-frame
  // transfer; scales with however many later frames must also elapse before
  // the next real tlast, matching the larger ~1.27ms first observed at a
  // higher NUM_FRAMES). Fixed by giving xgspon_olt_sfc.sv the identical
  // periodic-word-count re-seed trigger phy_encap already has (see its own
  // updated comment). Verified: with the fix, frame 2's BWmap->PLOAM
  // transition takes ~51ns (matches frame 1), ONU1's own two-frame DS
  // capture is bit-exact (0 mismatches), and both standalone regressions
  // (olt/sim, onu/sim) still pass.
  //
  // SECOND BUG FOUND AND FIXED (also required for Stage A to be genuinely
  // complete -- "both ONUs' own discovery-grant round trips succeed,
  // bit-exact"): with the SFC fix above, ONU2's downstream header capture
  // became bit-exact, but ONU2's OWN upstream burst (the response to its
  // discovery grant) was captured corrupted at the OLT -- a fixed 128-bit
  // beat of garbage prepended, and the true last 4 payload words missing.
  // Bisected (see DBG_STALL's "DBG raw"/"aligned_last fired" prints) to
  // olt/rtl/xgspon_olt_bit_aligner.sv: its old L_ST_IDLE->L_ST_HEADER->
  // L_ST_ALLOC->L_ST_TAILER sequencing drove `aligned_valid` high across the
  // ENTIRE locked period (including L_ST_HEADER and L_ST_TAILER's own entry
  // cycle) while only budgeting exactly grant_size*4 words in L_ST_ALLOC's
  // own counter -- so every burst actually emitted grant_size*4+2 "valid"
  // words (1 extra real-but-early word from L_ST_HEADER, 1 extra stale word
  // from L_ST_TAILER), with `aligned_last` a registered flag that ended up
  // co-occurring with L_ST_TAILER's stale data instead of the true last real
  // word. xgspon_olt_dma128.sv's RX capture is a pure fixed-beat-count
  // reader with no tlast gating at all (confirmed by reading it), so it
  // simply captured whatever 16 words were sitting at the head of the RX
  // FIFO chain when armed -- for ONU1's burst (the very first capture ever,
  // FIFO starts empty) this happened to still be correct, but for ONU2's
  // burst the 2 leftover garbage words from ONU1's OWN prior overrun were
  // still sitting undrained in the FIFO and got consumed first, corrupting
  // ONU2's capture. This was latent in xgspon_olt_bit_aligner.sv from the
  // start (not something this session's SFC fix introduced) -- it just took
  // a SECOND back-to-back upstream capture, which no prior regression
  // (standalone olt/tb, or this system regression before Stage A reached
  // NUM_FRAMES=2) had ever exercised, to expose it. Fixed by removing the
  // redundant L_ST_HEADER state (L_ST_IDLE now transitions directly into
  // L_ST_ALLOC, whose own first cycle already has the correctly-settled
  // shift-register tap), gating `aligned_valid` to ONLY L_ST_ALLOC, and
  // making `aligned_last` combinational so it co-occurs with the exact same
  // cycle as the true last word's `aligned_data`. Verified: both ONU1's and
  // ONU2's upstream bursts are now bit-exact, and both standalone
  // regressions (olt/sim, onu/sim) still pass.
  //
  // ONU2 now joins the downstream medium (onu2_ds_connected asserted a few
  // us into the run, well after frame 1's BWmap section and well before
  // frame 2's PSBd -- see the fork below) and both ONUs' own discovery-grant
  // round trips are checked bit-exact.
  // ==========================================================================
  localparam integer NUM_FRAMES = 2;
  localparam integer EXPECTED_US_BURSTS = 2;
  byte unsigned ds_golden_header[0:NUM_FRAMES-1][0:DS_HEADER_BYTES-1];

  // ------------------------------------------------------------------------
  // Analyzer capture buffer plan: sized as an exact multiple of each fixed
  // record size (432B DS, 288B US per ana/doc/XGSPON_ANALYZER_FPGA_CORE.md),
  // one record per frame/burst this Stage A stimulus produces. dut_ana's DS
  // tap is always connected (see the medium-tap comment above), so it
  // captures the same NUM_FRAMES frames ONU1 does, in the same order;
  // its own SOP engine derives the same EXPECTED_US_BURSTS grant schedule
  // from that same downstream content, so its US captures line up with the
  // OLT's own (capture 0 = ONU1's burst, capture 1 = ONU2's burst).
  // ------------------------------------------------------------------------
  localparam [AW-1:0] ANA_DS_ADDR = 40'h00_0000;
  localparam [AW-1:0] ANA_US_ADDR = 40'h00_0000;
  localparam integer  ANA_DS_RECORD_BYTES = 432;
  localparam integer  ANA_US_RECORD_BYTES = 288;
  localparam integer  ANA_DS_NUM_RECORDS = NUM_FRAMES;
  localparam integer  ANA_US_NUM_RECORDS = EXPECTED_US_BURSTS;

  function automatic logic [31:0] get_word_ds1cap(input integer frame, input integer addr);
    get_word_ds1cap = {ds1_capture[frame][addr+3], ds1_capture[frame][addr+2],
                        ds1_capture[frame][addr+1], ds1_capture[frame][addr]};
  endfunction

  integer fidx;
  bit ds1_ok, ds2_ok, us_ok;
  integer ds1_mismatches, ds2_mismatches;
  bit ana_ds_match = 1'b0, ana_us_match = 1'b0;
  integer us_found_off0 = -1, us_found_off1 = -1;

  initial begin
    // ------------------------------------------------------------------
    // Reset
    // ------------------------------------------------------------------
    axi_aresetn = 0; gtwiz_reset = 1;
    repeat (10) @(posedge axi_aclk);
    axi_aresetn = 1;
    repeat (4) @(posedge axi_aclk);
    gtwiz_reset = 0;
    repeat (30) @(posedge axi_aclk);

    // ------------------------------------------------------------------
    // Build all NUM_FRAMES frames into one combined buffer up-front, saving
    // each frame's golden 116-byte header for the downstream check below.
    // ------------------------------------------------------------------
    open_ds_frame_file();
    for (fidx = 1; fidx <= NUM_FRAMES; fidx = fidx + 1) begin
      load_next_ds_frame_line(fidx);
      apply_frame_overlay(fidx);
      for (i = 0; i < FS_FRAME_LEN; i = i + 1)
        olt_mem[OLT_TX_ADDR + (fidx-1)*FS_FRAME_LEN + i] = ds_frame_final[i];
      for (i = 0; i < DS_HEADER_BYTES; i = i + 1)
        ds_golden_header[fidx-1][i] = ds_frame_final[i];
    end

    // ------------------------------------------------------------------
    // Preload ONU1's and ONU2's upstream payloads and arm both TX + RX DMA
    // EARLY -- well before either one's ~10800-cycle TEqD grant response
    // window -- so the real BWmap-gated xgspon_onu_phy_encap already has the
    // payload queued in its small internal FIFO by the time each grant
    // fires. ONU2 cannot actually respond until it is connected to the
    // medium (see onu2_ds_connected below), but arming it now is harmless.
    // ------------------------------------------------------------------
    for (i = 0; i < UPSTREAM_PAYLOAD_WORDS; i = i + 1) begin
      put_word_onu1(ONU1_TX_ADDR + i*4, upstream_pattern(i));
      onu2_mem[ONU2_TX_ADDR + i*4]   = upstream_pattern2(i)[7:0];
      onu2_mem[ONU2_TX_ADDR + i*4+1] = upstream_pattern2(i)[15:8];
      onu2_mem[ONU2_TX_ADDR + i*4+2] = upstream_pattern2(i)[23:16];
      onu2_mem[ONU2_TX_ADDR + i*4+3] = upstream_pattern2(i)[31:24];
    end

    onu1_axil_write(12'h008, 32'h1); // CONTROL: enable core
    onu1_axil_write(12'h020, ONU1_TX_ADDR[31:0]); onu1_axil_write(12'h024, 32'h0);
    onu1_axil_write(12'h028, UPSTREAM_PAYLOAD_BYTES);
    onu1_axil_write(12'h030, ONU1_RX_ADDR[31:0]); onu1_axil_write(12'h034, 32'h0);
    onu1_axil_write(12'h038, DS_HEADER_BYTES);
    onu1_axil_write(12'h014, 32'h1f); // clear IRQ_STATUS
    onu1_axil_write(12'h008, 32'h1 | 32'h4 | 32'h8); // enable + tx_start + rx_start

    // ONU2: distinct identity (VSSN 0x87654321, XGEM Port-ID 0x1002),
    // matching sim's u_ONU2 instantiation. vendor_id stays at its reset
    // default (0x12345678, same as ONU1 -- only VSSN differs, matching sim).
    onu2_axil_write(12'h008, 32'h1); // CONTROL: enable core
    onu2_axil_write(12'h048, ONU2_VSSN);
    onu2_axil_write(12'h04c, {6'd0, 10'h3ff, ONU2_XGEM_PORT_ID}); // keep onu_id default, set xgem_port_id
    onu2_axil_write(12'h020, ONU2_TX_ADDR[31:0]); onu2_axil_write(12'h024, 32'h0);
    onu2_axil_write(12'h028, UPSTREAM_PAYLOAD_BYTES);
    onu2_axil_write(12'h030, ONU2_RX_ADDR[31:0]); onu2_axil_write(12'h034, 32'h0);
    onu2_axil_write(12'h038, DS_HEADER_BYTES);
    onu2_axil_write(12'h014, 32'h1f); // clear IRQ_STATUS
    onu2_axil_write(12'h008, 32'h1 | 32'h4 | 32'h8); // enable + tx_start + rx_start

    // ------------------------------------------------------------------
    // Configure and arm the analyzer's two capture DMAs EARLY, before the
    // OLT begins transmitting -- same principle as arming ONU1/ONU2 above.
    // Per doc/XGSPON_ANALYZER_FPGA_CORE.md's "DMA operation" section, the
    // decode chain runs continuously once CONTROL.ENABLE is set (there is no
    // separate "start decoding"); DS_RX_START/US_RX_START only gate whether
    // a completed record gets DMA'd out, so arming both before real traffic
    // starts is required to not skip the very first frame/burst.
    // ------------------------------------------------------------------
    ana_axil_write(12'h008, 32'h1); // CONTROL: enable core
    ana_axil_write(12'h020, ANA_DS_ADDR[31:0]); ana_axil_write(12'h024, 32'h0);
    ana_axil_write(12'h028, ANA_DS_NUM_RECORDS * ANA_DS_RECORD_BYTES);
    ana_axil_write(12'h030, ANA_US_ADDR[31:0]); ana_axil_write(12'h034, 32'h0);
    ana_axil_write(12'h038, ANA_US_NUM_RECORDS * ANA_US_RECORD_BYTES);
    // GRANT_TEQD.default_grant_size: feeds the analyzer's manual US
    // bit-aligner arm fallback (see ana/rtl/xgspon_ana_top.sv's
    // us_manual_arm/us_manual_grant_size_cfg) the same way OLT's own manual
    // arm is fed a real expected size -- OLT derives its manual grant_size
    // from RX_LENGTH (already configured to UPSTREAM_PAYLOAD_BYTES above),
    // but the analyzer's RX_LENGTH means something different (capture
    // buffer size in fixed 288-byte records, not one burst's payload
    // bytes), so it needs this separate, dedicated field instead. Without
    // this write the register stays at its reset default (32, i.e. 512
    // bytes) instead of this test's real 4 (64 bytes), and the manual arm
    // tells the bit-aligner to search for a burst 8x longer than the real
    // one, corrupting the capture.
    ana_axil_write(12'h054, {16'd200, GRANT_SIZE});
    ana_axil_write(12'h014, 32'h7); // clear IRQ_STATUS (ds_done|us_done|dma_error)
    ana_axil_write(12'h008, 32'h1 | 32'h4 | 32'h8); // enable + ds_rx_start + us_rx_start

    // ------------------------------------------------------------------
    // Configure and start the OLT: TX the combined NUM_FRAMES-frame buffer
    // in ONE continuous transfer (see MAX_FRAMES comment above for why),
    // and arm the first upstream-burst RX capture slot.
    // ------------------------------------------------------------------
    us_next_capture_bytes = UPSTREAM_PAYLOAD_BYTES;
    olt_axil_write(12'h008, 32'h1); // CONTROL: enable core
    olt_axil_write(12'h020, OLT_TX_ADDR[31:0]); olt_axil_write(12'h024, 32'h0);
    olt_axil_write(12'h028, NUM_FRAMES * FS_FRAME_LEN);
    olt_axil_write(12'h030, OLT_RX_BASE[31:0]); olt_axil_write(12'h034, 32'h0);
    olt_axil_write(12'h038, UPSTREAM_PAYLOAD_BYTES);
    olt_axil_write(12'h014, 32'h1f); // clear IRQ_STATUS
    olt_axil_write(12'h008, 32'h1 | 32'h4 | 32'h8); // enable + tx_start + rx_start

    $display("[%0t] TB: %0d-frame combined TX armed for OLT; ONU1/ONU2 TX+RX armed. Waiting for round trips.",
              $time, NUM_FRAMES);

    fork
      onu1_ds_monitor(NUM_FRAMES);
      onu2_ds_monitor(NUM_FRAMES - 1);
      olt_us_monitor(EXPECTED_US_BURSTS);
      ana_wait_both_done();
    join_none

    // ONU2 joins the downstream medium 2us into the run: well after frame
    // 1's BWmap section has passed (~0.94us, see the debug trace in the
    // report), well before frame 2's PSBd begins (~109.7us). A real ONU
    // joining a live PON at an arbitrary time behaves the same way; this
    // just picks a safe, deterministic moment for the testbench.
    fork
      begin
        #2_000; // 2us (time unit is 1ns per this file's `timescale)
        onu2_ds_connected = 1'b1;
        $display("[%0t] TB: onu2_ds_connected asserted (ONU2 joins downstream medium)", $time);
      end
    join_none

    // ------------------------------------------------------------------
    // Wait for all expected captures (bounded), then score them.
    // ------------------------------------------------------------------
    fork
      begin : wait_captures
        wait (ds1_capture_count >= NUM_FRAMES &&
              ds2_capture_count >= (NUM_FRAMES - 1) &&
              us_capture_count >= EXPECTED_US_BURSTS &&
              ana_done_flag);
      end
      begin
        #3_000_000;
        $display("[%0t] TB: WARNING capture-wait timeout (ds1=%0d ds2=%0d us=%0d)",
                   $time, ds1_capture_count, ds2_capture_count, us_capture_count);
      end
    join_any
    disable fork;

    // Downstream header scoreboard.
    ds1_ok = (ds1_capture_count == NUM_FRAMES);
    ds1_mismatches = 0;
    for (fidx = 0; fidx < ds1_capture_count; fidx = fidx + 1)
      for (i = 0; i < DS_HEADER_BYTES; i = i + 1)
        if (ds1_capture[fidx][i] !== ds_golden_header[fidx][i]) ds1_mismatches = ds1_mismatches + 1;
    if (ds1_mismatches != 0) ds1_ok = 0;
    if (!ds1_ok) errors = errors + 1;
    $display("[%0t] TB: ONU1 DS captures=%0d/%0d, mismatches=%0d", $time, ds1_capture_count, NUM_FRAMES, ds1_mismatches);
`ifdef DEBUG_ONU2
    if (ds1_capture_count >= 2) begin
      $display("DBG ds1_capture[1] first 16B: %02h%02h%02h%02h %02h%02h%02h%02h %02h%02h%02h%02h %02h%02h%02h%02h",
                 ds1_capture[1][0],ds1_capture[1][1],ds1_capture[1][2],ds1_capture[1][3],
                 ds1_capture[1][4],ds1_capture[1][5],ds1_capture[1][6],ds1_capture[1][7],
                 ds1_capture[1][8],ds1_capture[1][9],ds1_capture[1][10],ds1_capture[1][11],
                 ds1_capture[1][12],ds1_capture[1][13],ds1_capture[1][14],ds1_capture[1][15]);
      $display("DBG golden[1]     first 16B: %02h%02h%02h%02h %02h%02h%02h%02h %02h%02h%02h%02h %02h%02h%02h%02h",
                 ds_golden_header[1][0],ds_golden_header[1][1],ds_golden_header[1][2],ds_golden_header[1][3],
                 ds_golden_header[1][4],ds_golden_header[1][5],ds_golden_header[1][6],ds_golden_header[1][7],
                 ds_golden_header[1][8],ds_golden_header[1][9],ds_golden_header[1][10],ds_golden_header[1][11],
                 ds_golden_header[1][12],ds_golden_header[1][13],ds_golden_header[1][14],ds_golden_header[1][15]);
    end
`endif

    ds2_ok = (ds2_capture_count == (NUM_FRAMES - 1));
    ds2_mismatches = 0;
    for (fidx = 0; fidx < ds2_capture_count; fidx = fidx + 1)
      for (i = 0; i < DS_HEADER_BYTES; i = i + 1)
        // ONU2's capture #k corresponds to golden frame (k+1) (0-indexed:
        // ONU2 never sees frame 0, so its capture 0 is golden frame 1).
        if (ds2_capture[fidx][i] !== ds_golden_header[fidx+1][i]) ds2_mismatches = ds2_mismatches + 1;
    if (ds2_mismatches != 0) ds2_ok = 0;
    if (!ds2_ok) errors = errors + 1;
    $display("[%0t] TB: ONU2 DS captures=%0d/%0d, mismatches=%0d", $time, ds2_capture_count, NUM_FRAMES-1, ds2_mismatches);

    // ------------------------------------------------------------------
    // Analyzer DS comparison: dut_ana's own DS capture records (432B each,
    // in ana_ds_mem starting at ANA_DS_ADDR) vs. ONU1's already-verified
    // bit-exact DS header capture (ds1_capture[], same 116-byte layout as
    // onu1_mem: word0=hlend_raw, words1-16=8 raw BWmap allocation entries
    // (16 words), words17-28=12 raw PLOAM words for 1 message -- confirmed
    // by direct RTL trace that ONU's legacy header-monitor path and the
    // analyzer's own onu_ds_framing_engine instance are both pure
    // passthroughs of the same raw wire words, no HEC correction in either
    // path). The analyzer's own record truncates BWmap to its first 4
    // allocation entries (8 words, BWMAP_CAP) and captures all 12 real
    // PLOAM words (well under its 24-word PLOAM_CAP) -- see
    // ana/doc/XGSPON_ANALYZER_FPGA_CORE.md's "Captured record format".
    // dut_ana's DS tap is always connected (unlike ONU2), so its frame
    // ordering matches ONU1's/ds1_capture[]'s directly, frame-for-frame.
    // ------------------------------------------------------------------
    begin : ana_ds_check
      integer f, w, ana_base;
      integer ana_hlend_mismatches, ana_bwmap_mismatches, ana_ploam_mismatches;
      integer ana_bwmap_words_checked, ana_ploam_words_checked;
      bit ana_ds_ok;
      ana_ds_ok = (ds1_capture_count >= NUM_FRAMES);
      ana_hlend_mismatches = 0; ana_bwmap_mismatches = 0; ana_ploam_mismatches = 0;
      ana_bwmap_words_checked = 0; ana_ploam_words_checked = 0;
      for (f = 0; f < NUM_FRAMES && f < ds1_capture_count; f = f + 1) begin
        ana_base = f * ANA_DS_RECORD_BYTES;
        // hlend_raw: record word[1] = byte offset 4; ds1_capture word 0 = byte offset 0
        if (get_word_ana_ds(ana_base + 4) !== get_word_ds1cap(f, 0))
          ana_hlend_mismatches = ana_hlend_mismatches + 1;
        // BWmap: record words[10:17] = byte offset 40 (8 words, first 4 allocations);
        // ds1_capture's matching 8 words start at byte offset 4.
        for (w = 0; w < 8; w = w + 1) begin
          ana_bwmap_words_checked = ana_bwmap_words_checked + 1;
          if (get_word_ana_ds(ana_base + 40 + w*4) !== get_word_ds1cap(f, 4 + w*4))
            ana_bwmap_mismatches = ana_bwmap_mismatches + 1;
        end
        // PLOAM: record words[18:41], first 12 real words = byte offset 72;
        // ds1_capture's matching 12 words start at byte offset 68.
        for (w = 0; w < 12; w = w + 1) begin
          ana_ploam_words_checked = ana_ploam_words_checked + 1;
          if (get_word_ana_ds(ana_base + 72 + w*4) !== get_word_ds1cap(f, 68 + w*4))
            ana_ploam_mismatches = ana_ploam_mismatches + 1;
        end
      end
      if ((ana_hlend_mismatches != 0) || (ana_bwmap_mismatches != 0) || (ana_ploam_mismatches != 0))
        ana_ds_ok = 0;
      if (!ana_ds_ok) errors = errors + 1;
      $display("[%0t] TB: ANALYZER DS MATCH: frames=%0d hlend_mismatches=%0d bwmap_words=%0d(mismatches=%0d) ploam_words=%0d(mismatches=%0d), %s",
                $time, NUM_FRAMES, ana_hlend_mismatches, ana_bwmap_words_checked, ana_bwmap_mismatches,
                ana_ploam_words_checked, ana_ploam_mismatches, ana_ds_ok ? "all bit-exact" : "MISMATCH");
      ana_ds_match = ana_ds_ok;
    end

    // Upstream burst scoreboard: capture 0 = ONU1's burst (from frame 1),
    // capture 1 = ONU2's burst (from frame 2) -- deterministic ordering
    // since ONU2 cannot transmit before it joins after frame 1.
    us_ok = (us_capture_count == EXPECTED_US_BURSTS);
    if (EXPECTED_US_BURSTS >= 1) begin
      if (us_capture_count >= 1) begin
        i = find_pattern_words(us_capture_addr[0], us_capture_bytes[0] + 64, upstream_pattern(0));
        us_found_off0 = i;
        if (i < 0) begin us_ok = 0; $display("[%0t] TB: ONU1 upstream burst pattern NOT found", $time); end
        else $display("[%0t] TB: ONU1 upstream burst received bit-exact at offset +%0d", $time, i);
      end else us_ok = 0;
    end
    if (EXPECTED_US_BURSTS >= 2) begin
      if (us_capture_count >= 2) begin
        i = find_pattern_words(us_capture_addr[1], us_capture_bytes[1] + 64, upstream_pattern2(0));
        us_found_off1 = i;
        if (i < 0) begin
          us_ok = 0;
          $display("[%0t] TB: ONU2 upstream burst pattern NOT found", $time);
`ifdef DEBUG_STALL
          $display("DBG onu2 us capture addr=%0h bytes=%0d raw words:", us_capture_addr[1], us_capture_bytes[1]);
          for (int dk = 0; dk < 20; dk = dk + 1)
            $display("  word[%0d] = %08h", dk, get_word_olt(us_capture_addr[1] + dk*4));
`endif
        end
        else $display("[%0t] TB: ONU2 upstream burst received bit-exact at offset +%0d", $time, i);
      end else us_ok = 0;
    end
    if (!us_ok) errors = errors + 1;

    // ------------------------------------------------------------------
    // Analyzer US comparison: dut_ana's own US capture records (288B each,
    // in ana_us_mem starting at ANA_US_ADDR) vs. the OLT's own DMA'd-out
    // captured upstream burst content (olt_mem, at the exact byte offsets
    // already located and proven bit-exact above via find_pattern_words --
    // us_found_off0/1). Per the doc, RS decode is a straight passthrough for
    // this stimulus's profile-0/no-FEC bursts on both the OLT's own path and
    // the analyzer's, so word content and count should match exactly.
    // Record 0 = ONU1's burst (from frame 1's grant), record 1 = ONU2's
    // burst (from frame 2's grant): same deterministic ordering the OLT's
    // own captures use, since dut_ana derives its grant schedule from the
    // same downstream content in the same order.
    // ------------------------------------------------------------------
    begin : ana_us_check
      integer w, ana_base;
      integer ana_us_mismatches0, ana_us_mismatches1, ana_us_words_checked;
      bit ana_us_ok;
      ana_us_ok = 1'b1;
      ana_us_mismatches0 = 0; ana_us_mismatches1 = 0; ana_us_words_checked = 0;
      if ((us_found_off0 >= 0) && (us_capture_count >= 1)) begin
        ana_base = 0 * ANA_US_RECORD_BYTES;
        for (w = 0; w < UPSTREAM_PAYLOAD_WORDS; w = w + 1) begin
          ana_us_words_checked = ana_us_words_checked + 1;
          if (get_word_ana_us(ana_base + 32 + w*4) !== get_word_olt(us_capture_addr[0] + us_found_off0 + w*4))
            ana_us_mismatches0 = ana_us_mismatches0 + 1;
        end
      end else ana_us_ok = 1'b0;
      if ((us_found_off1 >= 0) && (us_capture_count >= 2)) begin
        ana_base = 1 * ANA_US_RECORD_BYTES;
        for (w = 0; w < UPSTREAM_PAYLOAD_WORDS; w = w + 1) begin
          ana_us_words_checked = ana_us_words_checked + 1;
          if (get_word_ana_us(ana_base + 32 + w*4) !== get_word_olt(us_capture_addr[1] + us_found_off1 + w*4))
            ana_us_mismatches1 = ana_us_mismatches1 + 1;
        end
      end else ana_us_ok = 1'b0;
      if ((ana_us_mismatches0 != 0) || (ana_us_mismatches1 != 0)) ana_us_ok = 1'b0;
      if (!ana_us_ok) errors = errors + 1;
      $display("[%0t] TB: ANALYZER US MATCH: payload_words=%0d (burst0 mismatches=%0d, burst1 mismatches=%0d), %s",
                $time, ana_us_words_checked, ana_us_mismatches0, ana_us_mismatches1,
                ana_us_ok ? "all bit-exact" : "MISMATCH");
      ana_us_match = ana_us_ok;
    end

    if (medium_collision_count != 0)
      $display("[%0t] TB: medium collision count = %0d (expected 0)", $time, medium_collision_count);

    $display("============================================================");
    if (errors == 0)
      $display("STAGE A TEST PASSED: ONU1 DS=%0d/%0d, ONU2 DS=%0d/%0d, US bursts=%0d/%0d, collisions=%0d, errors=%0d, analyzer DS match=%0s, analyzer US match=%0s",
                ds1_capture_count, NUM_FRAMES, ds2_capture_count, NUM_FRAMES-1,
                us_capture_count, EXPECTED_US_BURSTS, medium_collision_count, errors,
                ana_ds_match ? "yes" : "no", ana_us_match ? "yes" : "no");
    else
      $display("STAGE A TEST FAILED: ONU1 DS=%0d/%0d, ONU2 DS=%0d/%0d, US bursts=%0d/%0d, collisions=%0d, errors=%0d, analyzer DS match=%0s, analyzer US match=%0s",
                ds1_capture_count, NUM_FRAMES, ds2_capture_count, NUM_FRAMES-1,
                us_capture_count, EXPECTED_US_BURSTS, medium_collision_count, errors,
                ana_ds_match ? "yes" : "no", ana_us_match ? "yes" : "no");
    $display("============================================================");
    $finish(errors != 0);
  end

  initial begin
    #5_000_000;
    $display("[%0t] TB: FATAL global timeout", $time);
    $fatal(1, "global timeout");
  end

// ==========================================================================
// History of "ANALYZER US MATCH" (kept as a permanent record, same
// convention as `DEBUG_STALL` above). FIXED -- three stacked bugs, found
// and fixed in that order by bisecting with the `ifdef DEBUG_ANA`
// instrumentation below plus temporary probes (since removed):
//
// 1. olt/rtl/xgspon_olt_bit_aligner.sv's delimiter search is UNCONDITIONAL
//    (compared every cycle regardless of whether it's ever been armed), and
//    its `active_delimiter` reset default (`{DELIMITER,32'd0}` =
//    `64'hA37670C900000000`) is IDENTICAL to this stimulus's real profile-0
//    delimiter -- so a real burst's delimiter matched even with zero prior
//    arming, confirmed via dut_ana.us_locked and dut_olt's own bit_aligner
//    locking at the identical timestamp (36014000ps). With `grant_size`
//    still 0 at that accidental lock, the ALLOC-state counter's
//    `grant_size-1` underflowed (16-bit unsigned) to 65535, swallowing
//    262144 words (~843us) into one bogus capture. `xgspon_olt_top.sv` is
//    immune only because a testbench-driven manual-arm fallback
//    (`grant_size_in_valid = grant_arm_auto | rx_arm`) fires early with a
//    real `grant_size`; `xgspon_ana_top.sv` had no equivalent. Fixed by
//    gating the bit-aligner's `rxdata_in` itself (`us_armed_once`) so the
//    search cannot see real wire data -- only a safe constant idle pattern
//    -- until the very first legitimate arm, automatic or manual, has
//    fired (see xgspon_ana_top.sv's `us_armed_once`/`us_bit_aligner_rxdata`).
//
// 2. Fixing (1) exposed that `xgspon_olt_sop_engine`'s TEqD-derived
//    automatic arm is *itself* ~165us late for early/first grants in this
//    test's timing (confirmed identical lateness in dut_olt's own internal
//    `grant_arm_auto`, which OLT simply never depends on because of its
//    manual-arm insurance). `xgspon_ana_top.sv` gained the equivalent
//    insurance: a manual-arm fallback (`us_manual_arm`) driven by the
//    existing `US_RX_START` register pulse (which previously only gated
//    DMA capture), sourced from the previously-unwired `GRANT_TEQD`/
//    `PROFILE0` registers (`us_manual_grant_size_cfg`/
//    `us_manual_delimiter_cfg` etc.), OR'd with the automatic path exactly
//    like OLT's `grant_size_in_valid` mux. The system testbench now also
//    writes `GRANT_TEQD` (offset 0x054) with this test's real grant size
//    before arming, mirroring how it already configures OLT's own
//    `RX_LENGTH` for the same purpose.
//
// 3. Two CDC/logic bugs surfaced getting (2) working: the manual-arm CDC
//    bus was declared 100 bits wide for an 85-bit packed value (shifting
//    every field above grant_size by 15 bits -- fixed by correcting
//    WIDTH/slice indices), and `us_dma_rx_busy`'s own CDC into the US
//    domain raced the arm-pulse CDC sharing the same trigger edge, letting
//    the arm pulse win and latch `capturing<=0` before the busy flag
//    arrived (fixed with the same 2-cycle head-start delay idiom already
//    used for `ds_grant_send_toggle`, applied to `us_manual_arm_toggle`).
//
// 4. A final bug in `ana/rtl/xgspon_ana_us_capture.sv`: its payload-word
//    counter only reset on `arm_pulse`, which is correct when one arm
//    covers exactly one burst but not when a single early manual arm
//    covers multiple real bursts (as it now legitimately does) -- the
//    second burst's words appended past the first's instead of starting
//    over, while the drain path always read from the fixed base, silently
//    re-emitting the first burst's payload for every capture after it.
//    Fixed by also resetting the counter on `rs_tlast`.
// ==========================================================================
`ifdef DEBUG_ANA
  always @(dut_ana.us_bit_aligner_locked)
    $display("[%0t] DBG ana us_locked -> %0d", $time, dut_ana.us_bit_aligner_locked);
  always @(posedge dut_ana.ds_rx_usrclk)
    if (dut_ana.us_grant_arm)
      $display("[%0t] DBG ana us_grant_arm pulse (ds domain) grant_size_cdc=%0d", $time, dut_ana.us_grant_size_cdc);

  always @(dut_olt.bit_aligner_i.locked)
    $display("[%0t] DBG OLT bit_aligner locked -> %0d", $time, dut_olt.bit_aligner_i.locked);
  always @(posedge dut_olt.rx_usrclk)
    if (dut_olt.grant_size_in_valid)
      $display("[%0t] DBG OLT grant_size_in_valid: auto=%0d rx_arm=%0d grant_size_mux=%0d",
                 $time, dut_olt.grant_arm_auto, dut_olt.rx_arm, dut_olt.grant_size_in_mux);
`endif

endmodule
