`timescale 1ns/1ps
// ==========================================================================
// System-level functional medium model for the 1-OLT/1-ONU (later 2-ONU)
// Xcelium regression under tb/.
//
// Replaces the canned-injection GTH stand-ins used by olt/sim and onu/sim
// (which fabricate a fixed response on userdata_rx_out regardless of what
// was actually transmitted) with a genuine word-level pass-through: these
// module *definitions* no longer drive userdata_rx_out at all internally.
// The outer testbench (tb_xgspon_system.sv) is responsible for actually
// carrying words between instances, via plain hierarchical procedural
// assignment into userdata_rx_out on the receiver's own rx_usrclk2_out --
// exactly the same technique already used in this codebase for one-shot
// stimulus injection (dut.gth_i.inject_ds in onu_gth_behavioral_model.sv),
// just applied every cycle instead of once.
//
// Model limitation (intentional, documented): tx_usrclk2/rx_usrclk2 in every
// instance are independently free-running #1.6075 toggles released from
// reset by the same counter pattern; this model treats all instances'
// clocks as effectively co-phased and performs no real CDC/elastic-buffer
// synchronization for the medium itself -- a real GTH-to-GTH link would
// need one. This is an accepted simplification for this project (see the
// implementation plan), not an oversight.
//
// xpm_cdc_array_single / xpm_fifo_axis below are copied from
// olt/sim/xilinx_behavioral_models.sv verbatim (including that file's fix
// for a combinational-loop bug in xpm_fifo_axis's `full` flag, found during
// OLT bring-up: compares the CURRENT registered wgray, not wgray_next,
// against the synchronized read pointer). Do NOT also include
// olt/sim/xilinx_behavioral_models.sv in the filelist -- that would give a
// duplicate definition of gtwizard_ultrascale_0_olt_top conflicting with
// the replacement below.
// ==========================================================================

module xpm_cdc_array_single #(
  parameter integer DEST_SYNC_FF=2, INIT_SYNC_FF=0, SIM_ASSERT_CHK=0,
  SRC_INPUT_REG=1, WIDTH=1
) (input wire src_clk, input wire [WIDTH-1:0] src_in,
   input wire dest_clk, output wire [WIDTH-1:0] dest_out);
  reg [WIDTH-1:0] src_reg;
  reg [WIDTH-1:0] sync [0:DEST_SYNC_FF-1];
  integer i;
  always @(posedge src_clk) src_reg <= src_in;
  always @(posedge dest_clk) begin
    sync[0] <= SRC_INPUT_REG ? src_reg : src_in;
    for(i=1;i<DEST_SYNC_FF;i=i+1) sync[i] <= sync[i-1];
  end
  assign dest_out=sync[DEST_SYNC_FF-1];
endmodule

module xpm_fifo_axis #(
  parameter CLOCKING_MODE="common_clock", FIFO_DEPTH=512, TDATA_WIDTH=32,
  TID_WIDTH=1,TDEST_WIDTH=1,TUSER_WIDTH=1,SIM_ASSERT_CHK=0,
  EN_SIM_ASSERT_ERR="warning",CASCADE_HEIGHT=0,ECC_MODE="no_ecc",
  RELATED_CLOCKS=0,USE_ADV_FEATURES="1000",WR_DATA_COUNT_WIDTH=1,
  RD_DATA_COUNT_WIDTH=1,PROG_FULL_THRESH=10,PROG_EMPTY_THRESH=10,
  CDC_SYNC_STAGES=2,FIFO_MEMORY_TYPE="auto",PACKET_FIFO="false"
) (
  input wire s_aresetn,s_aclk,m_aclk,input wire s_axis_tvalid,
  output wire s_axis_tready,input wire [TDATA_WIDTH-1:0] s_axis_tdata,
  input wire [TDATA_WIDTH/8-1:0] s_axis_tstrb,s_axis_tkeep,input wire s_axis_tlast,
  input wire [TID_WIDTH-1:0] s_axis_tid,input wire [TDEST_WIDTH-1:0] s_axis_tdest,
  input wire [TUSER_WIDTH-1:0] s_axis_tuser,output wire m_axis_tvalid,
  input wire m_axis_tready,output wire [TDATA_WIDTH-1:0] m_axis_tdata,
  output wire [TDATA_WIDTH/8-1:0] m_axis_tstrb,m_axis_tkeep,output wire m_axis_tlast,
  output wire [TID_WIDTH-1:0] m_axis_tid,output wire [TDEST_WIDTH-1:0] m_axis_tdest,
  output wire [TUSER_WIDTH-1:0] m_axis_tuser,output wire prog_full_axis,
  output wire [WR_DATA_COUNT_WIDTH-1:0] wr_data_count_axis,output wire almost_full_axis,
  output wire prog_empty_axis,output wire [RD_DATA_COUNT_WIDTH-1:0] rd_data_count_axis,
  output wire almost_empty_axis,input wire injectsbiterr_axis,injectdbiterr_axis,
  output wire sbiterr_axis,dbiterr_axis);
  localparam integer AW=$clog2(FIFO_DEPTH);
  // BUG FOUND AND FIXED during Stage R bring-up: this stub used to hardcode
  // `m_axis_tuser=0` unconditionally (never storing s_axis_tuser at all),
  // silently dropping the tuser field on every push/pop. Harmless to every
  // consumer before Stage R (nothing needed more than one grant in flight
  // per ONU, so no caller of this FIFO ever needed two DIFFERENT tuser-
  // tagged entries live at once), but xgspon_onu_phy_encap.sv's BWmap
  // admission scheduler (4 parallel TEqD pipeline slots, round-robined via
  // `frame_cnt`, distinguished ONLY by `s_axis_fifo_bwmap_tuser`) genuinely
  // depends on tuser surviving the round trip once a SECOND grant is queued
  // for the same ONU while the first is still draining: with tuser pinned
  // to 0, the second grant's own pipeline slot could never match
  // `m_axis_fifo_bwmap_tuser==<its own slot>`, permanently stalling it
  // behind an entry that never becomes ready again (confirmed empirically:
  // `m_axis_fifo_bwmap_tuser` read back as 0 for a real, still-queued
  // tuser=1 entry, ~34.7us after it was pushed, with fifo_tready stuck low
  // the entire time). Fixed by actually storing/returning tuser through the
  // FIFO's memory, matching real xpm_fifo_axis behavior.
  localparam integer PW=TDATA_WIDTH+TDATA_WIDTH/8+1+TUSER_WIDTH;
  reg [PW-1:0] mem[0:FIFO_DEPTH-1];
  reg [AW:0] wbin=0,wgray=0,rbin=0,rgray=0;
  reg [AW:0] rgray_w1=0,rgray_w2=0,wgray_r1=0,wgray_r2=0;
  wire [AW:0] wbin_next=wbin+(s_axis_tvalid&&s_axis_tready);
  wire [AW:0] wgray_next=(wbin_next>>1)^wbin_next;
  wire [AW:0] rbin_next=rbin+(m_axis_tvalid&&m_axis_tready);
  wire [AW:0] rgray_next=(rbin_next>>1)^rbin_next;
  // NOTE: compares the CURRENT registered wgray (not wgray_next) against the
  // synchronized read pointer -- see file header. Fixes a zero-time
  // combinational loop that surfaces once a real consumer (e.g. the ported
  // BWmap/PLOAM engines' internal FIFOs) actually exercises this path.
  wire full=(wgray=={~rgray_w2[AW:AW-1],rgray_w2[AW-2:0]});
  wire empty=(rgray==wgray_r2);
  always @(posedge s_aclk) begin
    if(!s_aresetn) begin wbin<=0;wgray<=0;rgray_w1<=0;rgray_w2<=0;end
    else begin rgray_w1<=rgray;rgray_w2<=rgray_w1;
      if(s_axis_tvalid&&s_axis_tready) begin mem[wbin[AW-1:0]]<={s_axis_tuser,s_axis_tlast,s_axis_tkeep,s_axis_tdata};wbin<=wbin_next;wgray<=wgray_next;end end
  end
  always @(posedge m_aclk) begin
    if(!s_aresetn) begin rbin<=0;rgray<=0;wgray_r1<=0;wgray_r2<=0;end
    else begin wgray_r1<=wgray;wgray_r2<=wgray_r1;
      if(m_axis_tvalid&&m_axis_tready) begin rbin<=rbin_next;rgray<=rgray_next;end end
  end
  assign s_axis_tready=!full; assign m_axis_tvalid=!empty;
  assign {m_axis_tuser,m_axis_tlast,m_axis_tkeep,m_axis_tdata}=mem[rbin[AW-1:0]];
  assign m_axis_tstrb=m_axis_tkeep; assign m_axis_tid=0;assign m_axis_tdest=0;
  assign prog_full_axis=full;assign almost_full_axis=full;assign prog_empty_axis=empty;assign almost_empty_axis=empty;
  assign wr_data_count_axis='0;assign rd_data_count_axis='0;assign sbiterr_axis=0;assign dbiterr_axis=0;
endmodule

// ==========================================================================
// gtwizard_ultrascale_0_olt_top / gtwizard_ultrascale_0_onu_top
//
// Exact port lists match xgspon_olt_top.sv / xgspon_onu_top.sv's `gth_i`
// instantiations (drop-in replacements for the canned-injection versions in
// olt/sim/xilinx_behavioral_models.sv and onu/sim/onu_gth_behavioral_model.sv).
// Clock generation and reset-sequencing counter logic are reused verbatim
// from those proven-correct files. userdata_rx_out is a plain output reg
// with NO internal driver beyond its declaration-time initial value: the
// system testbench drives it every rx_usrclk2_out cycle via hierarchical
// procedural assignment from the far end's userdata_tx_in. sop_in/
// rx_data_good are accepted (to keep the port list identical) but are
// otherwise unused stubs, since there is no internal state machine left
// here to arm.
// ==========================================================================

module gtwizard_ultrascale_0_olt_top(
  input wire mgtrefclk0_x0y1_p,mgtrefclk0_x0y1_n,input wire ch0_gthrxn_in,ch0_gthrxp_in,
  output wire ch0_gthtxn_out,ch0_gthtxp_out,input wire hb_gtwiz_reset_clk_freerun_in,
  input wire hb_gtwiz_reset_all_in,input wire sop_in,output reg tx_usrclk2_out=0,
  output reg tx_reset_out=1,input wire [31:0] userdata_tx_in,output reg rx_usrclk2_out=0,
  output reg rx_reset_out=1,output reg [31:0] userdata_rx_out=32'haaaaaaaa,
  output wire dbg_rx_up,input wire rx_data_good);

  assign ch0_gthtxn_out=userdata_tx_in[0]; assign ch0_gthtxp_out=~userdata_tx_in[0];
  assign dbg_rx_up=!rx_reset_out;
  always #1.6075 tx_usrclk2_out=~tx_usrclk2_out;
  always #1.6075 rx_usrclk2_out=~rx_usrclk2_out;
  integer reset_count=0;
  always @(posedge hb_gtwiz_reset_clk_freerun_in) begin
    if(hb_gtwiz_reset_all_in) begin reset_count<=0;tx_reset_out<=1;rx_reset_out<=1;end
    else if(reset_count<8) reset_count<=reset_count+1;
    else begin tx_reset_out<=0;rx_reset_out<=0;end
  end

  // Debug-only capture of what this instance actually transmitted (NOT used
  // by any pass/fail check -- those go through real AXI4/AXI4-Lite DMA'd PS
  // memory content, per this system regression's "no shortcuts" rule).
  // Sized generously and index-wrapped so a long-running simulation cannot
  // overflow it.
  localparam integer TX_LOG_DEPTH = 40000;
  integer tx_count=0; reg [31:0] tx_log[0:TX_LOG_DEPTH-1];
  always @(posedge tx_usrclk2_out) if(!tx_reset_out) begin
    tx_log[tx_count % TX_LOG_DEPTH]<=userdata_tx_in; tx_count<=tx_count+1;
  end
endmodule

module gtwizard_ultrascale_0_onu_top(
  input mgtrefclk0_x0y1_p,mgtrefclk0_x0y1_n,ch0_gthrxn_in,ch0_gthrxp_in,
  output ch0_gthtxn_out,ch0_gthtxp_out,input hb_gtwiz_reset_clk_freerun_in,hb_gtwiz_reset_all_in,
  output reg tx_usrclk2_out=0,output reg tx_reset_out=1,input[31:0]userdata_tx_in,
  output reg rx_usrclk2_out=0,output reg rx_reset_out=1,output reg[31:0]userdata_rx_out=32'haaaaaaaa,
  input rx_data_good);

  assign ch0_gthtxn_out=userdata_tx_in[0]; assign ch0_gthtxp_out=~userdata_tx_in[0];
  always #1.6075 tx_usrclk2_out=~tx_usrclk2_out;
  always #1.6075 rx_usrclk2_out=~rx_usrclk2_out;
  integer rc=0;
  always @(posedge hb_gtwiz_reset_clk_freerun_in) if(hb_gtwiz_reset_all_in) begin rc<=0;tx_reset_out<=1;rx_reset_out<=1;end
    else if(rc<8) rc<=rc+1; else begin tx_reset_out<=0;rx_reset_out<=0;end

  localparam integer TX_LOG_DEPTH = 4096;
  integer tx_count=0; reg[31:0] tx_log[0:TX_LOG_DEPTH-1];
  always @(posedge tx_usrclk2_out) if(!tx_reset_out) begin
    tx_log[tx_count % TX_LOG_DEPTH]<=userdata_tx_in; tx_count<=tx_count+1;
  end
endmodule
