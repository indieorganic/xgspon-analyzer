`timescale 1ns/1ps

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
  localparam integer PW=TDATA_WIDTH+TDATA_WIDTH/8+1;
  reg [PW-1:0] mem[0:FIFO_DEPTH-1];
  reg [AW:0] wbin=0,wgray=0,rbin=0,rgray=0;
  reg [AW:0] rgray_w1=0,rgray_w2=0,wgray_r1=0,wgray_r2=0;
  wire [AW:0] wbin_next=wbin+(s_axis_tvalid&&s_axis_tready);
  wire [AW:0] wgray_next=(wbin_next>>1)^wbin_next;
  wire [AW:0] rbin_next=rbin+(m_axis_tvalid&&m_axis_tready);
  wire [AW:0] rgray_next=(rbin_next>>1)^rbin_next;
  // NOTE: compares the CURRENT registered wgray (not wgray_next) against the
  // synchronized read pointer. Using wgray_next here creates a zero-time
  // combinational loop (full -> s_axis_tready -> wbin_next -> wgray_next ->
  // full) that only mattered once a real consumer (xgspon_olt_sop_engine's
  // internal BWmap FIFO) actually exercised this behavioral model; matches
  // the already-correct pattern used below for `empty`.
  wire full=(wgray=={~rgray_w2[AW:AW-1],rgray_w2[AW-2:0]});
  wire empty=(rgray==wgray_r2);
  always @(posedge s_aclk) begin
    if(!s_aresetn) begin wbin<=0;wgray<=0;rgray_w1<=0;rgray_w2<=0;end
    else begin rgray_w1<=rgray;rgray_w2<=rgray_w1;
      if(s_axis_tvalid&&s_axis_tready) begin mem[wbin[AW-1:0]]<={s_axis_tlast,s_axis_tkeep,s_axis_tdata};wbin<=wbin_next;wgray<=wgray_next;end end
  end
  always @(posedge m_aclk) begin
    if(!s_aresetn) begin rbin<=0;rgray<=0;wgray_r1<=0;wgray_r2<=0;end
    else begin wgray_r1<=wgray;wgray_r2<=wgray_r1;
      if(m_axis_tvalid&&m_axis_tready) begin rbin<=rbin_next;rgray<=rgray_next;end end
  end
  assign s_axis_tready=!full; assign m_axis_tvalid=!empty;
  assign {m_axis_tlast,m_axis_tkeep,m_axis_tdata}=mem[rbin[AW-1:0]];
  assign m_axis_tstrb=m_axis_tkeep; assign m_axis_tid=0;assign m_axis_tdest=0;assign m_axis_tuser=0;
  assign prog_full_axis=full;assign almost_full_axis=full;assign prog_empty_axis=empty;assign almost_empty_axis=empty;
  assign wr_data_count_axis='0;assign rd_data_count_axis='0;assign sbiterr_axis=0;assign dbiterr_axis=0;
endmodule

module gtwizard_ultrascale_0_olt_top(
  input wire mgtrefclk0_x0y1_p,mgtrefclk0_x0y1_n,input wire ch0_gthrxn_in,ch0_gthrxp_in,
  output wire ch0_gthtxn_out,ch0_gthtxp_out,input wire hb_gtwiz_reset_clk_freerun_in,
  input wire hb_gtwiz_reset_all_in,input wire sop_in,output reg tx_usrclk2_out=0,
  output reg tx_reset_out=1,input wire [31:0] userdata_tx_in,output reg rx_usrclk2_out=0,
  output reg rx_reset_out=1,output reg [31:0] userdata_rx_out=32'haaaaaaaa,
  output wire dbg_rx_up,input wire rx_data_good);
  assign ch0_gthtxn_out=userdata_tx_in[0]; assign ch0_gthtxp_out=~userdata_tx_in[0];assign dbg_rx_up=!rx_reset_out;
  always #1.6075 tx_usrclk2_out=~tx_usrclk2_out;
  always #1.6075 rx_usrclk2_out=~rx_usrclk2_out;
  integer reset_count=0;
  always @(posedge hb_gtwiz_reset_clk_freerun_in) begin
    if(hb_gtwiz_reset_all_in) begin reset_count<=0;tx_reset_out<=1;rx_reset_out<=1;end
    else if(reset_count<8) reset_count<=reset_count+1;
    else begin tx_reset_out<=0;rx_reset_out<=0;end
  end
  integer tx_count=0; reg [31:0] tx_log[0:4095];
  always @(posedge tx_usrclk2_out) if(!tx_reset_out) begin tx_log[tx_count]<=userdata_tx_in;tx_count<=tx_count+1;end
  reg [4:0] inject_state=0; reg [4:0] inject_index=0; reg [57:0] lfsr; reg [31:0] plain,encoded;reg feedback;integer b;
  always @(posedge rx_usrclk2_out) begin
    if(rx_reset_out) begin inject_state<=0;inject_index<=0;userdata_rx_out<=32'haaaaaaaa;lfsr<={51'd0,7'h7f};end
    else begin
      if(sop_in&&inject_state==0) begin inject_state<=1;inject_index<=0;lfsr<={51'd0,7'h7f};end
      case(inject_state)
        0: userdata_rx_out<=32'haaaaaaaa;
        1: begin userdata_rx_out<=32'hbbbbbbbb;if(inject_index==3)begin inject_state<=2;inject_index<=0;end else inject_index<=inject_index+1;end
        2: begin userdata_rx_out<=32'ha37670c9;inject_state<=3;inject_index<=0;end
        3: begin
          plain=32'h90000000+inject_index;encoded=0;
          for(b=0;b<32;b=b+1)begin encoded[b]=plain[b]^lfsr[57];feedback=lfsr[57]^lfsr[38];lfsr={lfsr[56:0],feedback};end
          userdata_rx_out<=encoded;
          if(inject_index==7)begin inject_state<=4;inject_index<=0;end else inject_index<=inject_index+1;
        end
        default: userdata_rx_out<=32'haaaaaaaa;
      endcase
    end
  end
endmodule
