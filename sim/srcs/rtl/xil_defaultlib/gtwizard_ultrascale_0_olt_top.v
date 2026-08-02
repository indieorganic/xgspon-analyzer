//===============================================================================
// Filename        : gtwizard_ultrascale_0_olt_top.sv
// Author          : Che-Wei Chang
// Created On      : 2026-04-20 15:00
//
// Description     : 1. GTH, BCDR quick lock and related logic
//===============================================================================

`timescale 1ps/1ps
//`define FAKE_CLK
`define BCDR
//`define USE_PKTGEN
//`define FAKE_CLK
// =====================================================================================================================
// This example design top module instantiates the example design wrapper; slices vectored ports for per-channel
// assignment; and instantiates example resources such as buffers, pattern generators, and pattern checkers for core
// demonstration purposes
// =====================================================================================================================

module gtwizard_ultrascale_0_olt_top (

  // Differential reference clock inputs
  input  wire mgtrefclk0_x0y1_p, // 155.52 MHz
  input  wire mgtrefclk0_x0y1_n,

  // Serial data ports for transceiver channel 0
  input  wire ch0_gthrxn_in,
  input  wire ch0_gthrxp_in,
  output wire ch0_gthtxn_out,
  output wire ch0_gthtxp_out,

  // User-provided ports for reset helper block(s)
  input  wire hb_gtwiz_reset_clk_freerun_in, // 250 MHz
  input  wire hb_gtwiz_reset_all_in,

`ifdef FAKE_CLK
   input wire fake_clk,
`endif

  input wire sop_in,

  output tx_usrclk2_out,
  output tx_reset_out,
  input [31:0] userdata_tx_in,

  output rx_usrclk2_out,
  output rx_reset_out,
  output [31:0] userdata_rx_out,
  output wire dbg_rx_up,

  input rx_data_good

  // // PRBS-based link status ports
  // input  wire link_down_latched_reset_in,
  // output wire link_status_out,
  // output reg  link_down_latched_out=1'b1

);


wire bcdr_en;

  // ===================================================================================================================
  // PER-CHANNEL SIGNAL ASSIGNMENTS
  // ===================================================================================================================

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gthrxn_int;
  assign gthrxn_int[0:0] = ch0_gthrxn_in;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gthrxp_int;
  assign gthrxp_int[0:0] = ch0_gthrxp_in;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gthtxn_int;
  assign ch0_gthtxn_out = gthtxn_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gthtxp_int;
  assign ch0_gthtxp_out = gthtxp_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_tx_reset_int;
  wire [0:0] hb0_gtwiz_userclk_tx_reset_int;
  assign gtwiz_userclk_tx_reset_int[0:0] = hb0_gtwiz_userclk_tx_reset_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_tx_srcclk_int;
  wire [0:0] hb0_gtwiz_userclk_tx_srcclk_int;
  assign hb0_gtwiz_userclk_tx_srcclk_int = gtwiz_userclk_tx_srcclk_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_tx_usrclk_int;
  wire [0:0] hb0_gtwiz_userclk_tx_usrclk_int;
  assign hb0_gtwiz_userclk_tx_usrclk_int = gtwiz_userclk_tx_usrclk_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_tx_usrclk2_int;
  wire [0:0] hb0_gtwiz_userclk_tx_usrclk2_int;
  assign hb0_gtwiz_userclk_tx_usrclk2_int = gtwiz_userclk_tx_usrclk2_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_tx_active_int;
  wire [0:0] hb0_gtwiz_userclk_tx_active_int;
  assign hb0_gtwiz_userclk_tx_active_int = gtwiz_userclk_tx_active_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_rx_reset_int;
  wire [0:0] hb0_gtwiz_userclk_rx_reset_int;
  assign gtwiz_userclk_rx_reset_int[0:0] = hb0_gtwiz_userclk_rx_reset_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_rx_srcclk_int;
  wire [0:0] hb0_gtwiz_userclk_rx_srcclk_int;
  assign hb0_gtwiz_userclk_rx_srcclk_int = gtwiz_userclk_rx_srcclk_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_rx_usrclk_int;
  wire [0:0] hb0_gtwiz_userclk_rx_usrclk_int;
  assign hb0_gtwiz_userclk_rx_usrclk_int = gtwiz_userclk_rx_usrclk_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_rx_usrclk2_int;
  wire [0:0] hb0_gtwiz_userclk_rx_usrclk2_int;
  assign hb0_gtwiz_userclk_rx_usrclk2_int = gtwiz_userclk_rx_usrclk2_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_userclk_rx_active_int;
  wire [0:0] hb0_gtwiz_userclk_rx_active_int;
  assign hb0_gtwiz_userclk_rx_active_int = gtwiz_userclk_rx_active_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_buffbypass_rx_reset_int;
  wire [0:0] hb0_gtwiz_buffbypass_rx_reset_int;
  assign gtwiz_buffbypass_rx_reset_int[0:0] = hb0_gtwiz_buffbypass_rx_reset_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_buffbypass_rx_start_user_int;
  wire [0:0] hb0_gtwiz_buffbypass_rx_start_user_int = 1'b0;
  assign gtwiz_buffbypass_rx_start_user_int[0:0] = hb0_gtwiz_buffbypass_rx_start_user_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_buffbypass_rx_done_int;
  wire [0:0] hb0_gtwiz_buffbypass_rx_done_int;
  assign hb0_gtwiz_buffbypass_rx_done_int = gtwiz_buffbypass_rx_done_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_buffbypass_rx_error_int;
  wire [0:0] hb0_gtwiz_buffbypass_rx_error_int;
  assign hb0_gtwiz_buffbypass_rx_error_int = gtwiz_buffbypass_rx_error_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_clk_freerun_int;
  wire [0:0] hb0_gtwiz_reset_clk_freerun_int = 1'b0;
  assign gtwiz_reset_clk_freerun_int[0:0] = hb0_gtwiz_reset_clk_freerun_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_all_int;
  wire [0:0] hb0_gtwiz_reset_all_int = 1'b0;
  assign gtwiz_reset_all_int[0:0] = hb0_gtwiz_reset_all_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_tx_pll_and_datapath_int;
  wire [0:0] hb0_gtwiz_reset_tx_pll_and_datapath_int;
  assign gtwiz_reset_tx_pll_and_datapath_int[0:0] = hb0_gtwiz_reset_tx_pll_and_datapath_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_tx_datapath_int;
  wire [0:0] hb0_gtwiz_reset_tx_datapath_int;
  assign gtwiz_reset_tx_datapath_int[0:0] = hb0_gtwiz_reset_tx_datapath_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_rx_pll_and_datapath_int;
  wire [0:0] hb0_gtwiz_reset_rx_pll_and_datapath_int = 1'b0;
  assign gtwiz_reset_rx_pll_and_datapath_int[0:0] = hb0_gtwiz_reset_rx_pll_and_datapath_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_rx_datapath_int;
  wire [0:0] hb0_gtwiz_reset_rx_datapath_int = 1'b0;
  assign gtwiz_reset_rx_datapath_int[0:0] = hb0_gtwiz_reset_rx_datapath_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_rx_cdr_stable_int;
  wire [0:0] hb0_gtwiz_reset_rx_cdr_stable_int;
  assign hb0_gtwiz_reset_rx_cdr_stable_int = gtwiz_reset_rx_cdr_stable_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_tx_done_int;
  wire [0:0] hb0_gtwiz_reset_tx_done_int;
  assign hb0_gtwiz_reset_tx_done_int = gtwiz_reset_tx_done_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtwiz_reset_rx_done_int;
  wire [0:0] hb0_gtwiz_reset_rx_done_int;
  assign hb0_gtwiz_reset_rx_done_int = gtwiz_reset_rx_done_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [31:0] gtwiz_userdata_tx_int;
  wire [31:0] hb0_gtwiz_userdata_tx_int;
  assign gtwiz_userdata_tx_int[31:0] = hb0_gtwiz_userdata_tx_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [31:0] gtwiz_userdata_rx_int;
  wire [31:0] hb0_gtwiz_userdata_rx_int;
  assign hb0_gtwiz_userdata_rx_int = gtwiz_userdata_rx_int[31:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtrefclk00_int;
  wire [0:0] cm0_gtrefclk00_int;
  assign gtrefclk00_int[0:0] = cm0_gtrefclk00_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] qpll0outclk_int;
  wire [0:0] cm0_qpll0outclk_int;
  assign cm0_qpll0outclk_int = qpll0outclk_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] qpll0outrefclk_int;
  wire [0:0] cm0_qpll0outrefclk_int;
  assign cm0_qpll0outrefclk_int = qpll0outrefclk_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] dmonfiforeset_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] dmonitorclk_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [9:0]  drpaddr_int;
  wire [0:0]  drpclk_int;
  wire [15:0] drpdi_int;
  wire [0:0]  drpen_int;
  wire [0:0]  drpwe_int;
  wire [0:0]  eyescanreset_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxcdrovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfeagcovrden_int;
  wire [0:0] ch0_rxdfeagcovrden_int = 1'b1;
  assign rxdfeagcovrden_int[0:0] = ch0_rxdfeagcovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfelfovrden_int;
  wire [0:0] ch0_rxdfelfovrden_int = 1'b1;
  assign rxdfelfovrden_int[0:0] = ch0_rxdfelfovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap10ovrden_int;
  wire [0:0] ch0_rxdfetap10ovrden_int = 1'b1;
  assign rxdfetap10ovrden_int[0:0] = ch0_rxdfetap10ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap11ovrden_int;
  wire [0:0] ch0_rxdfetap11ovrden_int = 1'b1;
  assign rxdfetap11ovrden_int[0:0] = ch0_rxdfetap11ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap12ovrden_int;
  wire [0:0] ch0_rxdfetap12ovrden_int = 1'b1;
  assign rxdfetap12ovrden_int[0:0] = ch0_rxdfetap12ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap13ovrden_int;
  wire [0:0] ch0_rxdfetap13ovrden_int = 1'b1;
  assign rxdfetap13ovrden_int[0:0] = ch0_rxdfetap13ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap14ovrden_int;
  wire [0:0] ch0_rxdfetap14ovrden_int = 1'b1;
  assign rxdfetap14ovrden_int[0:0] = ch0_rxdfetap14ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap15ovrden_int;
  wire [0:0] ch0_rxdfetap15ovrden_int = 1'b1;
  assign rxdfetap15ovrden_int[0:0] = ch0_rxdfetap15ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap2ovrden_int;
  wire [0:0] ch0_rxdfetap2ovrden_int = 1'b1;
  assign rxdfetap2ovrden_int[0:0] = ch0_rxdfetap2ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap3ovrden_int;
  wire [0:0] ch0_rxdfetap3ovrden_int = 1'b1;
  assign rxdfetap3ovrden_int[0:0] = ch0_rxdfetap3ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap4ovrden_int;
  wire [0:0] ch0_rxdfetap4ovrden_int = 1'b1;
  assign rxdfetap4ovrden_int[0:0] = ch0_rxdfetap4ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap5ovrden_int;
  wire [0:0] ch0_rxdfetap5ovrden_int = 1'b1;
  assign rxdfetap5ovrden_int[0:0] = ch0_rxdfetap5ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap6ovrden_int;
  wire [0:0] ch0_rxdfetap6ovrden_int = 1'b1;
  assign rxdfetap6ovrden_int[0:0] = ch0_rxdfetap6ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap8ovrden_int;
  wire [0:0] ch0_rxdfetap8ovrden_int = 1'b1;
  assign rxdfetap8ovrden_int[0:0] = ch0_rxdfetap8ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfetap9ovrden_int;
  wire [0:0] ch0_rxdfetap9ovrden_int = 1'b1;
  assign rxdfetap9ovrden_int[0:0] = ch0_rxdfetap9ovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfeutovrden_int;
  wire [0:0] ch0_rxdfeutovrden_int = 1'b1;
  assign rxdfeutovrden_int[0:0] = ch0_rxdfeutovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxdfevpovrden_int;
  wire [0:0] ch0_rxdfevpovrden_int = 1'b1;
  assign rxdfevpovrden_int[0:0] = ch0_rxdfevpovrden_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0]  rxlpmen_int;
  wire [2:0]  rxrate_int;
  wire [4:0]  txdiffctrl_int;
  wire [4:0]  txpostcursor_int;
  wire [4:0]  txprecursor_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [15:0] dmonitorout_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] dmonitoroutclk_int;

  //--------------------------------------------------------------------------------------------------------------------
  wire [15:0] drpdo_int;
  wire [15:0] ch0_drpdo_int;
  assign ch0_drpdo_int = drpdo_int[15:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] drprdy_int;
  wire [0:0] ch0_drprdy_int;
  assign ch0_drprdy_int = drprdy_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] gtpowergood_int;
  wire [0:0] ch0_gtpowergood_int;
  assign ch0_gtpowergood_int = gtpowergood_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] rxpmaresetdone_int;
  wire [0:0] ch0_rxpmaresetdone_int;
  assign ch0_rxpmaresetdone_int = rxpmaresetdone_int[0:0];

  //--------------------------------------------------------------------------------------------------------------------
  wire [0:0] txpmaresetdone_int;
  wire [0:0] ch0_txpmaresetdone_int;
  assign ch0_txpmaresetdone_int = txpmaresetdone_int[0:0];

  wire [1:0] rxdatavalid_int;
  wire [1:0] ch0_rxdatavalid_int;
  assign ch0_rxdatavalid_int = rxdatavalid_int[1:0];


  // ===================================================================================================================
  // BUFFERS
  // ===================================================================================================================

  wire hb_gtwiz_reset_all_buf_int;
  wire hb_gtwiz_reset_all_init_int;
  wire hb_gtwiz_reset_all_int;

  IBUF ibuf_hb_gtwiz_reset_all_inst (
    .I (hb_gtwiz_reset_all_in),
    .O (hb_gtwiz_reset_all_buf_int)
  );

  // wire tx_rst;

  assign hb_gtwiz_reset_all_int = hb_gtwiz_reset_all_buf_int;

  // Globally buffer the free-running input clock
  wire hb_gtwiz_reset_clk_freerun_buf_int;

  BUFG bufg_clk_freerun_inst (
    .I (hb_gtwiz_reset_clk_freerun_in),
    .O (hb_gtwiz_reset_clk_freerun_buf_int)
  );

  // Differential reference clock buffer for MGTREFCLK0_X0Y1
  wire mgtrefclk0_x0y1_int;

  IBUFDS_GTE4 #(
    .REFCLK_EN_TX_PATH  (1'b0),
    .REFCLK_HROW_CK_SEL (2'b00),
    .REFCLK_ICNTL_RX    (2'b00)
  ) IBUFDS_GTE4_MGTREFCLK0_X0Y1_INST (
    .I     (mgtrefclk0_x0y1_p),
    .IB    (mgtrefclk0_x0y1_n),
    .CEB   (1'b0),
    .O     (mgtrefclk0_x0y1_int),
    .ODIV2 ()
  );

  assign cm0_gtrefclk00_int = mgtrefclk0_x0y1_int;


  // ===================================================================================================================
  // USER CLOCKING RESETS
  // ===================================================================================================================

  assign hb0_gtwiz_userclk_tx_reset_int = ~(&txpmaresetdone_int);
  assign hb0_gtwiz_userclk_rx_reset_int = ~(&rxpmaresetdone_int);

  // ===================================================================================================================
  // USER CLOCK / ACTIVE OUTPUT ASSIGNMENTS
  // ===================================================================================================================

  // Expose TX usrclk2 and active to top-level ports
  assign tx_usrclk2_out = hb0_gtwiz_userclk_tx_usrclk2_int;
  (* DONT_TOUCH = "TRUE" *)
  gtwizard_ultrascale_0_example_reset_synchronizer tx_reset_synchronizer_inst (
    .clk_in  (hb0_gtwiz_userclk_tx_usrclk2_int),
    .rst_in  (hb_gtwiz_reset_all_int || ~hb0_gtwiz_userclk_tx_active_int),
    .rst_out (tx_reset_out)
  );

  assign hb0_gtwiz_userdata_tx_int = userdata_tx_in;

  // Expose RX usrclk2 and active to top-level ports
  assign rx_usrclk2_out = hb0_gtwiz_userclk_rx_usrclk2_int;
  (* DONT_TOUCH = "TRUE" *)
  gtwizard_ultrascale_0_example_reset_synchronizer rx_reset_synchronizer_inst (
    .clk_in  (hb0_gtwiz_userclk_rx_usrclk2_int),
    .rst_in  (hb_gtwiz_reset_all_int || ~hb0_gtwiz_reset_rx_done_int || ~hb0_gtwiz_buffbypass_rx_done_int || ~hb0_gtwiz_userclk_rx_active_int),
    .rst_out (rx_reset_out)
  );

  assign userdata_rx_out = hb0_gtwiz_userdata_rx_int;

  // ===================================================================================================================
  // BUFFER BYPASS CONTROLLER RESETS
  // ===================================================================================================================

  (* DONT_TOUCH = "TRUE" *)
  gtwizard_ultrascale_0_example_reset_synchronizer reset_synchronizer_gtwiz_buffbypass_rx_reset_inst (
    .clk_in  (hb0_gtwiz_userclk_rx_usrclk2_int),
    .rst_in  (~hb0_gtwiz_userclk_rx_active_int),
    .rst_out (hb0_gtwiz_buffbypass_rx_reset_int)
  );


  // ===================================================================================================================
  // PRBS STIMULUS, CHECKING, AND LINK MANAGEMENT
  // ===================================================================================================================

  // wire [0:0] prbs_match_int;

  // // Perform a bitwise NAND of all PRBS match indicators
  // wire prbs_error_any_async = ~(&prbs_match_int);
  // wire prbs_error_any_sync;

  // (* DONT_TOUCH = "TRUE" *)
  // gtwizard_ultrascale_0_example_reset_synchronizer reset_synchronizer_prbs_match_all_inst (
  //   .clk_in (hb_gtwiz_reset_clk_freerun_buf_int),
  //   .rst_in (prbs_error_any_async),
  //   .rst_out(prbs_error_any_sync)
  // );

  // // Link status state machine
  // localparam ST_LINK_DOWN = 1'b0;
  // localparam ST_LINK_UP   = 1'b1;
  // reg        sm_link      = ST_LINK_DOWN;
  // reg [6:0]  link_ctr     = 7'd0;

  // reg [21:0] down_time;

  // reg sop_go;
  // reg sop_go_d;

  reg [31:0] sop_delay;

  // always @(posedge hb_gtwiz_reset_clk_freerun_buf_int) sop_go   <= sop_in;
  // always @(posedge hb_gtwiz_reset_clk_freerun_buf_int) sop_go_d <= sop_go;

  // always @(posedge hb_gtwiz_reset_clk_freerun_buf_int) begin
  //   case (sm_link)
  //     ST_LINK_DOWN: begin
  //       if (prbs_error_any_sync !== 1'b0) begin
  //         link_ctr <= 7'd0;
  //       end
  //       else begin
  //         if (link_ctr < 7'd67)
  //           link_ctr <= link_ctr + 7'd1;
  //         else
  //           sm_link <= ST_LINK_UP;
  //       end
  //     end

  //     ST_LINK_UP: begin
  //       if (prbs_error_any_sync !== 1'b0) begin
  //         if (link_ctr > 7'd33) begin
  //           link_ctr <= link_ctr - 7'd34;
  //           if (link_ctr == 7'd34)
  //             sm_link  <= ST_LINK_DOWN;
  //         end
  //         else begin
  //           link_ctr <= 7'd0;
  //           sm_link  <= ST_LINK_DOWN;
  //         end
  //       end
  //       else begin
  //         if (link_ctr < 7'd67)
  //           link_ctr <= link_ctr + 7'd1;
  //       end
  //     end
  //   endcase
  // end

  // // Synchronize the latched link down reset input
  // wire link_down_latched_reset_sync;

  // (* DONT_TOUCH = "TRUE" *)
  // gtwizard_ultrascale_0_example_bit_synchronizer bit_synchronizer_link_down_latched_reset_inst (
  //   .clk_in (hb_gtwiz_reset_clk_freerun_buf_int),
  //   .i_in   (link_down_latched_reset_in),
  //   .o_out  (link_down_latched_reset_sync)
  // );

  // always @(posedge hb_gtwiz_reset_clk_freerun_buf_int) begin
  //   if (link_down_latched_reset_sync)
  //     link_down_latched_out <= 1'b0;
  //   else if (!sm_link)
  //     link_down_latched_out <= 1'b1;
  // end

  // assign link_status_out = sm_link;


  // ===================================================================================================================
  // INITIALIZATION
  // ===================================================================================================================

  wire hb_gtwiz_reset_rx_pll_and_datapath_int = 1'b0;
  wire hb_gtwiz_reset_rx_datapath_int;

  wire       init_done_int;
  wire [3:0] init_retry_ctr_int;

  wire hb_gtwiz_reset_rx_datapath_vio_int = 1'b0;
  wire hb_gtwiz_reset_rx_datapath_init_int;

  assign hb_gtwiz_reset_rx_datapath_int = hb_gtwiz_reset_rx_datapath_init_int;

  gtwizard_ultrascale_0_example_init example_init_inst (
    .clk_freerun_in  (hb_gtwiz_reset_clk_freerun_buf_int),
    .reset_all_in    (hb_gtwiz_reset_all_int),
    .tx_init_done_in (gtwiz_reset_tx_done_int),
    .rx_init_done_in (gtwiz_reset_rx_done_int && gtwiz_buffbypass_rx_done_int),
    .rx_data_good_in (rx_data_good),//(sm_link),
    .reset_all_out   (hb_gtwiz_reset_all_init_int),
    .reset_rx_out    (hb_gtwiz_reset_rx_datapath_init_int),
    .init_done_out   (init_done_int),
    .retry_ctr_out   (init_retry_ctr_int)
  );


  // ===================================================================================================================
  // DRP / IBERT SIGNALS - tied off since VIO/IBERT removed
  // ===================================================================================================================

  // Tie off DRP inputs not driven by BCDR
`ifndef BCDR
  assign drpclk_int  = hb_gtwiz_reset_clk_freerun_buf_int;
  assign drpaddr_int = 10'h0;
  assign drpdi_int   = 16'h0;
  assign drpen_int   = 1'b0;
  assign drpwe_int   = 1'b0;
`endif

  // Tie off eyescan reset
  assign eyescanreset_int = 1'b0;

  // Tie off rxlpmen, rxrate, txdiffctrl, txprecursor, txpostcursor
  assign rxlpmen_int     = 1'b0;
  assign rxrate_int      = 3'b000;
  assign txdiffctrl_int  = 5'b11000;
  assign txprecursor_int = 5'b00000;
  assign txpostcursor_int= 5'b00000;


  // ===================================================================================================================
  // VIO-sourced signals now replaced with constants or parameters
  // ===================================================================================================================

  // Previously driven by VIO probe_out0
  // hb_gtwiz_reset_all_vio_int -> tied to 0 (no VIO reset)
  // Previously driven by VIO probe_out1
  assign hb0_gtwiz_reset_tx_pll_and_datapath_int = 1'b0;
  // Previously driven by VIO probe_out2
  assign hb0_gtwiz_reset_tx_datapath_int         = 1'b0;
  // Previously driven by VIO probe_out5 (auto_rst)
  wire auto_rst = 1'b0;
  // Previously driven by VIO probe_out6
  assign bcdr_en = 1'b1;  // Always enable BCDR; change to 1'b0 to disable

  // Previously driven by VIO probe_out7~10 (packet generator config)
  wire [15:0] cfg_preamble_len = 16'd32;
  wire [15:0] cfg_ipg_len      = 16'd16;
  wire [15:0] cfg_burst_len    = 16'd64;
  wire [7:0]  cfg_sop_delay    = 8'h0A;
  // Previously driven by VIO probe_out11
  wire        pktgen_en        = 1'b1;  // Always enable pktgen; change to 1'b0 to disable

  // Status signals previously fed into VIO probes (now unused but kept for reference)
  reg [19:0] time_lock_s;
  reg [15:0] sop_cnt;
  wire [15:0] gen_seq_w;
  wire [15:0] burst_cnt;
  wire [15:0] burst_err;


  // ===================================================================================================================
  // EXAMPLE WRAPPER INSTANCE
  // ===================================================================================================================

  gtwizard_ultrascale_olt u_gtwizard_ultrascale_olt (
    .gthrxn_in                               (gthrxn_int)
   ,.gthrxp_in                               (gthrxp_int)
   ,.gthtxn_out                              (gthtxn_int)
   ,.gthtxp_out                              (gthtxp_int)
   ,.gtwiz_userclk_tx_reset_in               (gtwiz_userclk_tx_reset_int)
   ,.gtwiz_userclk_tx_srcclk_out             (gtwiz_userclk_tx_srcclk_int)
   ,.gtwiz_userclk_tx_usrclk_out             (gtwiz_userclk_tx_usrclk_int)
   ,.gtwiz_userclk_tx_usrclk2_out            (gtwiz_userclk_tx_usrclk2_int)
   ,.gtwiz_userclk_tx_active_out             (gtwiz_userclk_tx_active_int)
   ,.gtwiz_userclk_rx_reset_in               (gtwiz_userclk_rx_reset_int)
   ,.gtwiz_userclk_rx_srcclk_out             (gtwiz_userclk_rx_srcclk_int)
   ,.gtwiz_userclk_rx_usrclk_out             (gtwiz_userclk_rx_usrclk_int)
   ,.gtwiz_userclk_rx_usrclk2_out            (gtwiz_userclk_rx_usrclk2_int)
   ,.gtwiz_userclk_rx_active_out             (gtwiz_userclk_rx_active_int)
   ,.gtwiz_buffbypass_rx_reset_in            (gtwiz_buffbypass_rx_reset_int)
   ,.gtwiz_buffbypass_rx_start_user_in       (gtwiz_buffbypass_rx_start_user_int)
   ,.gtwiz_buffbypass_rx_done_out            (gtwiz_buffbypass_rx_done_int)
   ,.gtwiz_buffbypass_rx_error_out           (gtwiz_buffbypass_rx_error_int)
   ,.gtwiz_reset_clk_freerun_in              ({1{hb_gtwiz_reset_clk_freerun_buf_int}})
   ,.gtwiz_reset_all_in                      ({1{hb_gtwiz_reset_all_int}})
   ,.gtwiz_reset_tx_pll_and_datapath_in      (gtwiz_reset_tx_pll_and_datapath_int)
   ,.gtwiz_reset_tx_datapath_in              (gtwiz_reset_tx_datapath_int)
   ,.gtwiz_reset_rx_pll_and_datapath_in      ({1{hb_gtwiz_reset_rx_pll_and_datapath_int}})
   ,.gtwiz_reset_rx_datapath_in              ({1{hb_gtwiz_reset_rx_datapath_int}})
   ,.gtwiz_reset_rx_cdr_stable_out           (gtwiz_reset_rx_cdr_stable_int)
   ,.gtwiz_reset_tx_done_out                 (gtwiz_reset_tx_done_int)
   ,.gtwiz_reset_rx_done_out                 (gtwiz_reset_rx_done_int)
   ,.gtwiz_userdata_tx_in                    (gtwiz_userdata_tx_int)
   ,.gtwiz_userdata_rx_out                   (gtwiz_userdata_rx_int)
   ,.gtrefclk00_in                           (gtrefclk00_int)
   ,.qpll0outclk_out                         (qpll0outclk_int)
   ,.qpll0outrefclk_out                      (qpll0outrefclk_int)
   ,.dmonfiforeset_in                        (dmonfiforeset_int)
   ,.dmonitorclk_in                          (dmonitorclk_int)
   ,.drpaddr_in                              (drpaddr_int)
   ,.drpclk_in                               (drpclk_int)
   ,.drpdi_in                                (drpdi_int)
   ,.drpen_in                                (drpen_int)
   ,.drpwe_in                                (drpwe_int)
   ,.eyescanreset_in                         (eyescanreset_int)
   ,.rxcdrovrden_in                          (rxcdrovrden_int)
   ,.rxdfeagcovrden_in                       (rxdfeagcovrden_int)
   ,.rxdfelfovrden_in                        (rxdfelfovrden_int)
   ,.rxdfetap10ovrden_in                     (rxdfetap10ovrden_int)
   ,.rxdfetap11ovrden_in                     (rxdfetap11ovrden_int)
   ,.rxdfetap12ovrden_in                     (rxdfetap12ovrden_int)
   ,.rxdfetap13ovrden_in                     (rxdfetap13ovrden_int)
   ,.rxdfetap14ovrden_in                     (rxdfetap14ovrden_int)
   ,.rxdfetap15ovrden_in                     (rxdfetap15ovrden_int)
   ,.rxdfetap2ovrden_in                      (rxdfetap2ovrden_int)
   ,.rxdfetap3ovrden_in                      (rxdfetap3ovrden_int)
   ,.rxdfetap4ovrden_in                      (rxdfetap4ovrden_int)
   ,.rxdfetap5ovrden_in                      (rxdfetap5ovrden_int)
   ,.rxdfetap6ovrden_in                      (rxdfetap6ovrden_int)
   ,.rxdfetap8ovrden_in                      (rxdfetap8ovrden_int)
   ,.rxdfetap9ovrden_in                      (rxdfetap9ovrden_int)
   ,.rxdfeutovrden_in                        (rxdfeutovrden_int)
   ,.rxdfevpovrden_in                        (rxdfevpovrden_int)
   ,.rxlpmen_in                              (rxlpmen_int)
   ,.rxrate_in                               (rxrate_int)
   ,.txdiffctrl_in                           (txdiffctrl_int)
   ,.txpostcursor_in                         (txpostcursor_int)
   ,.txprecursor_in                          (txprecursor_int)
   ,.dmonitorout_out                         (dmonitorout_int)
   ,.dmonitoroutclk_out                      (dmonitoroutclk_int)
   ,.drpdo_out                               (drpdo_int)
   ,.drprdy_out                              (drprdy_int)
   ,.gtpowergood_out                         (gtpowergood_int)
   ,.rxpmaresetdone_out                      (rxpmaresetdone_int)
   ,.txpmaresetdone_out                      (txpmaresetdone_int)
   ,.rxdatavalid_out                         (rxdatavalid_int)
  );


  assign dmonfiforeset_int = hb_gtwiz_reset_all_int & bcdr_en;


  (* DONT_TOUCH = "TRUE" *)
  BUFG_GT #(
    .SIM_DEVICE("ULTRASCALE_PLUS")
  ) bufg_clk_dmon_inst (
    .O       (dmonitorclk_int),
    .CE      (1'B1),
    .CEMASK  (1'B0),
    .CLR     (1'B0),
    .CLRMASK (1'B0),
    .DIV     (3'B0),
    `ifdef FAKE_CLK
      .I (fake_clk)
    `else
      .I (dmonitoroutclk_int)
    `endif
  );


  wire align_locked;

`ifdef BCDR

  assign drpclk_int = hb_gtwiz_reset_clk_freerun_buf_int;

  reg sop_int_0, sop_int_1, sop_int_2;
  // reg [31:0] link_count;
  // reg sm_link_d;

  // wire sm_link_up;
  // assign sm_link_up = ~sm_link_d & sm_link;

  // always @(posedge drpclk_int) begin
  //   if (hb_gtwiz_reset_all_buf_int) link_count <= 32'h0;
  //   else                            link_count <= link_count + 1'b1;

  //   sm_link_d <= sm_link;
  // end

  // always @(posedge drpclk_int) begin
  //   if (hb_gtwiz_reset_all_int) begin
  //     sop_cnt    <= 16'h0;
  //   end
  //   else if (~sop_go_d & sop_go) sop_cnt <= sop_cnt + 1;

  //   if (hb_gtwiz_reset_all_int) begin
  //     time_lock_s <= 20'h0;
  //   end
  //   else if (align_locked) begin
  //     time_lock_s <= down_time[19:0];
  //   end

  //   if (~sop_go_d & sop_go & (~align_locked)) down_time <= 22'b0;
  //   else if (~align_locked)                   down_time <= down_time + 1'b1;
  // end

  wire sop_in_dmon;

  xpm_cdc_pulse #(
    .DEST_SYNC_FF(2),   // DECIMAL; range: 2-10
    .INIT_SYNC_FF(0),   // DECIMAL; 0=disable simulation init values, 1=enable simulation init values
    .REG_OUTPUT(0),     // DECIMAL; 0=disable registered output, 1=enable registered output
    .RST_USED(0),       // DECIMAL; 0=no reset, 1=implement reset
    .SIM_ASSERT_CHK(0)  // DECIMAL; 0=disable simulation messages, 1=enable simulation messages
  )
  u_xpm_cdc_pulse_sop (
    .dest_pulse(sop_in_dmon), // 1-bit output: Outputs a pulse the size of one dest_clk period when a pulse transfer is correctly initiated on
                             // src_pulse input. This output is combinatorial unless REG_OUTPUT is set to 1.

    .dest_clk(dmonitorclk_int),     // 1-bit input: Destination clock.
    .dest_rst(0),     // 1-bit input: optional; required when RST_USED = 1
    .src_clk(tx_usrclk2_out),       // 1-bit input: Source clock.
    .src_pulse(sop_in),   // 1-bit input: Rising edge of this signal initiates a pulse transfer to the destination clock domain. The minimum gap
                               // between each pulse transfer must be at the minimum 2*(larger(src_clk period, dest_clk period)). This is measured
                               // between the falling edge of a src_pulse to the rising edge of the next src_pulse. This minimum gap will guarantee
                               // that each rising edge of src_pulse will generate a pulse the size of one dest_clk period in the destination clock
                               // domain. When RST_USED = 1, pulse transfers will not be guaranteed while src_rst and/or dest_rst are asserted.

    .src_rst(0)        // 1-bit input: optional; required when RST_USED = 1
  );

  integer i;
  always @(posedge dmonitorclk_int) begin
    sop_delay[0] <= sop_in_dmon;
    for (i = 0; i < 31; i = i + 1) begin
      sop_delay[i+1] <= sop_delay[i];
    end

    sop_int_0 <= sop_delay[cfg_sop_delay];
    sop_int_1 <= sop_int_0;
    sop_int_2 <= sop_int_1;
  end

  wire sop_int;
  assign sop_int = ~sop_int_2 & sop_int_1;

  assign dbg_rx_up = gtwiz_reset_rx_done_int[0] &
                   gtwiz_userclk_rx_active_int[0] &
                   gtwiz_buffbypass_rx_done_int[0];

  // `ifdef FAKE_CLK
  //   assign tx_rst = 1'b0;
  // `else
  //   assign tx_rst = (link_count[30:4] == 28'h3ff) & link_status_out & auto_rst;
  // `endif

  (* DONT_TOUCH = "TRUE" *)
  BCDR_QuickLock u_bcdr (
    .enable     (bcdr_en),
    .drpClk     (drpclk_int),
    .dmonClk    (dmonitorclk_int),
    .drpAddr    (drpaddr_int),
    .drpDin     (drpdi_int),
    .drpDout    (drpdo_int),
    .drpEn      (drpen_int),
    .drpWe      (drpwe_int),
    .drpRdy     (drprdy_int),
    .cdrOvrd    (rxcdrovrden_int),
    .cdrPiCode  (dmonitorout_int[6:0]),
    .sop        (sop_int),
    .reset      (hb_gtwiz_reset_all_int),
    .waitTime   (6'b000110),
    .threshold  (7'b0000110),
    .stepSize   (7'b0010000),
    .debug      ()
  );

`endif


  // ===================================================================================================================
  // PACKET GENERATOR
  // ===================================================================================================================

  // wire         start_traffic_i;
  // wire         inject_seq_err_i;

  // wire [31:0]  cfg_delimiter_gen;
  // wire [15:0]  cfg_seq_init;
  // wire [31:0]  gen_data_w;
  // wire         gen_valid_w;
  // wire         gen_sop_w;
  // wire         gen_eop_w;
  // wire         gen_eidle_w;
  // wire [7:0]   gen_crc_w;

  // assign hb0_gtwiz_userdata_tx_int = gen_data_w;

  // reg tx_active_d;
  // always @(posedge gtwiz_userclk_tx_usrclk2_int) tx_active_d <= hb0_gtwiz_userclk_tx_active_int;

  // assign start_traffic_i  = hb0_gtwiz_userclk_tx_active_int & pktgen_en;
  // assign inject_seq_err_i = 1'b0;

  // assign cfg_delimiter_gen = 32'hA37670C9;
  // assign cfg_seq_init      = 16'd0;

  // wire tx_rst_n;
  // assign tx_rst_n = ~hb_gtwiz_reset_all_int & (~tx_rst);

  // (* DONT_TOUCH = "TRUE" *)
  // xgspon_burst_pkt_gen32 #(
  //   .SEQ_WIDTH  (16),
  //   .LEN_WIDTH  (16),
  //   .CRC8_POLY  (8'h07),
  //   .PRBS31_SEED(31'h7fffffff)
  // ) gen32 (
  //   .clk                (gtwiz_userclk_tx_usrclk2_int),
  //   .rst_n              (tx_rst_n),
  //   .start_traffic_i    (start_traffic_i),
  //   .inject_seq_err_i   (inject_seq_err_i),
  //   .cfg_preamble_words (cfg_preamble_len),
  //   .cfg_ipg_words      (cfg_ipg_len),
  //   .cfg_burst_len_words(cfg_burst_len),
  //   .cfg_delimiter      (cfg_delimiter_gen),
  //   .cfg_sop_delay      (8'h0),
  //   .data_o             (gen_data_w),
  //   .valid_o            (gen_valid_w),
  //   .sop_o              (gen_sop_w),
  //   .eop_o              (gen_eop_w),
  //   .tx_elec_idle_o     (gen_eidle_w),
  //   .seq_no_o           (gen_seq_w),
  //   .crc8_o             (gen_crc_w)
  // );

  // assign sop_out = gen_sop_w;


  // // ===================================================================================================================
  // // PACKET CHECKER
  // // ===================================================================================================================

  // wire        burst_good_o, burst_bad_o;
  // wire [15:0] last_seq_o;
  // wire [15:0] last_len_o;
  // wire [7:0]  last_crc_calc_o, last_crc_field_o;
  // wire        err_preamble_o, err_delimiter_o, err_crc_o, err_prbs_o;
  // wire        err_len_o, err_seq_o, err_proto_o, err_idle_o;
  // wire [15:0] cnt_bursts_ok_o, cnt_bursts_bad_o;

  // assign burst_cnt = cnt_bursts_ok_o;
  // assign burst_err = cnt_bursts_bad_o;

  // wire rx_rstn;
  // assign rx_rstn = ~(hb_gtwiz_reset_all_int || ~hb0_gtwiz_reset_rx_done_int || ~hb0_gtwiz_buffbypass_rx_done_int);

  // wire rx_valid;
  // assign rx_valid = &rxdatavalid_int;

  // wire        aligned_valid;
  // wire [31:0] aligned_data;
  // wire [5:0]  bit_offset;
  // wire        found_match;
  // wire [7:0]  match_streak;
  // wire        found_ipg;

  // (* DONT_TOUCH = "TRUE" *)
  // xgsp_fabric_bit_aligner #(
  //   .DELIM32     (32'hA37670C9),
  //   .MATCH_COUNT (1)
  // ) bit_aligner (
  //   .clk          (hb0_gtwiz_userclk_rx_usrclk2_int),
  //   .rst          (~rx_rstn),
  //   .burst_active (rx_valid),
  //   .rxdata_in    (gtwiz_userdata_rx_int),
  //   .aligned_data (aligned_data),
  //   .aligned_valid(aligned_valid),
  //   .locked       (align_locked),
  //   .bit_offset   (bit_offset),
  //   .found_match  (found_match),
  //   .match_streak (match_streak),
  //   .found_ipg    (found_ipg)
  // );

  // wire rx_sop;
  // reg  rx_sop_0, rx_sop_1;
  // always @(posedge hb0_gtwiz_userclk_rx_usrclk2_int) begin
  //   rx_sop_0 <= sop_in;
  //   rx_sop_1 <= rx_sop_0;
  // end
  // assign rx_sop = ~rx_sop_1 & rx_sop_0;

  // (* DONT_TOUCH = "TRUE" *)
  // xgspon_burst_pkt_chk32 #(
  //   .SEQ_WIDTH  (16),
  //   .LEN_WIDTH  (16),
  //   .CRC8_POLY  (8'h07),
  //   .PRBS31_SEED(31'h7fffffff)
  // ) chk32 (
  //   .clk               (hb0_gtwiz_userclk_rx_usrclk2_int),
  //   .rst_n             (rx_rstn),
  //   .rx_data_i         (aligned_data),
  //   .rx_valid_i        (aligned_valid),
  //   .rx_sop_i          (rx_sop),
  //   .rx_eop_i          (found_ipg),
  //   .rx_elec_idle_i    (1'b0),
  //   .cfg_preamble_words(cfg_preamble_len),
  //   .cfg_delimiter     (cfg_delimiter_gen),
  //   .cfg_seq_check_en  (1'b0),
  //   .cfg_seq_init      (cfg_seq_init),
  //   .cfg_lock_on_first (1'b1),
  //   .status_clr_i      (1'b0),  // Previously hb_gtwiz_reset_all_vio_int; tied to 0 now
  //   .burst_good_o      (burst_good_o),
  //   .burst_bad_o       (burst_bad_o),
  //   .last_seq_o        (last_seq_o),
  //   .last_len_o        (last_len_o),
  //   .last_crc_calc_o   (last_crc_calc_o),
  //   .last_crc_field_o  (last_crc_field_o),
  //   .err_preamble_o    (err_preamble_o),
  //   .err_delimiter_o   (err_delimiter_o),
  //   .err_crc_o         (err_crc_o),
  //   .err_prbs_o        (err_prbs_o),
  //   .err_len_o         (err_len_o),
  //   .err_seq_o         (err_seq_o),
  //   .err_proto_o       (err_proto_o),
  //   .err_idle_o        (err_idle_o),
  //   .cnt_bursts_ok_o   (cnt_bursts_ok_o),
  //   .cnt_bursts_bad_o  (cnt_bursts_bad_o),
  //   .prbs_match_out    (prbs_match_int[0])
  // );

endmodule