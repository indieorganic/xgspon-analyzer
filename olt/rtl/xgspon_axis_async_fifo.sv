module xgspon_axis_async_fifo #(
  parameter integer DATA_WIDTH = 128,
  parameter integer KEEP_WIDTH = DATA_WIDTH/8,
  parameter integer DEPTH = 512
) (
  input wire s_clk, input wire s_resetn,
  input wire [DATA_WIDTH-1:0] s_tdata, input wire [KEEP_WIDTH-1:0] s_tkeep,
  input wire s_tlast, input wire s_tvalid, output wire s_tready,
  input wire m_clk, input wire m_resetn,
  output wire [DATA_WIDTH-1:0] m_tdata, output wire [KEEP_WIDTH-1:0] m_tkeep,
  output wire m_tlast, output wire m_tvalid, input wire m_tready
);
  xpm_fifo_axis #(
    .CLOCKING_MODE("independent_clock"), .FIFO_DEPTH(DEPTH),
    .TDATA_WIDTH(DATA_WIDTH), .TID_WIDTH(1), .TDEST_WIDTH(1),
    .TUSER_WIDTH(1), .USE_ADV_FEATURES("1000")
  ) fifo_i (
    .s_aclk(s_clk), .s_aresetn(s_resetn), .s_axis_tdata(s_tdata),
    .s_axis_tkeep(s_tkeep), .s_axis_tstrb(s_tkeep), .s_axis_tlast(s_tlast),
    .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .s_axis_tid(1'b0), .s_axis_tdest(1'b0), .s_axis_tuser(1'b0),
    .m_aclk(m_clk), .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep),
    .m_axis_tlast(m_tlast), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready),
    .m_axis_tstrb(), .m_axis_tid(), .m_axis_tdest(), .m_axis_tuser(),
    .almost_empty_axis(), .almost_full_axis(), .prog_empty_axis(),
    .prog_full_axis(), .rd_data_count_axis(), .wr_data_count_axis(),
    .injectdbiterr_axis(1'b0), .injectsbiterr_axis(1'b0),
    .dbiterr_axis(), .sbiterr_axis()
  );
endmodule
