// ONU-local wrappers around the width, CDC, DMA, and scrambler infrastructure
// shared with the synthesizable OLT core.
module xgspon_onu_dma128 #(parameter ADDR_WIDTH=40,ID_WIDTH=4)(
  input aclk,aresetn,tx_start,input[63:0]tx_address,input[31:0]tx_length_bytes,
  output tx_busy,tx_done,input rx_start,input[63:0]rx_address,input[31:0]rx_length_bytes,
  output rx_busy,rx_done,dma_error,output[127:0]m_axis_tx_tdata,output[15:0]m_axis_tx_tkeep,
  output m_axis_tx_tlast,m_axis_tx_tvalid,input m_axis_tx_tready,input[127:0]s_axis_rx_tdata,
  input[15:0]s_axis_rx_tkeep,input s_axis_rx_tlast,s_axis_rx_tvalid,output s_axis_rx_tready,
  output[ID_WIDTH-1:0]m_axi_awid,output[ADDR_WIDTH-1:0]m_axi_awaddr,output[7:0]m_axi_awlen,
  output[2:0]m_axi_awsize,output[1:0]m_axi_awburst,output m_axi_awvalid,input m_axi_awready,
  output[127:0]m_axi_wdata,output[15:0]m_axi_wstrb,output m_axi_wlast,m_axi_wvalid,input m_axi_wready,
  input[ID_WIDTH-1:0]m_axi_bid,input[1:0]m_axi_bresp,input m_axi_bvalid,output m_axi_bready,
  output[ID_WIDTH-1:0]m_axi_arid,output[ADDR_WIDTH-1:0]m_axi_araddr,output[7:0]m_axi_arlen,
  output[2:0]m_axi_arsize,output[1:0]m_axi_arburst,output m_axi_arvalid,input m_axi_arready,
  input[ID_WIDTH-1:0]m_axi_rid,input[127:0]m_axi_rdata,input[1:0]m_axi_rresp,input m_axi_rlast,
  input m_axi_rvalid,output m_axi_rready);
  xgspon_olt_dma128 #(.ADDR_WIDTH(ADDR_WIDTH),.ID_WIDTH(ID_WIDTH)) i(.*);
endmodule
module xgspon_onu_axis128_to_axis32(input clk,rst,input[127:0]s_tdata,input[15:0]s_tkeep,
 input s_tlast,s_tvalid,output s_tready,output[31:0]m_tdata,output[3:0]m_tkeep,
 output m_tlast,m_tvalid,input m_tready);
 xgspon_axis128_to_axis32 i(.*); endmodule
module xgspon_onu_axis32_to_axis128(input clk,rst,input[31:0]s_tdata,input[3:0]s_tkeep,
 input s_tlast,s_tvalid,output s_tready,output[127:0]m_tdata,output[15:0]m_tkeep,
 output m_tlast,m_tvalid,input m_tready);
 xgspon_axis32_to_axis128 i(.*); endmodule
module xgspon_onu_async_fifo #(parameter DATA_WIDTH=128,KEEP_WIDTH=16,DEPTH=512)(
 input s_clk,s_resetn,input[DATA_WIDTH-1:0]s_tdata,input[KEEP_WIDTH-1:0]s_tkeep,input s_tlast,s_tvalid,
 output s_tready,input m_clk,m_resetn,output[DATA_WIDTH-1:0]m_tdata,output[KEEP_WIDTH-1:0]m_tkeep,
 output m_tlast,m_tvalid,input m_tready);
 xgspon_axis_async_fifo #(.DATA_WIDTH(DATA_WIDTH),.KEEP_WIDTH(KEEP_WIDTH),.DEPTH(DEPTH)) i(.*); endmodule
module xgspon_onu_cdc_bus #(parameter WIDTH=1)(input src_clk,input[WIDTH-1:0]src_data,input dest_clk,
 output[WIDTH-1:0]dest_data);xgspon_cdc_static_bus #(.WIDTH(WIDTH)) i(.*);endmodule
module xgspon_onu_scrambler32(input clk,rst,frame_start,input[50:0]seed,input[31:0]s_tdata,
 input[3:0]s_tkeep,input s_tlast,s_tvalid,output s_tready,output[31:0]m_tdata,output[3:0]m_tkeep,
 output m_tlast,m_tvalid,input m_tready);xgspon_scrambler32 i(.*);endmodule
