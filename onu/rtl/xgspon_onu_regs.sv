module xgspon_onu_regs #(parameter ADDR_WIDTH=12)(
 input aclk,aresetn,input[ADDR_WIDTH-1:0]s_axi_awaddr,input s_axi_awvalid,output s_axi_awready,
 input[31:0]s_axi_wdata,input[3:0]s_axi_wstrb,input s_axi_wvalid,output s_axi_wready,
 output reg[1:0]s_axi_bresp,output reg s_axi_bvalid,input s_axi_bready,
 input[ADDR_WIDTH-1:0]s_axi_araddr,input s_axi_arvalid,output s_axi_arready,
 output reg[31:0]s_axi_rdata,output reg[1:0]s_axi_rresp,output reg s_axi_rvalid,input s_axi_rready,
 input tx_busy,rx_busy,tx_done,rx_done,dma_error,ds_locked,input[50:0]current_sfc,
 output reg enable,soft_reset,tx_start,rx_start,output reg irq,
 output reg[63:0]tx_address,rx_address,output reg[31:0]tx_length,rx_length,ds_frame_bytes,
 output reg[31:0]vendor_id,vssn,output reg[15:0]xgem_port_id,output reg[9:0]onu_id,
 output reg[13:0]alloc_id,output reg[23:0]response_cycles,output reg[31:0]eqd_cycles,
 output reg[63:0]psync,preamble,delimiter,output reg[7:0]preamble_count,
 output reg[3:0]preamble_length,delimiter_length,output reg fec_enable);
 reg ah,wh;reg[ADDR_WIDTH-1:0]aa;reg[31:0]wd;reg[3:0]ws;reg[4:0]ie,is;
 assign s_axi_awready=!ah&&!s_axi_bvalid;assign s_axi_wready=!wh&&!s_axi_bvalid;
 assign s_axi_arready=!s_axi_rvalid;wire wf=ah&&wh&&!s_axi_bvalid;wire[11:0]wa={aa[11:2],2'b0};
 function automatic[31:0]merge(input[31:0]o,input[31:0]n,input[3:0]s);integer k;begin merge=o;for(k=0;k<4;k++)if(s[k])merge[k*8+:8]=n[k*8+:8];end endfunction
 always @(posedge aclk)begin
  if(!aresetn)begin ah<=0;wh<=0;s_axi_bvalid<=0;s_axi_rvalid<=0;s_axi_bresp<=0;s_axi_rresp<=0;
   enable<=0;soft_reset<=0;tx_start<=0;rx_start<=0;ie<=0;is<=0;tx_address<=0;rx_address<=0;
   tx_length<=520;rx_length<=135432;ds_frame_bytes<=135432;vendor_id<=32'h12345678;vssn<=32'h12345678;
   xgem_port_id<=16'h1001;onu_id<=10'h3ff;alloc_id<=14'h3fff;response_cycles<=24'd10800;eqd_cycles<=0;
   psync<=64'hc5e51840fd59bb49;preamble<=64'hbb521e2600000000;delimiter<=64'ha37670c900000000;
   preamble_count<=8'h40;preamble_length<=4;delimiter_length<=4;fec_enable<=0;s_axi_rdata<=0;
  end else begin
   tx_start<=0;rx_start<=0;soft_reset<=0;is<=is|{1'b0,dma_error,rx_done,tx_done,1'b0};
   if(s_axi_awready&&s_axi_awvalid)begin ah<=1;aa<=s_axi_awaddr;end
   if(s_axi_wready&&s_axi_wvalid)begin wh<=1;wd<=s_axi_wdata;ws<=s_axi_wstrb;end
   if(wf)begin ah<=0;wh<=0;s_axi_bvalid<=1;s_axi_bresp<=0;case(wa)
    12'h008:begin enable<=wd[0];soft_reset<=wd[1];tx_start<=wd[2];rx_start<=wd[3];end
    12'h010:ie<=wd[4:0];12'h014:is<=(is|{1'b0,dma_error,rx_done,tx_done,1'b0})&~wd[4:0];
    12'h020:tx_address[31:0]<=merge(tx_address[31:0],wd,ws);12'h024:tx_address[63:32]<=wd;12'h028:tx_length<=wd;
    12'h030:rx_address[31:0]<=merge(rx_address[31:0],wd,ws);12'h034:rx_address[63:32]<=wd;12'h038:rx_length<=wd;
    12'h040:ds_frame_bytes<=wd;12'h044:vendor_id<=wd;12'h048:vssn<=wd;
    12'h04c:begin xgem_port_id<=wd[15:0];onu_id<=wd[25:16];end
    12'h050:begin alloc_id<=wd[13:0];fec_enable<=wd[16];end
    12'h054:response_cycles<=wd[23:0];12'h058:eqd_cycles<=wd;
    12'h060:psync[31:0]<=wd;12'h064:psync[63:32]<=wd;12'h068:preamble[31:0]<=wd;12'h06c:preamble[63:32]<=wd;
    12'h070:delimiter[31:0]<=wd;12'h074:delimiter[63:32]<=wd;
    12'h078:begin preamble_count<=wd[7:0];preamble_length<=wd[11:8];delimiter_length<=wd[15:12];end
    default:s_axi_bresp<=2'b10;endcase end
   if(s_axi_bvalid&&s_axi_bready)s_axi_bvalid<=0;
   if(s_axi_arready&&s_axi_arvalid)begin s_axi_rvalid<=1;s_axi_rresp<=0;case({s_axi_araddr[11:2],2'b0})
    12'h000:s_axi_rdata<=32'h5847534e;12'h004:s_axi_rdata<=32'h00010000;12'h008:s_axi_rdata<={31'd0,enable};
    12'h00c:s_axi_rdata<={26'd0,ds_locked,dma_error,rx_done,tx_done,rx_busy,tx_busy};
    12'h010:s_axi_rdata<={27'd0,ie};12'h014:s_axi_rdata<={27'd0,is};12'h020:s_axi_rdata<=tx_address[31:0];
    12'h024:s_axi_rdata<=tx_address[63:32];12'h028:s_axi_rdata<=tx_length;12'h030:s_axi_rdata<=rx_address[31:0];
    12'h034:s_axi_rdata<=rx_address[63:32];12'h038:s_axi_rdata<=rx_length;12'h040:s_axi_rdata<=ds_frame_bytes;
    12'h044:s_axi_rdata<=vendor_id;12'h048:s_axi_rdata<=vssn;12'h04c:s_axi_rdata<={6'd0,onu_id,xgem_port_id};
    12'h050:s_axi_rdata<={15'd0,fec_enable,2'd0,alloc_id};12'h054:s_axi_rdata<={8'd0,response_cycles};
    12'h058:s_axi_rdata<=eqd_cycles;12'h05c:s_axi_rdata<=current_sfc[31:0];12'h060:s_axi_rdata<=psync[31:0];
    12'h064:s_axi_rdata<=psync[63:32];12'h068:s_axi_rdata<=preamble[31:0];12'h06c:s_axi_rdata<=preamble[63:32];
    12'h070:s_axi_rdata<=delimiter[31:0];12'h074:s_axi_rdata<=delimiter[63:32];
    12'h078:s_axi_rdata<={16'd0,delimiter_length,preamble_length,preamble_count};
    default:begin s_axi_rdata<=0;s_axi_rresp<=2'b10;end endcase end
   if(s_axi_rvalid&&s_axi_rready)s_axi_rvalid<=0;
  end
 end
 always @*irq=|(ie&is);
endmodule
