`timescale 1ns/1ps
module tb_xgspon_onu_top;
 import "DPI-C" context task onu_ps_run(output int result);
 localparam AW=40,IW=4,TXB=16'h1000,RXB=16'h2000;reg clk=0,rstn=0,gclk=0,grst=1;always#2.5 clk=~clk;always#2 gclk=~gclk;
 reg[11:0]awa=0,ara=0;reg awv=0,arv=0;wire awr,arr;reg[31:0]wd=0;reg[3:0]ws=0;reg wv=0;wire wr;
 wire[1:0]br,rr;wire bv,rv;reg bready=1,rready=1;wire[31:0]rd;wire irq;
 wire[IW-1:0]awid,arid;wire[AW-1:0]awaddr,araddr;wire[7:0]awlen,arlen;wire[2:0]awsize,arsize;wire[1:0]awburst,arburst;
 wire awvalid,arvalid;reg awready=0,arready=0;wire[127:0]wdata;wire[15:0]wstrb;wire wlast,wvalid;reg wready=0;
 reg[IW-1:0]bid=1,rid=0;reg[1:0]bresp=0,rresp=0;reg bvalid=0;wire bmready;reg[127:0]rdata=0;reg rlast=0,rvalid=0;wire rmready;
 wire[3:0]dummy4a,dummy4b,dummy4c,dummy4d;wire[2:0]dummy3a,dummy3b;byte unsigned mem[0:65535];integer errors=0,j;
 xgspon_onu_top #(.AXI_ADDR_WIDTH(AW),.AXI_ID_WIDTH(IW))dut(.axi_aclk(clk),.axi_aresetn(rstn),.gtwiz_reset_clk(gclk),.gtwiz_reset(grst),
  .mgtrefclk0_p(1'b0),.mgtrefclk0_n(1'b1),.gthrxn(1'b0),.gthrxp(1'b1),.gthtxn(),.gthtxp(),.irq(irq),
  .s_axil_awaddr(awa),.s_axil_awvalid(awv),.s_axil_awready(awr),.s_axil_wdata(wd),.s_axil_wstrb(ws),.s_axil_wvalid(wv),.s_axil_wready(wr),
  .s_axil_bresp(br),.s_axil_bvalid(bv),.s_axil_bready(bready),.s_axil_araddr(ara),.s_axil_arvalid(arv),.s_axil_arready(arr),
  .s_axil_rdata(rd),.s_axil_rresp(rr),.s_axil_rvalid(rv),.s_axil_rready(rready),.m_axi_awid(awid),.m_axi_awaddr(awaddr),
  .m_axi_awlen(awlen),.m_axi_awsize(awsize),.m_axi_awburst(awburst),.m_axi_awvalid(awvalid),.m_axi_awready(awready),
  .m_axi_wdata(wdata),.m_axi_wstrb(wstrb),.m_axi_wlast(wlast),.m_axi_wvalid(wvalid),.m_axi_wready(wready),.m_axi_bid(bid),
  .m_axi_bresp(bresp),.m_axi_bvalid(bvalid),.m_axi_bready(bmready),.m_axi_arid(arid),.m_axi_araddr(araddr),.m_axi_arlen(arlen),
  .m_axi_arsize(arsize),.m_axi_arburst(arburst),.m_axi_arvalid(arvalid),.m_axi_arready(arready),.m_axi_rid(rid),.m_axi_rdata(rdata),
  .m_axi_rresp(rresp),.m_axi_rlast(rlast),.m_axi_rvalid(rvalid),.m_axi_rready(rmready),.m_axi_awcache(dummy4a),
  .m_axi_arcache(dummy4b),.m_axi_awqos(dummy4c),.m_axi_arqos(dummy4d),.m_axi_awprot(dummy3a),.m_axi_arprot(dummy3b));
 task write_reg(input[11:0]a,input[31:0]v);begin @(posedge clk);awa<=a;wd<=v;ws<=15;awv<=1;wv<=1;
  while(!(awr&&wr))@(posedge clk);@(posedge clk);awv<=0;wv<=0;while(!bv)@(posedge clk);if(br)begin $error("AXIL write %h",a);errors++;end end endtask
 task read_reg(input[11:0]a,output[31:0]v);begin @(posedge clk);ara<=a;arv<=1;while(!arr)@(posedge clk);@(posedge clk);arv<=0;
  while(!rv)@(posedge clk);v=rd;if(rr)begin $error("AXIL read %h",a);errors++;end end endtask
 task putw(input integer a,input[31:0]v);begin mem[a]=v[7:0];mem[a+1]=v[15:8];mem[a+2]=v[23:16];mem[a+3]=v[31:24];end endtask
 function automatic[31:0]getw(input integer a);getw={mem[a+3],mem[a+2],mem[a+1],mem[a]};endfunction
 function automatic[127:0]getbeat(input integer a);integer k;begin for(k=0;k<16;k++)getbeat[k*8+:8]=mem[a+k];end endfunction
 reg ra=0,wa=0;integer raddr,rc,rlen,waddr,wc,wlen;
 always @(posedge clk)begin
  arready<=!ra&&!rvalid;if(arvalid&&arready)begin ra<=1;raddr<=araddr;rc<=0;rlen<=arlen;end
  if(ra&&!rvalid)begin rdata<=getbeat(raddr);rlast<=(rc==rlen);rvalid<=1;end
  if(rvalid&&rmready)begin rvalid<=0;if(rlast)ra<=0;else begin raddr<=raddr+16;rc<=rc+1;end end
  awready<=!wa&&!bvalid;if(awvalid&&awready)begin wa<=1;waddr<=awaddr;wc<=0;wlen<=awlen;end wready<=wa;
  if(wvalid&&wready)begin for(j=0;j<16;j++)if(wstrb[j])mem[waddr+j]<=wdata[j*8+:8];
   if(wlast)begin if(wc!=wlen)begin $error("WLAST");errors++;end wa<=0;bvalid<=1;end else begin waddr<=waddr+16;wc<=wc+1;end end
  if(bvalid&&bmready)bvalid<=0;
 end
 task wait_event(input[4:0]mask);reg[31:0]v;integer t;begin v=0;t=0;while(!(v&mask)&&t<10000)begin read_reg(12'h014,v);t++;end
  if(t==10000)begin $error("event timeout %h",mask);errors++;end end endtask
 task check_burst;integer k,s,n,b;reg[57:0]l;reg[31:0]dec,cod,exp;reg fb;begin s=-1;
  for(k=0;k<dut.gth_i.tx_count;k++)if(dut.gth_i.tx_log[k]==32'ha37670c9)s=k;
  if(s<0)begin $error("delimiter missing");errors++;end else begin l={51'd0,7'h7f};for(n=0;n<8;n++)begin cod=dut.gth_i.tx_log[s+1+n];dec=0;
   for(b=0;b<32;b++)begin dec[b]=cod[b]^l[57];fb=l[57]^l[38];l={l[56:0],fb};end exp=32'h80000000+n;
   if(dec!==exp)begin $error("US word %0d expected %h got %h",n,exp,dec);errors++;end end end end endtask
 task onu_axil_write(input int unsigned address,input int unsigned data);write_reg(address[11:0],data);endtask
 task onu_axil_read(input int unsigned address,output int unsigned data);reg[31:0]v;begin read_reg(address[11:0],v);data=v;end endtask
 task onu_mem_write(input int unsigned address,input int unsigned data);putw(address,data);endtask
 function int unsigned onu_mem_read(input int unsigned address);onu_mem_read=getw(address);endfunction
 task onu_wait_cycles(input int unsigned cycles);repeat(cycles)@(posedge clk);endtask
 task onu_inject_downstream;dut.gth_i.inject_ds=1;endtask
 task onu_check_burst;check_burst();endtask
 export "DPI-C" task onu_axil_write;export "DPI-C" task onu_axil_read;export "DPI-C" task onu_mem_write;
 export "DPI-C" function onu_mem_read;export "DPI-C" task onu_wait_cycles;export "DPI-C" task onu_inject_downstream;export "DPI-C" task onu_check_burst;
 integer n,dpi_errors;initial begin for(n=0;n<65536;n++)mem[n]=0;repeat(8)@(posedge clk);rstn<=1;grst<=0;repeat(20)@(posedge clk);
  onu_ps_run(dpi_errors);errors+=dpi_errors;
  if(!errors)$display("TEST PASSED: C/DPI PS replay, ONU AXI-Lite defaults, downstream DMA/deframing, upstream DMA/burst overhead, scrambling, and IRQ");
  else $display("TEST FAILED: %0d errors",errors);$finish(errors!=0);end
 initial begin#500000;$fatal(1,"timeout");end
endmodule
