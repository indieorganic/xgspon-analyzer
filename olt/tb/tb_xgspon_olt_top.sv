`timescale 1ns/1ps
module tb_xgspon_olt_top;
  import "DPI-C" context task olt_ps_run(output int result);
  localparam AW=40; localparam IW=4; localparam TX_BASE=16'h1000; localparam RX_BASE=16'h2000;
  reg axi_aclk=0,axi_aresetn=0,gtwiz_reset_clk=0,gtwiz_reset=1;
  always #2.5 axi_aclk=~axi_aclk; always #2 gtwiz_reset_clk=~gtwiz_reset_clk;
  reg [11:0] awaddr=0,araddr=0;reg awvalid=0,arvalid=0;wire awready,arready;
  reg [31:0] wdata=0;reg [3:0] wstrb=0;reg wvalid=0;wire wready;
  wire [1:0] bresp,rresp;wire bvalid,rvalid;reg bready=1,rready=1;wire [31:0] rdata;wire irq;
  wire [IW-1:0] mid_awid,mid_arid;wire [AW-1:0] ma_awaddr,ma_araddr;wire [7:0] ma_awlen,ma_arlen;
  wire [2:0] ma_awsize,ma_arsize;wire [1:0] ma_awburst,ma_arburst;wire ma_awvalid,ma_arvalid;
  reg ma_awready=0,ma_arready=0;wire [127:0] ma_wdata;wire [15:0] ma_wstrb;wire ma_wlast,ma_wvalid;
  reg ma_wready=0;reg [IW-1:0] ma_bid=1,ma_rid=0;reg [1:0] ma_bresp=0,ma_rresp=0;
  reg ma_bvalid=0;wire ma_bready;reg [127:0] ma_rdata=0;reg ma_rlast=0,ma_rvalid=0;wire ma_rready;
  wire gthtxn,gthtxp;wire [3:0] awcache,arcache,awqos,arqos;wire [2:0] awprot,arprot;
  byte unsigned memory[0:65535];integer errors=0;

  xgspon_olt_top #(.AXI_ADDR_WIDTH(AW),.AXI_ID_WIDTH(IW)) dut(
    .axi_aclk(axi_aclk),.axi_aresetn(axi_aresetn),.gtwiz_reset_clk(gtwiz_reset_clk),.gtwiz_reset(gtwiz_reset),
    .mgtrefclk0_p(1'b0),.mgtrefclk0_n(1'b1),.gthrxn(1'b0),.gthrxp(1'b1),.gthtxn(gthtxn),.gthtxp(gthtxp),.irq(irq),
    .s_axil_awaddr(awaddr),.s_axil_awvalid(awvalid),.s_axil_awready(awready),.s_axil_wdata(wdata),
    .s_axil_wstrb(wstrb),.s_axil_wvalid(wvalid),.s_axil_wready(wready),.s_axil_bresp(bresp),
    .s_axil_bvalid(bvalid),.s_axil_bready(bready),.s_axil_araddr(araddr),.s_axil_arvalid(arvalid),
    .s_axil_arready(arready),.s_axil_rdata(rdata),.s_axil_rresp(rresp),.s_axil_rvalid(rvalid),.s_axil_rready(rready),
    .m_axi_awid(mid_awid),.m_axi_awaddr(ma_awaddr),.m_axi_awlen(ma_awlen),.m_axi_awsize(ma_awsize),
    .m_axi_awburst(ma_awburst),.m_axi_awvalid(ma_awvalid),.m_axi_awready(ma_awready),.m_axi_wdata(ma_wdata),
    .m_axi_wstrb(ma_wstrb),.m_axi_wlast(ma_wlast),.m_axi_wvalid(ma_wvalid),.m_axi_wready(ma_wready),
    .m_axi_bid(ma_bid),.m_axi_bresp(ma_bresp),.m_axi_bvalid(ma_bvalid),.m_axi_bready(ma_bready),
    .m_axi_arid(mid_arid),.m_axi_araddr(ma_araddr),.m_axi_arlen(ma_arlen),.m_axi_arsize(ma_arsize),
    .m_axi_arburst(ma_arburst),.m_axi_arvalid(ma_arvalid),.m_axi_arready(ma_arready),.m_axi_rid(ma_rid),
    .m_axi_rdata(ma_rdata),.m_axi_rresp(ma_rresp),.m_axi_rlast(ma_rlast),.m_axi_rvalid(ma_rvalid),
    .m_axi_rready(ma_rready),.m_axi_awcache(awcache),.m_axi_awprot(awprot),.m_axi_awqos(awqos),
    .m_axi_arcache(arcache),.m_axi_arprot(arprot),.m_axi_arqos(arqos));

  task axil_write(input [11:0] address,input [31:0] value);
    begin
      @(posedge axi_aclk);awaddr<=address;wdata<=value;wstrb<=4'hf;awvalid<=1;wvalid<=1;
      while(!(awready&&wready))@(posedge axi_aclk);
      @(posedge axi_aclk);awvalid<=0;wvalid<=0;
      while(!bvalid)@(posedge axi_aclk);
      if(bresp!=0)begin $error("AXIL write error at %h",address);errors++;end
    end
  endtask
  task axil_read(input [11:0] address,output [31:0] value);
    begin
      @(posedge axi_aclk);araddr<=address;arvalid<=1;
      while(!arready)@(posedge axi_aclk);
      @(posedge axi_aclk);arvalid<=0;
      while(!rvalid)@(posedge axi_aclk);value=rdata;
      if(rresp!=0)begin $error("AXIL read error at %h",address);errors++;end
    end
  endtask
  task put_word(input integer address,input [31:0] value);
    begin memory[address]=value[7:0];memory[address+1]=value[15:8];memory[address+2]=value[23:16];memory[address+3]=value[31:24];end
  endtask
  function automatic [31:0] get_word(input integer address);
    get_word={memory[address+3],memory[address+2],memory[address+1],memory[address]};
  endfunction
  function automatic [127:0] get_beat(input integer address);
    integer j;begin for(j=0;j<16;j++)get_beat[j*8+:8]=memory[address+j];end
  endfunction

  reg read_active=0;integer read_addr,read_count,read_len;
  reg write_active=0;integer write_addr,write_count,write_len,j;
  always @(posedge axi_aclk) begin
    ma_arready<=!read_active&&!ma_rvalid;
    if(ma_arvalid&&ma_arready)begin read_active<=1;read_addr<=ma_araddr;read_count<=0;read_len<=ma_arlen;end
    if(read_active&&!ma_rvalid)begin ma_rdata<=get_beat(read_addr);ma_rlast<=(read_count==read_len);ma_rvalid<=1;end
    if(ma_rvalid&&ma_rready)begin ma_rvalid<=0;if(ma_rlast)read_active<=0;else begin read_addr<=read_addr+16;read_count<=read_count+1;end end
    ma_awready<=!write_active&&!ma_bvalid;
    if(ma_awvalid&&ma_awready)begin write_active<=1;write_addr<=ma_awaddr;write_count<=0;write_len<=ma_awlen;end
    ma_wready<=write_active;
    if(ma_wvalid&&ma_wready)begin
      for(j=0;j<16;j++)if(ma_wstrb[j])memory[write_addr+j]<=ma_wdata[j*8+:8];
      if(ma_wlast)begin
        if(write_count!=write_len)begin $error("early WLAST");errors++;end
        write_active<=0;ma_bvalid<=1;
      end else begin write_addr<=write_addr+16;write_count<=write_count+1;end
    end
    if(ma_bvalid&&ma_bready)ma_bvalid<=0;
  end

  task wait_irq_bit(input [4:0] mask);
    reg [31:0] value;integer timeout;begin
      timeout=0;value=0;
      while(((value&mask)==0)&&(timeout<10000))begin axil_read(12'h014,value);timeout++;end
      if(timeout==10000)begin $error("timeout waiting IRQ mask %h",mask);errors++;end
    end
  endtask

  task check_tx_frame;
    integer k,start,n,b;reg [57:0] lfsr;reg [31:0] decoded,expected,coded;reg fb;
    begin
      start=-1;
      for(k=0;k<dut.gth_i.tx_count-1;k++)if(dut.gth_i.tx_log[k]==32'hc5e51840&&dut.gth_i.tx_log[k+1]==32'hfd59bb49)start=k;
      if(start<0)begin $error("downstream PSync not observed");errors++;end
      else begin
        lfsr={51'd0,7'h7f};
        for(n=0;n<8;n++)begin
          coded=dut.gth_i.tx_log[start+6+n];decoded=0;
          for(b=0;b<32;b++)begin decoded[b]=coded[b]^lfsr[57];fb=lfsr[57]^lfsr[38];lfsr={lfsr[56:0],fb};end
          expected=32'h10000000+n;
          if(decoded!==expected)begin $error("TX payload word %0d expected %h got %h",n,expected,decoded);errors++;end
        end
      end
    end
  endtask

  task olt_axil_write(input int unsigned address,input int unsigned data);axil_write(address[11:0],data);endtask
  task olt_axil_read(input int unsigned address,output int unsigned data);reg[31:0]v;begin axil_read(address[11:0],v);data=v;end endtask
  task olt_mem_write(input int unsigned address,input int unsigned data);put_word(address,data);endtask
  function int unsigned olt_mem_read(input int unsigned address);olt_mem_read=get_word(address);endfunction
  task olt_wait_cycles(input int unsigned cycles);repeat(cycles)@(posedge axi_aclk);endtask
  task olt_check_frame;check_tx_frame();endtask
  export "DPI-C" task olt_axil_write;
  export "DPI-C" task olt_axil_read;
  export "DPI-C" task olt_mem_write;
  export "DPI-C" function olt_mem_read;
  export "DPI-C" task olt_wait_cycles;
  export "DPI-C" task olt_check_frame;

  integer n,dpi_errors;
  initial begin
    for(n=0;n<65536;n++)memory[n]=0;
    repeat(8)@(posedge axi_aclk);axi_aresetn<=1;gtwiz_reset<=0;
    repeat(20)@(posedge axi_aclk);
    olt_ps_run(dpi_errors);errors+=dpi_errors;
    if(errors==0)$display("TEST PASSED: C/DPI PS replay, AXI-Lite defaults, 128-bit TX/RX DMA, PSBd, scrambling, delimiter alignment, and IRQ");
    else $display("TEST FAILED: %0d errors",errors);
    $finish(errors!=0);
  end
  initial begin #500000;$fatal(1,"global timeout");end
endmodule
