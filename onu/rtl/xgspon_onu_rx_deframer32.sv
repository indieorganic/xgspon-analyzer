module xgspon_onu_rx_deframer32(
 input clk,rst,enable,input[63:0]psync,input[31:0]payload_bytes,input[31:0]rx_data,
 output reg[31:0]m_tdata,output reg[3:0]m_tkeep,output reg m_tlast,m_tvalid,input m_tready,
 output reg locked,output reg[50:0]current_sfc);
 localparam SEARCH=0,VERIFY=1,SFC0=2,SFC1=3,OC0=4,OC1=5,PAY=6;reg[2:0]state;
 localparam[63:0]SCR=64'h0f0f0f0f0f0f0f0f;reg[63:0]sfc_raw;reg[31:0]words_left;
 reg[57:0]lfsr,work;reg[31:0]decoded;reg[63:0]sfc_comb;reg feedback;integer i;
 always @*begin sfc_comb={sfc_raw[63:32],rx_data^SCR[31:0]};work=lfsr;decoded=0;for(i=0;i<32;i++)begin decoded[i]=rx_data[i]^work[57];feedback=work[57]^work[38];work={work[56:0],feedback};end end
 always @(posedge clk)begin
  if(rst)begin state<=SEARCH;m_tvalid<=0;m_tlast<=0;locked<=0;current_sfc<=0;sfc_raw<=0;words_left<=0;lfsr<=0;m_tkeep<=4'hf;m_tdata<=0;end
  else begin
   if(m_tvalid&&m_tready)m_tvalid<=0;
   case(state)
    SEARCH:if(enable&&rx_data==psync[63:32])state<=VERIFY;
    VERIFY:if(rx_data==psync[31:0])begin state<=SFC0;locked<=1;end else state<=SEARCH;
    SFC0:begin sfc_raw[63:32]<=rx_data^SCR[63:32];state<=SFC1;end
    SFC1:begin sfc_raw[31:0]<=rx_data^SCR[31:0];current_sfc<=sfc_comb[63:13];
      lfsr<={sfc_comb[63:13],7'h7f};state<=OC0;end
    OC0:state<=OC1;
    OC1:begin words_left<=(payload_bytes+3)>>2;state<=PAY;end
    PAY:if(!m_tvalid||m_tready)begin m_tdata<=decoded;m_tvalid<=1;m_tkeep<=4'hf;m_tlast<=(words_left==1);
      lfsr<=work;if(words_left!=0)words_left<=words_left-1;if(words_left==1)begin state<=SEARCH;locked<=0;end end
   endcase
  end
 end
endmodule
