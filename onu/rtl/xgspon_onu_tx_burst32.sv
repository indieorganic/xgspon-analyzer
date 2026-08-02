module xgspon_onu_tx_burst32(
 input clk,rst,enable,input[31:0]response_cycles,eqd_cycles,input[50:0]seed,
 input[63:0]preamble,delimiter,input[7:0]preamble_count,input[3:0]preamble_length,delimiter_length,
 input[31:0]s_tdata,input[3:0]s_tkeep,input s_tlast,s_tvalid,output s_tready,
 output reg[31:0]m_tdata,output reg[3:0]m_tkeep,output reg m_tlast,m_tvalid,input m_tready,
 output wire burst_active);
 localparam IDLE=0,WAIT=1,PRE=2,DELIM=3,PAY=4;reg[2:0]state;reg[31:0]delay;
 reg[7:0]repeat_index;reg word_index;reg[57:0]lfsr,work;reg[31:0]coded;reg feedback;integer i;
 wire fire=m_tvalid&&m_tready;wire pre_two=preamble_length>4;wire delim_two=delimiter_length>4;
 assign s_tready=(state==PAY)&&m_tready;assign burst_active=(state!=IDLE)&&(state!=WAIT);
 function automatic[3:0]keep_for(input[3:0]len,input second);reg[3:0]n;begin n=second?len-4:len;
  case(n)1:keep_for=4'b1000;2:keep_for=4'b1100;3:keep_for=4'b1110;default:keep_for=4'b1111;endcase end endfunction
 always @*begin work=lfsr;coded=0;for(i=0;i<32;i++)begin coded[i]=s_tdata[i]^work[57];feedback=work[57]^work[38];work={work[56:0],feedback};end end
 always @*begin m_tdata=0;m_tkeep=0;m_tlast=0;m_tvalid=0;case(state)
  PRE:begin m_tvalid=1;m_tdata=word_index?preamble[31:0]:preamble[63:32];m_tkeep=keep_for(preamble_length,word_index);end
  DELIM:begin m_tvalid=1;m_tdata=word_index?delimiter[31:0]:delimiter[63:32];m_tkeep=keep_for(delimiter_length,word_index);end
  PAY:begin m_tvalid=s_tvalid;m_tdata=coded;m_tkeep=s_tkeep;m_tlast=s_tlast;end default:;endcase end
 always @(posedge clk)begin
  if(rst)begin state<=IDLE;delay<=0;repeat_index<=0;word_index<=0;lfsr<={51'd0,7'h7f};end else case(state)
   IDLE:if(enable&&s_tvalid)begin state<=WAIT;delay<=response_cycles+eqd_cycles;end
   WAIT:if(delay==0)begin repeat_index<=0;word_index<=0;lfsr<={seed,7'h7f};
     if(preamble_count!=0)state<=PRE;else if(delimiter_length!=0)state<=DELIM;else state<=PAY;end else delay<=delay-1;
   PRE:if(fire)begin if(pre_two&&!word_index)word_index<=1;else begin word_index<=0;
     if(repeat_index==preamble_count-1)state<=(delimiter_length==0)?PAY:DELIM;else repeat_index<=repeat_index+1;end end
   DELIM:if(fire)begin if(delim_two&&!word_index)word_index<=1;else begin word_index<=0;state<=PAY;end end
   PAY:if(fire)begin lfsr<=work;if(s_tlast)state<=IDLE;end default:state<=IDLE;endcase
 end
endmodule
