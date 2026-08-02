`timescale 1ns/1ps
module gtwizard_ultrascale_0_onu_top(
 input mgtrefclk0_x0y1_p,mgtrefclk0_x0y1_n,ch0_gthrxn_in,ch0_gthrxp_in,
 output ch0_gthtxn_out,ch0_gthtxp_out,input hb_gtwiz_reset_clk_freerun_in,hb_gtwiz_reset_all_in,
 output reg tx_usrclk2_out=0,output reg tx_reset_out=1,input[31:0]userdata_tx_in,
 output reg rx_usrclk2_out=0,output reg rx_reset_out=1,output reg[31:0]userdata_rx_out=32'haaaaaaaa,
 input rx_data_good);
 assign ch0_gthtxn_out=userdata_tx_in[0];assign ch0_gthtxp_out=~userdata_tx_in[0];
 always #1.6075 tx_usrclk2_out=~tx_usrclk2_out;always #1.6075 rx_usrclk2_out=~rx_usrclk2_out;
 integer rc=0;always @(posedge hb_gtwiz_reset_clk_freerun_in)if(hb_gtwiz_reset_all_in)begin rc<=0;tx_reset_out<=1;rx_reset_out<=1;end
  else if(rc<8)rc<=rc+1;else begin tx_reset_out<=0;rx_reset_out<=0;end
 integer tx_count=0;reg[31:0]tx_log[0:4095];always @(posedge tx_usrclk2_out)if(!tx_reset_out)begin tx_log[tx_count]<=userdata_tx_in;tx_count<=tx_count+1;end
 reg inject_ds=0;reg[4:0]state=0,index=0;reg[57:0]lfsr;reg[31:0]plain,coded;reg fb;integer b;
 function automatic[63:0]hec0;input[50:0]body;begin hec0={body,13'd0};end endfunction
 always @(posedge rx_usrclk2_out)begin
  if(rx_reset_out)begin state<=0;index<=0;userdata_rx_out<=32'haaaaaaaa;lfsr<={51'd0,7'h7f};end else case(state)
   0:begin userdata_rx_out<=32'haaaaaaaa;if(inject_ds)begin state<=1;inject_ds<=0;end end
   1:begin userdata_rx_out<=32'hc5e51840;state<=2;end
   2:begin userdata_rx_out<=32'hfd59bb49;state<=3;end
   3:begin userdata_rx_out<=32'h0f0f0f0f;state<=4;end
   4:begin userdata_rx_out<=32'h0f0f0f0f;state<=5;end
   5:begin userdata_rx_out<=32'h030d1b59;state<=6;end
   6:begin userdata_rx_out<=32'h4d2a1ef0;state<=7;index<=0;lfsr<={51'd0,7'h7f};end
   7:begin plain=32'h70000000+index;coded=0;for(b=0;b<32;b++)begin coded[b]=plain[b]^lfsr[57];fb=lfsr[57]^lfsr[38];lfsr={lfsr[56:0],fb};end
     userdata_rx_out<=coded;if(index==7)state<=8;else index<=index+1;end
   default:userdata_rx_out<=32'haaaaaaaa;
  endcase
 end
endmodule
