module xgspon_olt_rx_aligner32 (
  input wire clk, input wire rst, input wire arm,
  input wire [63:0] delimiter, input wire [3:0] delimiter_length,
  input wire [31:0] burst_bytes,
  input wire [31:0] rx_data,
  output reg [31:0] m_tdata, output reg [3:0] m_tkeep,
  output reg m_tlast, output reg m_tvalid, input wire m_tready,
  output reg locked
);
  reg [95:0] shift_reg;
  reg [63:0] active_delimiter;
  reg [3:0] active_length;
  reg [31:0] words_left;
  reg armed;
  reg [4:0] offset, match_offset;
  reg found;
  reg [63:0] mask, serialized;
  integer i;
  always @* begin
    case(active_length)
      1: mask=64'h00000000ff000000; 2: mask=64'h00000000ffff0000;
      3: mask=64'h00000000ffffff00; 4: mask=64'h00000000ffffffff;
      5: mask=64'hff000000ffffffff; 6: mask=64'hffff0000ffffffff;
      7: mask=64'hffffff00ffffffff; default: mask=64'hffffffffffffffff;
    endcase
    serialized={active_delimiter[31:0],active_delimiter[63:32]};
    found=0; match_offset=0;
    for(i=0;i<32;i=i+1)
      if(armed && !locked && active_length!=0 && ((shift_reg[i +: 64]&mask)==(serialized&mask))) begin
        found=1; match_offset=i[4:0];
      end
  end
  always @(posedge clk) begin
    if(rst) begin shift_reg<=0; active_delimiter<=0; active_length<=0; locked<=0; armed<=0;
      m_tvalid<=0; m_tlast<=0; words_left<=0; offset<=0; m_tdata<=0; m_tkeep<=4'hf; end
    else begin
      shift_reg<={rx_data,shift_reg[95:32]};
      if(arm) begin active_delimiter<=delimiter; active_length<=delimiter_length;
        words_left<=(burst_bytes+3)>>2; locked<=0; armed<=1; m_tvalid<=0; end
      if(!locked && found) begin locked<=1; armed<=0; offset<=match_offset; end
      if(m_tvalid && m_tready) m_tvalid<=0;
      if(locked && (!m_tvalid || m_tready)) begin
        m_tdata<=shift_reg[offset+((active_length>4)?32:0) +: 32];
        m_tkeep<=4'hf; m_tvalid<=1; m_tlast<=(words_left==1);
        if(words_left!=0) words_left<=words_left-1;
        if(words_left==1) locked<=0;
      end
    end
  end
endmodule
