module xgspon_scrambler32 (
  input wire clk, input wire rst, input wire frame_start, input wire [50:0] seed,
  input wire [31:0] s_tdata, input wire [3:0] s_tkeep,
  input wire s_tlast, input wire s_tvalid, output wire s_tready,
  output wire [31:0] m_tdata, output wire [3:0] m_tkeep,
  output wire m_tlast, output wire m_tvalid, input wire m_tready
);
  reg [57:0] lfsr, work;
  reg [31:0] data_reg, result;
  reg [3:0] keep_reg;
  reg last_reg, valid_reg, feedback;
  integer i;
  assign s_tready=!valid_reg||m_tready;
  assign m_tdata=data_reg; assign m_tkeep=keep_reg;
  assign m_tlast=last_reg; assign m_tvalid=valid_reg;
  always @* begin
    work=frame_start ? {seed,7'h7f}:lfsr; result=0;
    for(i=0;i<32;i=i+1) begin
      result[i]=s_tdata[i]^work[57]; feedback=work[57]^work[38];
      work={work[56:0],feedback};
    end
  end
  always @(posedge clk) begin
    if(rst) begin lfsr<={51'h7ffffffffffff,7'h7f}; valid_reg<=0; data_reg<=0; keep_reg<=0; last_reg<=0; end
    else begin
      if(m_tready) valid_reg<=0;
      if(s_tvalid&&s_tready) begin lfsr<=work; data_reg<=result; keep_reg<=s_tkeep;
        last_reg<=s_tlast; valid_reg<=1; end
    end
  end
endmodule
