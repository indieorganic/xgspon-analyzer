module xgspon_axis128_to_axis32 (
  input wire clk, input wire rst,
  input wire [127:0] s_tdata, input wire [15:0] s_tkeep,
  input wire s_tlast, input wire s_tvalid, output wire s_tready,
  output wire [31:0] m_tdata, output wire [3:0] m_tkeep,
  output wire m_tlast, output wire m_tvalid, input wire m_tready
);
  reg [127:0] data_hold;
  reg [15:0] keep_hold;
  reg last_hold, valid_hold;
  reg [1:0] index, last_index;
  assign s_tready = !valid_hold ||
                    (m_tready && valid_hold && (index == last_index));
  assign m_tvalid = valid_hold;
  assign m_tdata = data_hold[index*32 +: 32];
  assign m_tkeep = keep_hold[index*4 +: 4];
  assign m_tlast = last_hold && (index == last_index);
  always @(posedge clk) begin
    if (rst) begin valid_hold <= 0; index <= 0; last_index <= 3; end
    else begin
      if (s_tvalid && s_tready) begin
        data_hold <= s_tdata; keep_hold <= s_tkeep; last_hold <= s_tlast;
        valid_hold <= 1; index <= 0;
        if (s_tkeep[15:12] != 0) last_index <= 3;
        else if (s_tkeep[11:8] != 0) last_index <= 2;
        else if (s_tkeep[7:4] != 0) last_index <= 1;
        else last_index <= 0;
      end else if (m_tvalid && m_tready) begin
        if (index == last_index) begin valid_hold <= 0; index <= 0; end
        else index <= index + 1;
      end
    end
  end
endmodule
