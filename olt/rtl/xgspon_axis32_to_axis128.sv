module xgspon_axis32_to_axis128 (
  input wire clk, input wire rst,
  input wire [31:0] s_tdata, input wire [3:0] s_tkeep,
  input wire s_tlast, input wire s_tvalid, output wire s_tready,
  output wire [127:0] m_tdata, output wire [15:0] m_tkeep,
  output wire m_tlast, output wire m_tvalid, input wire m_tready
);
  reg [127:0] data_hold;
  reg [15:0] keep_hold;
  reg [1:0] index;
  reg valid_hold, last_hold;
  assign s_tready = !valid_hold || m_tready;
  assign m_tdata = data_hold;
  assign m_tkeep = keep_hold;
  assign m_tlast = last_hold;
  assign m_tvalid = valid_hold;
  always @(posedge clk) begin
    if (rst) begin data_hold <= 0; keep_hold <= 0; index <= 0; valid_hold <= 0; last_hold <= 0; end
    else begin
      if (valid_hold && m_tready) begin valid_hold <= 0; last_hold <= 0; end
      if (s_tvalid && s_tready) begin
        if (index == 0) begin data_hold <= 0; keep_hold <= 0; end
        data_hold[index*32 +: 32] <= s_tdata;
        keep_hold[index*4 +: 4] <= s_tkeep;
        if (s_tlast || (index == 3)) begin
          valid_hold <= 1; last_hold <= s_tlast; index <= 0;
        end else index <= index + 1;
      end
    end
  end
endmodule
