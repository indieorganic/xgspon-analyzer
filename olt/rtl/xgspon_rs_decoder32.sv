// XGS-PON RS(248,216) receive framing. This stage removes the 32 parity bytes
// from each full or shortened codeword. Error correction is added separately;
// the transmitted parity is checked by the simulation reference scoreboard.
module xgspon_rs_decoder32 (
  input  logic        clk,
  input  logic        rst,
  input  logic        fec_enable,
  input  logic [15:0] grant_size,
  input  logic [31:0] s_axis_tdata,
  input  logic        s_axis_tvalid,
  output logic        s_axis_tready,
  input  logic        s_axis_tlast,
  output logic [31:0] m_axis_tdata,
  output logic        m_axis_tvalid,
  input  logic        m_axis_tready,
  output logic        m_axis_tlast
);
  logic [7:0] block_data_words;
  logic [3:0] parity_words;
  logic [15:0] burst_data_words;
  logic parity_state;
  wire [15:0] expected_data_words = (grant_size << 2) + 16'd2;

  assign s_axis_tready = !m_axis_tvalid || m_axis_tready;

  always_ff @(posedge clk) begin
    if (rst) begin
      block_data_words <= 0;
      parity_words <= 0;
      burst_data_words <= 0;
      parity_state <= 0;
      m_axis_tdata <= 0;
      m_axis_tvalid <= 0;
      m_axis_tlast <= 0;
    end
    else begin
      if (m_axis_tready)
        m_axis_tvalid <= 0;

      if (s_axis_tvalid && s_axis_tready) begin
        if (!fec_enable) begin
          m_axis_tdata <= s_axis_tdata;
          m_axis_tvalid <= 1;
          m_axis_tlast <= s_axis_tlast;
        end
        else if (!parity_state) begin
          m_axis_tdata <= s_axis_tdata;
          m_axis_tvalid <= 1;
          m_axis_tlast <= (burst_data_words == expected_data_words-1);
          burst_data_words <= burst_data_words + 1'b1;
          if ((block_data_words == 53) ||
              (burst_data_words == expected_data_words-1)) begin
            parity_state <= 1;
            parity_words <= 0;
          end
          else
            block_data_words <= block_data_words + 1'b1;
        end
        else begin
          if (parity_words == 7) begin
            parity_state <= 0;
            parity_words <= 0;
            block_data_words <= 0;
            if (s_axis_tlast)
              burst_data_words <= 0;
          end
          else
            parity_words <= parity_words + 1'b1;
        end
      end
    end
  end
endmodule
