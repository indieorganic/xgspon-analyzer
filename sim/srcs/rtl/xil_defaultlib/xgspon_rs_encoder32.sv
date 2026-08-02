// Streaming shortened RS(248,216) encoder for XGS-PON upstream bursts.
// Full blocks contain 54 data words followed by 8 parity words. The final
// shortened block may contain fewer data words and still emits 32 parity bytes.
module xgspon_rs_encoder32 (
  input  logic        clk,
  input  logic        rst,
  input  logic        fec_enable,
  input  logic [31:0] s_axis_tdata,
  input  logic        s_axis_tvalid,
  output logic        s_axis_tready,
  input  logic        s_axis_tlast,
  output logic [31:0] m_axis_tdata,
  output logic        m_axis_tvalid,
  input  logic        m_axis_tready,
  output logic        m_axis_tlast
);
  logic [255:0] parity;
  logic [5:0] data_word_count;
  logic [3:0] parity_word_count;
  logic final_block;
  logic parity_state;

  function automatic [7:0] gf_mul(input [7:0] a, input [7:0] b);
    logic [7:0] p, v, f;
    begin
      p = 0; v = a; f = b;
      for (int n = 0; n < 8; n++) begin
        if (f[0]) p ^= v;
        v = v[7] ? ((v << 1) ^ 8'h1d) : (v << 1);
        f >>= 1;
      end
      gf_mul = p;
    end
  endfunction

  function automatic [7:0] generator(input integer index);
    begin
      case (index)
         1: generator=8'h74;  2: generator=8'h40;
         3: generator=8'h34;  4: generator=8'hae;
         5: generator=8'h36;  6: generator=8'h7e;
         7: generator=8'h10;  8: generator=8'hc2;
         9: generator=8'ha2; 10: generator=8'h21;
        11: generator=8'h21; 12: generator=8'h9d;
        13: generator=8'hb0; 14: generator=8'hc5;
        15: generator=8'he1; 16: generator=8'h0c;
        17: generator=8'h3b; 18: generator=8'h37;
        19: generator=8'hfd; 20: generator=8'he4;
        21: generator=8'h94; 22: generator=8'h2f;
        23: generator=8'hb3; 24: generator=8'hb9;
        25: generator=8'h18; 26: generator=8'h8a;
        27: generator=8'hfd; 28: generator=8'h14;
        29: generator=8'h8e; 30: generator=8'h37;
        31: generator=8'hac; 32: generator=8'h58;
        default: generator=0;
      endcase
    end
  endfunction

  function automatic [255:0] update_symbol(
    input [255:0] current,
    input [7:0] symbol
  );
    logic [7:0] p [0:31];
    logic [7:0] feedback;
    logic [255:0] result;
    begin
      for (int i = 0; i < 32; i++)
        p[i] = current[255-i*8 -: 8];
      feedback = symbol ^ p[0];
      for (int i = 0; i < 31; i++)
        p[i] = p[i+1] ^ gf_mul(feedback, generator(i+1));
      p[31] = gf_mul(feedback, generator(32));
      result = 0;
      for (int i = 0; i < 32; i++)
        result[255-i*8 -: 8] = p[i];
      update_symbol = result;
    end
  endfunction

  function automatic [255:0] update_word(
    input [255:0] current,
    input [31:0] word
  );
    logic [255:0] next;
    begin
      next = current;
      for (int byte_index = 0; byte_index < 4; byte_index++)
        next = update_symbol(next, word[31-byte_index*8 -: 8]);
      update_word = next;
    end
  endfunction

  assign s_axis_tready = !parity_state &&
                         (!m_axis_tvalid || m_axis_tready);

  always_ff @(posedge clk) begin
    if (rst) begin
      parity <= 0;
      data_word_count <= 0;
      parity_word_count <= 0;
      final_block <= 0;
      parity_state <= 0;
      m_axis_tvalid <= 0;
      m_axis_tdata <= 0;
      m_axis_tlast <= 0;
    end
    else begin
      if (m_axis_tready)
        m_axis_tvalid <= 0;

      if (!parity_state && s_axis_tvalid && s_axis_tready) begin
        m_axis_tvalid <= 1;
        m_axis_tdata <= s_axis_tdata;
        m_axis_tlast <= fec_enable ? 1'b0 : s_axis_tlast;
        if (fec_enable) begin
          parity <= update_word(parity, s_axis_tdata);
          if ((data_word_count == 6'd53) || s_axis_tlast) begin
            parity_state <= 1;
            parity_word_count <= 0;
            final_block <= s_axis_tlast;
          end
          else
            data_word_count <= data_word_count + 1'b1;
        end
      end
      else if (parity_state && (!m_axis_tvalid || m_axis_tready)) begin
        m_axis_tvalid <= 1;
        m_axis_tdata <= parity[255-parity_word_count*32 -: 32];
        m_axis_tlast <= final_block && (parity_word_count == 7);
        if (parity_word_count == 7) begin
          parity_state <= 0;
          parity_word_count <= 0;
          data_word_count <= 0;
          parity <= 0;
        end
        else
          parity_word_count <= parity_word_count + 1'b1;
      end
    end
  end
endmodule
