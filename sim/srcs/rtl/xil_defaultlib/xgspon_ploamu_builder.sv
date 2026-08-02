// XGS-PON upstream PLOAM constructor, ITU-T G.9807.1 C.11.3.4.
module xgspon_ploamu_builder (
  input  logic [1:0]   message_select, // 0=Serial_Number, 1=Registration, 2=Ack
  input  logic [9:0]   onu_id,
  input  logic [7:0]   sequence_number,
  input  logic [31:0]  vendor_id,
  input  logic [31:0]  vssn,
  input  logic [31:0]  random_delay,
  input  logic [287:0] registration_id,
  input  logic [7:0]   completion_code,
  input  logic [127:0] integrity_key,
  output logic [383:0] ploamu_message
);
  function automatic [7:0] gf_mul(input [7:0] a, input [7:0] b);
    logic [7:0] product, value, factor;
    begin
      product = 0; value = a; factor = b;
      for (int bit_index = 0; bit_index < 8; bit_index++) begin
        if (factor[0]) product ^= value;
        value = value[7] ? ((value << 1) ^ 8'h1b) : (value << 1);
        factor >>= 1;
      end
      gf_mul = product;
    end
  endfunction

  function automatic [7:0] aes_sbox(input [7:0] value);
    logic [7:0] inverse, power, rotated, exponent;
    begin
      if (value == 0)
        inverse = 0;
      else begin
        inverse = 1;
        power = value;
        exponent = 8'hfe;
        for (int bit_index = 0; bit_index < 8; bit_index++) begin
          if (exponent[bit_index]) inverse = gf_mul(inverse, power);
          power = gf_mul(power, power);
        end
      end
      rotated = {inverse[6:0], inverse[7]};
      aes_sbox = inverse ^ rotated;
      for (int rotation = 0; rotation < 3; rotation++) begin
        rotated = {rotated[6:0], rotated[7]};
        aes_sbox ^= rotated;
      end
      aes_sbox ^= 8'h63;
    end
  endfunction

  function automatic [7:0] round_constant(input integer round_number);
    logic [7:0] value;
    begin
      value = 1;
      for (int index = 1; index < round_number; index++)
        value = value[7] ? ((value << 1) ^ 8'h1b) : (value << 1);
      round_constant = value;
    end
  endfunction

  function automatic [127:0] aes_encrypt(
    input logic [127:0] plaintext,
    input logic [127:0] key
  );
    logic [7:0] state [0:15];
    logic [7:0] shifted [0:15];
    logic [7:0] round_key [0:15];
    logic [7:0] next_key [0:15];
    logic [7:0] key_temp [0:3];
    logic [7:0] a0, a1, a2, a3;
    logic [127:0] ciphertext;
    begin
      for (int index = 0; index < 16; index++) begin
        state[index] = plaintext[127-index*8 -: 8] ^
                       key[127-index*8 -: 8];
        round_key[index] = key[127-index*8 -: 8];
      end
      for (int round_number = 1; round_number <= 10; round_number++) begin
        for (int column = 0; column < 4; column++)
          for (int row = 0; row < 4; row++)
            shifted[4*column+row] =
                aes_sbox(state[4*((column+row)%4)+row]);
        if (round_number < 10) begin
          for (int column = 0; column < 4; column++) begin
            a0 = shifted[4*column];     a1 = shifted[4*column+1];
            a2 = shifted[4*column+2];   a3 = shifted[4*column+3];
            state[4*column] = gf_mul(a0, 2) ^ gf_mul(a1, 3) ^ a2 ^ a3;
            state[4*column+1] = a0 ^ gf_mul(a1, 2) ^ gf_mul(a2, 3) ^ a3;
            state[4*column+2] = a0 ^ a1 ^ gf_mul(a2, 2) ^ gf_mul(a3, 3);
            state[4*column+3] = gf_mul(a0, 3) ^ a1 ^ a2 ^ gf_mul(a3, 2);
          end
        end
        else
          for (int index = 0; index < 16; index++)
            state[index] = shifted[index];
        key_temp[0] = aes_sbox(round_key[13]) ^
                      round_constant(round_number);
        key_temp[1] = aes_sbox(round_key[14]);
        key_temp[2] = aes_sbox(round_key[15]);
        key_temp[3] = aes_sbox(round_key[12]);
        for (int index = 0; index < 4; index++)
          next_key[index] = round_key[index] ^ key_temp[index];
        for (int index = 4; index < 16; index++)
          next_key[index] = round_key[index] ^ next_key[index-4];
        for (int index = 0; index < 16; index++) begin
          round_key[index] = next_key[index];
          state[index] ^= next_key[index];
        end
      end
      ciphertext = 0;
      for (int index = 0; index < 16; index++)
        ciphertext[127-index*8 -: 8] = state[index];
      aes_encrypt = ciphertext;
    end
  endfunction

  function automatic [127:0] cmac_double(input [127:0] value);
    begin
      cmac_double = {value[126:0], 1'b0};
      if (value[127]) cmac_double[7:0] ^= 8'h87;
    end
  endfunction

  function automatic [63:0] upstream_mic(
    input logic [319:0] content,
    input logic [127:0] key
  );
    logic [127:0] subkey1, subkey2, chain, final_block;
    begin
      subkey1 = cmac_double(aes_encrypt(0, key));
      subkey2 = cmac_double(subkey1);
      chain = aes_encrypt({8'h02, content[319:200]}, key);
      chain = aes_encrypt(chain ^ content[199:72], key);
      final_block = {content[71:0], 8'h80, 48'd0};
      chain = aes_encrypt(chain ^ final_block ^ subkey2, key);
      upstream_mic = chain[127:64];
    end
  endfunction

  logic [319:0] content;
  logic [63:0] mic;

  always_comb begin
    content = 0;
    unique case (message_select)
      2'd0: begin
        content[319 -: 16] = 16'h03ff;
        content[303 -: 8] = 8'h01;
        content[295 -: 8] = 8'h00;
        content[287 -: 32] = vendor_id;
        content[255 -: 32] = vssn;
        content[223 -: 32] = random_delay;
        // Octet 37 advertises 9.95328-Gbit/s upstream capability.
        content[31:24] = 8'h02;
      end
      2'd1: begin
        content[319 -: 16] = {6'd0, onu_id};
        content[303 -: 8] = 8'h02;
        content[295 -: 8] = sequence_number;
        content[287:0] = registration_id;
      end
      default: begin
        content[319 -: 16] = {6'd0, onu_id};
        content[303 -: 8] = 8'h09;
        content[295 -: 8] = sequence_number;
        content[287 -: 8] = completion_code;
      end
    endcase
    mic = upstream_mic(content, integrity_key);
    ploamu_message = {content, mic};
  end
endmodule
