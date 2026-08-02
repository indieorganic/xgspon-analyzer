// Per-ONU XGS-PON security context (G.9807.1 C.15).
module xgspon_security_context (
  input  logic         clk,
  input  logic         reset,

  input  logic         derive_valid,
  input  logic         secure_msk_valid,
  input  logic [127:0] secure_msk,
  input  logic [287:0] registration_id,
  input  logic [63:0]  serial_number,
  input  logic [63:0]  pon_tag,
  input  logic         commit_ploam_tx,
  input  logic         commit_ploam_rx,

  input  logic         downstream_seq_valid,
  input  logic         downstream_broadcast,
  input  logic [7:0]   downstream_seq,
  output logic         downstream_seq_accept,
  output logic         downstream_replay,
  input  logic         upstream_seq_advance,
  output logic [7:0]   upstream_sequence,

  input  logic         data_key_install,
  input  logic         data_key_broadcast,
  input  logic         data_key_index,
  input  logic [127:0] data_key_value,
  input  logic         data_key_confirm,

  input  logic         downstream_key_broadcast,
  input  logic [1:0]   downstream_key_index,
  output logic [127:0] downstream_encryption_key,
  output logic         downstream_encryption_valid,
  input  logic         upstream_key_broadcast,
  input  logic [1:0]   upstream_key_index,
  output logic [127:0] upstream_encryption_key,
  output logic         upstream_encryption_valid,

  output logic [127:0] msk,
  output logic [127:0] sk,
  output logic [127:0] pending_ploam_ik,
  output logic [127:0] active_ploam_tx_ik,
  output logic [127:0] active_ploam_rx_ik,
  output logic [127:0] kek,
  output logic         derived_keys_valid
);
  localparam logic [127:0] DEFAULT_KEY = {16{8'h55}};

  logic [127:0] unicast_keys [0:1];
  logic [127:0] broadcast_keys [0:1];
  logic [1:0] unicast_rx_valid, unicast_tx_valid;
  logic [1:0] broadcast_rx_valid, broadcast_tx_valid;
  logic [7:0] expected_unicast_seq, expected_broadcast_seq;

  function automatic [7:0] gf_mul(input [7:0] a, input [7:0] b);
    logic [7:0] product, value, factor;
    begin
      product = 0; value = a; factor = b;
      for (int bit_index = 0; bit_index < 8; bit_index++) begin
        if (factor[0]) product ^= value;
        value = value[7] ? ((value << 1) ^ 8'h1b) : (value << 1);
        factor >>= 1;
      end
      return product;
    end
  endfunction

  function automatic [7:0] aes_sbox(input [7:0] value);
    logic [7:0] inverse, power, rotated, exponent;
    begin
      if (value == 0) inverse = 0;
      else begin
        inverse = 1; power = value; exponent = 8'hfe;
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
      return value;
    end
  endfunction

  function automatic [127:0] aes_encrypt(
    input logic [127:0] plaintext, input logic [127:0] key);
    logic [7:0] state [0:15], shifted [0:15];
    logic [7:0] round_key [0:15], next_key [0:15], key_temp [0:3];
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
            a0=shifted[4*column]; a1=shifted[4*column+1];
            a2=shifted[4*column+2]; a3=shifted[4*column+3];
            state[4*column] = gf_mul(a0,2)^gf_mul(a1,3)^a2^a3;
            state[4*column+1] = a0^gf_mul(a1,2)^gf_mul(a2,3)^a3;
            state[4*column+2] = a0^a1^gf_mul(a2,2)^gf_mul(a3,3);
            state[4*column+3] = gf_mul(a0,3)^a1^a2^gf_mul(a3,2);
          end
        end else
          for (int index = 0; index < 16; index++)
            state[index] = shifted[index];
        key_temp[0]=aes_sbox(round_key[13])^round_constant(round_number);
        key_temp[1]=aes_sbox(round_key[14]);
        key_temp[2]=aes_sbox(round_key[15]);
        key_temp[3]=aes_sbox(round_key[12]);
        for (int index=0; index<4; index++)
          next_key[index]=round_key[index]^key_temp[index];
        for (int index=4; index<16; index++)
          next_key[index]=round_key[index]^next_key[index-4];
        for (int index=0; index<16; index++) begin
          round_key[index]=next_key[index];
          state[index]^=next_key[index];
        end
      end
      ciphertext = 0;
      for (int index=0; index<16; index++)
        ciphertext[127-index*8 -: 8]=state[index];
      return ciphertext;
    end
  endfunction

  function automatic [127:0] cmac_double(input [127:0] value);
    logic [127:0] result;
    begin
      result = {value[126:0],1'b0};
      if (value[127]) result[7:0] ^= 8'h87;
      return result;
    end
  endfunction

  function automatic [127:0] cmac_128(
    input logic [127:0] key, input logic [127:0] message);
    logic [127:0] k1;
    begin
      k1 = cmac_double(aes_encrypt(0,key));
      return aes_encrypt(message ^ k1,key);
    end
  endfunction

  function automatic [127:0] cmac_192(
    input logic [127:0] key, input logic [191:0] message);
    logic [127:0] k1, k2, chain, last;
    begin
      k1=cmac_double(aes_encrypt(0,key)); k2=cmac_double(k1);
      chain=aes_encrypt(message[191:64],key);
      last={message[63:0],8'h80,56'd0};
      return aes_encrypt(chain^last^k2,key);
    end
  endfunction

  function automatic [127:0] cmac_288(
    input logic [127:0] key, input logic [287:0] message);
    logic [127:0] k1, k2, chain, last;
    begin
      k1=cmac_double(aes_encrypt(0,key)); k2=cmac_double(k1);
      chain=aes_encrypt(message[287:160],key);
      chain=aes_encrypt(chain^message[159:32],key);
      last={message[31:0],8'h80,88'd0};
      return aes_encrypt(chain^last^k2,key);
    end
  endfunction

  wire [127:0] derived_msk = secure_msk_valid ?
      secure_msk : cmac_288(DEFAULT_KEY,registration_id);
  wire [127:0] derived_sk = cmac_192(
      derived_msk,{serial_number,pon_tag,64'h53657373696f6e4b});
  wire [127:0] derived_ploam_ik = cmac_128(
      derived_sk,128'h504c4f414d496e7465677274794b6579);
  wire [127:0] derived_kek = cmac_128(
      derived_sk,128'h4b6579456e6372797074696f6e4b6579);

  always_comb begin
    downstream_seq_accept = downstream_seq_valid &&
        (downstream_seq != 0) &&
        (downstream_seq == (downstream_broadcast ?
                            expected_broadcast_seq : expected_unicast_seq));
    downstream_replay = downstream_seq_valid && !downstream_seq_accept;

    downstream_encryption_key = 0;
    downstream_encryption_valid = 0;
    if (downstream_key_index == 1 || downstream_key_index == 2) begin
      downstream_encryption_key = downstream_key_broadcast ?
          broadcast_keys[downstream_key_index-1] :
          unicast_keys[downstream_key_index-1];
      downstream_encryption_valid = downstream_key_broadcast ?
          broadcast_rx_valid[downstream_key_index-1] :
          unicast_rx_valid[downstream_key_index-1];
    end

    upstream_encryption_key = 0;
    upstream_encryption_valid = 0;
    if (upstream_key_index == 1 || upstream_key_index == 2) begin
      upstream_encryption_key = upstream_key_broadcast ?
          broadcast_keys[upstream_key_index-1] :
          unicast_keys[upstream_key_index-1];
      upstream_encryption_valid = upstream_key_broadcast ?
          broadcast_tx_valid[upstream_key_index-1] :
          unicast_tx_valid[upstream_key_index-1];
    end
  end

  always_ff @(posedge clk) begin
    if (reset) begin
      msk <= 0; sk <= 0; pending_ploam_ik <= DEFAULT_KEY; kek <= 0;
      active_ploam_tx_ik <= DEFAULT_KEY;
      active_ploam_rx_ik <= DEFAULT_KEY;
      derived_keys_valid <= 0;
      expected_unicast_seq <= 1;
      expected_broadcast_seq <= 1;
      upstream_sequence <= 0;
      unicast_rx_valid <= 0; unicast_tx_valid <= 0;
      broadcast_rx_valid <= 0; broadcast_tx_valid <= 0;
      for (int index=0; index<2; index++) begin
        unicast_keys[index] <= 0; broadcast_keys[index] <= 0;
      end
    end else begin
      if (derive_valid) begin
        msk <= derived_msk; sk <= derived_sk;
        pending_ploam_ik <= derived_ploam_ik; kek <= derived_kek;
        derived_keys_valid <= 1;
      end
      if (commit_ploam_tx && derived_keys_valid)
        active_ploam_tx_ik <= pending_ploam_ik;
      if (commit_ploam_rx && derived_keys_valid)
        active_ploam_rx_ik <= pending_ploam_ik;

      if (downstream_seq_accept) begin
        if (downstream_broadcast)
          expected_broadcast_seq <=
              (downstream_seq == 8'hff) ? 8'd1 : downstream_seq+1'b1;
        else
          expected_unicast_seq <=
              (downstream_seq == 8'hff) ? 8'd1 : downstream_seq+1'b1;
      end
      if (upstream_seq_advance)
        upstream_sequence <= (upstream_sequence == 8'hff) ?
                             8'd1 : upstream_sequence+1'b1;

      if (data_key_install) begin
        if (data_key_broadcast) begin
          broadcast_keys[data_key_index] <= data_key_value;
          broadcast_rx_valid[data_key_index] <= 1;
        end else begin
          unicast_keys[data_key_index] <= data_key_value;
          unicast_rx_valid[data_key_index] <= 1;
        end
      end
      if (data_key_confirm) begin
        if (data_key_broadcast)
          broadcast_tx_valid[data_key_index] <=
              broadcast_rx_valid[data_key_index];
        else
          unicast_tx_valid[data_key_index] <=
              unicast_rx_valid[data_key_index];
      end
    end
  end
endmodule
