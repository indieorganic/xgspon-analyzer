// XGS-PON shortened BCH HEC validator/corrector.
//
// The protected word is represented as a 64-bit codeword containing a 51-bit
// body, a 12-bit BCH remainder and one even-parity bit.  HLend uses the same
// code shortened to 32 transmitted bits; its upper 32 bits are fixed at zero.
// The extended BCH code corrects up to two erroneous transmitted bits.
module xgspon_hec_corrector #(
  parameter integer TRANSMITTED_BITS = 64
) (
  input  logic [63:0] codeword_in,
  output logic [63:0] codeword_out,
  output logic        valid,
  output logic        corrected,
  output logic        uncorrectable
);
  function automatic [11:0] bch_remainder(input logic [50:0] body);
    logic [11:0] remainder;
    logic feedback;
    begin
      remainder = '0;
      for (int bit_index = 50; bit_index >= 0; bit_index--) begin
        feedback = body[bit_index] ^ remainder[11];
        remainder = {remainder[10:0], 1'b0};
        if (feedback) begin
          remainder[10] ^= 1'b1;
          remainder[8]  ^= 1'b1;
          remainder[5]  ^= 1'b1;
          remainder[4]  ^= 1'b1;
          remainder[3]  ^= 1'b1;
          remainder[0]  ^= 1'b1;
        end
      end
      return remainder;
    end
  endfunction

  function automatic logic hec_valid(input logic [63:0] codeword);
    logic [11:0] expected;
    begin
      expected = bch_remainder(codeword[63:13]);
      return (codeword[12:1] == expected) &&
             (codeword[0] == ^{codeword[63:13], expected});
    end
  endfunction

  function automatic [12:0] hec_syndrome(input logic [63:0] codeword);
    logic [11:0] expected;
    begin
      expected = bch_remainder(codeword[63:13]);
      return {codeword[12:1] ^ expected,
              codeword[0] ^ ^{codeword[63:13], expected}};
    end
  endfunction

  always_comb begin : correct_codeword
    logic [63:0] match;
    logic [12:0] received_syndrome;
    logic [12:0] bit_syndrome [0:TRANSMITTED_BITS-1];
    integer match_count;

    codeword_out = codeword_in;
    valid = 1'b0;
    corrected = 1'b0;
    uncorrectable = 1'b0;
    match = '0;
    match_count = 0;

    received_syndrome = hec_syndrome(codeword_in);
    for (int bit_index = 0; bit_index < TRANSMITTED_BITS; bit_index++)
      bit_syndrome[bit_index] = hec_syndrome(64'b1 << bit_index);

    if (received_syndrome == 0) begin
      valid = 1'b1;
    end
    else begin
      // Search the shortened transmitted portion only.  Requiring a unique
      // nearest valid codeword prevents an ambiguous syndrome from being
      // silently accepted.
      for (int first_bit = 0; first_bit < TRANSMITTED_BITS; first_bit++) begin
        if (received_syndrome == bit_syndrome[first_bit]) begin
          match = codeword_in ^ (64'b1 << first_bit);
          match_count++;
        end
      end
      for (int first_bit = 0; first_bit < TRANSMITTED_BITS; first_bit++) begin
        for (int second_bit = first_bit + 1;
             second_bit < TRANSMITTED_BITS; second_bit++) begin
          if (received_syndrome ==
              (bit_syndrome[first_bit] ^ bit_syndrome[second_bit])) begin
            match = codeword_in ^ (64'b1 << first_bit) ^
                    (64'b1 << second_bit);
            match_count++;
          end
        end
      end

      if (match_count == 1) begin
        codeword_out = match;
        valid = 1'b1;
        corrected = 1'b1;
      end
      else begin
        uncorrectable = 1'b1;
      end
    end
  end
endmodule
