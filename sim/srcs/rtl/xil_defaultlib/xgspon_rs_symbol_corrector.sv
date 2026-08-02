// Full RS(248,216) errors-only decoder for the XGS-PON upstream codeword.
// The code is shortened from RS(255,223), has 32 parity symbols, and corrects
// up to 16 unknown symbol errors over GF(2^8), primitive polynomial 0x11d.
module xgspon_rs_symbol_corrector (
  input  logic [1983:0] codeword_in,
  input  logic [7:0]    codeword_length,
  output logic [1983:0] codeword_out,
  output logic          corrected,
  output logic          uncorrectable
);
  localparam integer PARITY_SYMBOLS = 32;
  localparam integer MAX_ERRORS = 16;

  function automatic [7:0] gf_mul(input [7:0] a, input [7:0] b);
    logic [7:0] product, value, factor;
    begin
      product = 0;
      value = a;
      factor = b;
      for (int bit_index = 0; bit_index < 8; bit_index++) begin
        if (factor[0])
          product ^= value;
        value = value[7] ? ((value << 1) ^ 8'h1d) : (value << 1);
        factor >>= 1;
      end
      gf_mul = product;
    end
  endfunction

  function automatic [7:0] gf_alpha_power(input integer exponent);
    logic [7:0] value;
    integer reduced_exponent;
    begin
      reduced_exponent = exponent % 255;
      if (reduced_exponent < 0)
        reduced_exponent += 255;
      value = 8'h01;
      for (int power_index = 0;
           power_index < reduced_exponent; power_index++)
        value = value[7] ? ((value << 1) ^ 8'h1d) : (value << 1);
      gf_alpha_power = value;
    end
  endfunction

  function automatic [7:0] gf_inverse(input [7:0] value);
    logic [7:0] result, power;
    integer exponent;
    begin
      // value^254 is the multiplicative inverse in GF(256).
      result = 8'h01;
      power = value;
      exponent = 254;
      for (int bit_index = 0; bit_index < 8; bit_index++) begin
        if (exponent[bit_index])
          result = gf_mul(result, power);
        power = gf_mul(power, power);
      end
      gf_inverse = (value == 0) ? 8'h00 : result;
    end
  endfunction

  function automatic [7:0] gf_div(input [7:0] numerator,
                                   input [7:0] denominator);
    gf_div = (numerator == 0) ? 8'h00 :
             gf_mul(numerator, gf_inverse(denominator));
  endfunction

  logic [7:0] syndrome [0:PARITY_SYMBOLS-1];
  logic [7:0] locator [0:PARITY_SYMBOLS];
  logic [7:0] previous_locator [0:PARITY_SYMBOLS];
  logic [7:0] saved_locator [0:PARITY_SYMBOLS];
  logic [7:0] evaluator [0:PARITY_SYMBOLS-1];
  logic [7:0] corrected_syndrome [0:PARITY_SYMBOLS-1];
  logic syndrome_nonzero;
  logic corrected_syndrome_nonzero;
  logic [7:0] discrepancy;
  logic [7:0] scale;
  logic [7:0] bm_denominator;
  logic [7:0] root_value;
  logic [7:0] locator_value;
  logic [7:0] evaluator_value;
  logic [7:0] derivative_value;
  logic [7:0] error_magnitude;
  integer locator_degree;
  integer previous_shift;
  integer root_count;

  always_comb begin
    // S_j = r(alpha^j), j=0..31. Horner evaluation naturally supports
    // shortened codewords because only transmitted symbols are included.
    for (int root = 0; root < PARITY_SYMBOLS; root++) begin
      syndrome[root] = 0;
      for (int symbol = 0; symbol < codeword_length; symbol++)
        syndrome[root] =
            gf_mul(syndrome[root], gf_alpha_power(root)) ^
            codeword_in[1983-symbol*8 -: 8];
    end

    syndrome_nonzero = 0;
    for (int root = 0; root < PARITY_SYMBOLS; root++)
      syndrome_nonzero |= (syndrome[root] != 0);

    codeword_out = codeword_in;
    corrected = 0;
    uncorrectable = 0;
    locator_degree = 0;
    previous_shift = 1;
    bm_denominator = 8'h01;
    root_count = 0;

    for (int coefficient = 0;
         coefficient <= PARITY_SYMBOLS; coefficient++) begin
      locator[coefficient] = 0;
      previous_locator[coefficient] = 0;
      saved_locator[coefficient] = 0;
    end
    locator[0] = 8'h01;
    previous_locator[0] = 8'h01;

    if (syndrome_nonzero) begin
      // Berlekamp-Massey derives the error-locator polynomial from all 32
      // syndromes. Coefficients are in ascending powers of z.
      for (int iteration = 0;
           iteration < PARITY_SYMBOLS; iteration++) begin
        discrepancy = syndrome[iteration];
        for (int coefficient = 1;
             coefficient <= locator_degree; coefficient++)
          if (iteration >= coefficient)
            discrepancy ^=
                gf_mul(locator[coefficient],
                       syndrome[iteration-coefficient]);

        if (discrepancy == 0) begin
          previous_shift++;
        end
        else begin
          for (int coefficient = 0;
               coefficient <= PARITY_SYMBOLS; coefficient++)
            saved_locator[coefficient] = locator[coefficient];

          scale = gf_div(discrepancy, bm_denominator);
          for (int coefficient = 0;
               coefficient + previous_shift <= PARITY_SYMBOLS;
               coefficient++)
            locator[coefficient+previous_shift] ^=
                gf_mul(scale, previous_locator[coefficient]);

          if ((2 * locator_degree) <= iteration) begin
            locator_degree = iteration + 1 - locator_degree;
            for (int coefficient = 0;
                 coefficient <= PARITY_SYMBOLS; coefficient++)
              previous_locator[coefficient] =
                  saved_locator[coefficient];
            bm_denominator = discrepancy;
            previous_shift = 1;
          end
          else begin
            previous_shift++;
          end
        end
      end

      // Omega(z) = [S(z) Lambda(z)] mod z^32.
      for (int coefficient = 0;
           coefficient < PARITY_SYMBOLS; coefficient++) begin
        evaluator[coefficient] = 0;
        for (int locator_index = 0;
             locator_index <= coefficient; locator_index++)
          evaluator[coefficient] ^=
              gf_mul(locator[locator_index],
                     syndrome[coefficient-locator_index]);
      end

      // Chien search only the transmitted positions. At symbol p the locator
      // is evaluated at z = alpha^-(length-1-p).
      if ((locator_degree > 0) && (locator_degree <= MAX_ERRORS)) begin
        for (int candidate = 0;
             candidate < codeword_length; candidate++) begin
          root_value =
              gf_alpha_power(-(codeword_length-1-candidate));
          locator_value = 0;
          for (int coefficient = locator_degree;
               coefficient >= 0; coefficient--)
            locator_value =
                gf_mul(locator_value, root_value) ^
                locator[coefficient];

          if (locator_value == 0) begin
            root_count++;
            evaluator_value = 0;
            for (int coefficient = PARITY_SYMBOLS-1;
                 coefficient >= 0; coefficient--)
              evaluator_value =
                  gf_mul(evaluator_value, root_value) ^
                  evaluator[coefficient];

            // Formal derivative in characteristic two contains only odd
            // locator coefficients.
            derivative_value = 0;
            for (int coefficient = locator_degree;
                 coefficient >= 1; coefficient--)
              if (coefficient[0])
                derivative_value ^=
                    gf_mul(locator[coefficient],
                           gf_alpha_power(
                             -(codeword_length-1-candidate) *
                             (coefficient-1)));

            // Roots start at alpha^0, so Forney includes X_i.
            error_magnitude =
                gf_mul(gf_alpha_power(codeword_length-1-candidate),
                       gf_div(evaluator_value, derivative_value));
            codeword_out[1983-candidate*8 -: 8] =
                codeword_in[1983-candidate*8 -: 8] ^
                error_magnitude;
          end
        end
      end

      // Never expose a miscorrection: require the expected number of Chien
      // roots and validate every syndrome after applying Forney magnitudes.
      corrected_syndrome_nonzero = 0;
      for (int root = 0; root < PARITY_SYMBOLS; root++) begin
        corrected_syndrome[root] = 0;
        for (int symbol = 0; symbol < codeword_length; symbol++)
          corrected_syndrome[root] =
              gf_mul(corrected_syndrome[root], gf_alpha_power(root)) ^
              codeword_out[1983-symbol*8 -: 8];
        corrected_syndrome_nonzero |=
            (corrected_syndrome[root] != 0);
      end

      if ((root_count == locator_degree) &&
          (locator_degree <= MAX_ERRORS) &&
          !corrected_syndrome_nonzero) begin
        corrected = 1;
      end
      else begin
        codeword_out = codeword_in;
        uncorrectable = 1;
      end
    end
  end
endmodule
