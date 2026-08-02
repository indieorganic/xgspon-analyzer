// -----------------------------------------------------------------------------
// XGS-PON Fabric Bit-Aligner for GTH RXDATA[31:0]
// -----------------------------------------------------------------------------
// Assumptions:
//   - clk = RXUSRCLK2 from GTH.
//   - rxdata_in[31:0]:
//       * one 32-bit word per clk.
//       * bit 0 is the earliest bit in time (LSB-first from GTH).
//   - DELIM32 is the 32-bit delimiter pattern you want to align to.
//   - burst_active is high while an upstream burst is present.
//
// Function:
//   - Maintains a 64-bit sliding window of two consecutive words.
//   - Searches for DELIM32 at any bit offset in that window.
//   - When it sees the delimiter at the same bit offset for MATCH_COUNT cycles,
//     it locks that bit_offset.
//   - Once locked, for every cycle, it outputs an "aligned" 32-bit word that
//     is bit-correct (may be assembled from current + previous raw words).
// -----------------------------------------------------------------------------
`timescale 1ps/1ps

// `define RS

module xgspon_onu_bit_aligner #(
    parameter [63:0]  PSYNC       = 64'hC5E51840_FD59BB49
)(
    input  wire        clk,
    input  wire        rst,
    input  wire [31:0] rxdata_in,
    output reg  [31:0] aligned_data,
    output reg         aligned_valid,
    output reg         locked,
    output reg         ds_sop_out
);

    integer i;
`ifdef RS
    localparam PHY_FRAME_LEN = 155496 + 16; // 155496 is length of payload after RS enc, 16 is for SFC and OC
`else
    localparam PHY_FRAME_LEN = 135432 + 16;
`endif
    localparam PHY_FRAME_WORD_CNT = PHY_FRAME_LEN/4;
    //=========================================================================
    // 64-bit shift register
    //=========================================================================
    reg [63:0] shift_reg;

    always @(posedge clk) begin
        if (rst) shift_reg <= 64'b0;
        else     shift_reg <= {rxdata_in, shift_reg[63:32]};
    end

    reg found_match0, found_match1;
    reg [4:0] lock_offset0, lock_offset1;
    always @* begin
        found_match0 = 1'b0;
        lock_offset0 = 5'd0;
        found_match1 = 1'b0;
        lock_offset1 = 5'd0;
        // Scan all possible starting bit positions where a 32-bit window fits.
        // combined[i +: 32] means: starting at bit i (LSB=0), take 32 bits upward.
        // Because prev_word is older and in the lower bits, this matches a
        // natural time ordering: combined[0] is the oldest bit.
        for (i = 0; i < 32; i = i + 1) begin
            if (shift_reg[i +: 32] == PSYNC[63:32]) begin
                found_match0 = 1'b1;
                lock_offset0 = i[4:0];
            end
            if (shift_reg[i +: 32] == PSYNC[31:0]) begin
                found_match1 = 1'b1;
                lock_offset1 = i[4:0];
            end
        end
    end
    //=========================================================================
    // FSM
    //=========================================================================
    typedef enum logic [2:0] { ST_SEARCH, ST_VERIFY, ST_LOCKED, ST_PSYNC0, ST_PSYNC1 } state_t;

    state_t    state;
    logic [15:0] cnt;
    reg [4:0]  lock_offset;

    always @(posedge clk) begin
        if (rst) begin
            state         <= ST_SEARCH;
            lock_offset   <= 5'd0;
            locked        <= 1'b0;
            aligned_valid <= 1'b0;
            aligned_data  <= 32'b0;
            cnt <= 0;
        end
        else begin

            case (state)
                ST_SEARCH: begin
                    locked  <= 1'b0;
                    aligned_valid <= 1'b0;
                    aligned_data <= 32'b0;
                    if (found_match0) begin
                        lock_offset <= lock_offset0;
                        state       <= ST_VERIFY;
                    end
                    else lock_offset <= 0;
                end
                ST_VERIFY: begin
                    locked  <= 1'b0;
                    aligned_valid <= 1'b0;
                    aligned_data <= 32'b0;
                    if (found_match1 && lock_offset == lock_offset1) begin
                        state <= ST_LOCKED;
                        locked        <= 1'b1;
                    end
                    else begin
                        state <= ST_SEARCH;
                    end
                    // else if (found_match0) begin
                    //     lock_offset <= lock_offset0;
                    //     state       <= ST_VERIFY;
                    // end 
                end
                ST_LOCKED: begin
                    locked        <= 1'b1;
                    aligned_valid <= 1'b1;
                    aligned_data  <= shift_reg[lock_offset +: 32];
                    if(cnt == PHY_FRAME_WORD_CNT-1) state <= ST_PSYNC0;
                    cnt <= (cnt == PHY_FRAME_WORD_CNT-1) ? 0 : cnt + 1;
                end
                ST_PSYNC0: begin
                    if(shift_reg[lock_offset +: 32] != PSYNC[63:32]) begin
                        state <= ST_SEARCH;
                        locked <= 0;
                        lock_offset   <= 5'd0;
                        aligned_valid <= 1'b0;
                        aligned_data <= 32'b0;
                    end
                    else begin
                        locked        <= 1'b1;
                        aligned_valid <= 1'b1;
                        aligned_data  <= shift_reg[lock_offset +: 32];
                        state <= ST_PSYNC1;
                    end
                end
                ST_PSYNC1: begin
                    if(shift_reg[lock_offset +: 32] != PSYNC[31:0]) begin
                        state <= ST_SEARCH;
                        locked <= 0;
                        lock_offset   <= 5'd0;
                        aligned_valid <= 1'b0;
                        aligned_data <= 32'b0;
                    end
                    else begin
                        locked        <= 1'b1;
                        aligned_valid <= 1'b1;
                        aligned_data  <= shift_reg[lock_offset +: 32];
                        state <= ST_LOCKED;
                    end
                end
                default: state <= state;
            endcase
        end
    end

    // assign ds_sop_out = (state == ST_PSYNC1);
    assign ds_sop_out = (state == ST_LOCKED) && (cnt == 0);

endmodule