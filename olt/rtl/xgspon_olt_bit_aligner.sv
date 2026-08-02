//===============================================================================
// Filename        : olt_bit_aligner.sv
// Author          : Che-Wei Chang
// Created On      : 2026-05-05 14:00
//
// Description     : 1. Lock and align with downstream delimiter
//                   2. Change grant size base on incoming PHY burst
//                   3. Delimiter and FEC length configurable by Burst_Profile
//
// Versions        : 1.0 - Fixed delemiter and grant size
// 
// More Info       : 1. Grant Size does not include FS header, FS tailer or 
//                      FEC overhead.
//                   2. Grant Size is 16 bytes aligned, e.g. grant_size=1 means 
//                      the allocation is 16 bytes
//===============================================================================

`timescale 1ps/1ps

module xgspon_olt_bit_aligner #(
    parameter [31:0]  DELIMITER = 32'hA37670C9
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        grant_size_in_valid, // (=sop_in) should be a pulse before preamble
    input  wire [15:0] grant_size_in,
    input  wire        fec_enable_in,
    input  wire [3:0]  delimiter_length_in,
    input  wire [63:0] delimiter_in,
    input  wire [31:0] rxdata_in,
    output reg  [31:0] aligned_data,
    output reg         aligned_valid,
    output reg         aligned_last,
    output reg         locked
);

    localparam logic [15:0] GRANT_SIZE = 32;

    logic [15:0] grant_size;
    logic [63:0] active_delimiter;
    logic [3:0] active_delimiter_length;
    logic [63:0] delimiter_mask;
    logic [63:0] serialized_delimiter;

    integer i;

    //=========================================================================
    // GrantSize input
    //=========================================================================
    always @(posedge clk) begin
        if (rst) begin
            grant_size <= 16'b0;
            active_delimiter <= {DELIMITER, 32'd0};
            active_delimiter_length <= 4;
        end
        else if (grant_size_in_valid) begin
            // 520 data bytes become 616 encoded bytes: 24 additional words.
            grant_size <= fec_enable_in ? grant_size_in + 16'd6 :
                                          grant_size_in;
            active_delimiter <= delimiter_in;
            active_delimiter_length <= delimiter_length_in;
        end
    end

    //=========================================================================
    // 96-bit shift register: a 64-bit delimiter may begin at any of 32
    // bit offsets relative to the incoming 32-bit interface.
    //=========================================================================
    reg [95:0] shift_reg;

    always @(posedge clk) begin
        if (rst) shift_reg <= 96'b0;
        else     shift_reg <= {rxdata_in, shift_reg[95:32]};
    end

    reg found_match;
    reg [4:0] lock_offset;
    always @* begin
        case (active_delimiter_length)
            0: delimiter_mask = 64'd0;
            1: delimiter_mask = 64'h00000000ff000000;
            2: delimiter_mask = 64'h00000000ffff0000;
            3: delimiter_mask = 64'h00000000ffffff00;
            4: delimiter_mask = 64'h00000000ffffffff;
            5: delimiter_mask = 64'hff000000ffffffff;
            6: delimiter_mask = 64'hffff0000ffffffff;
            7: delimiter_mask = 64'hffffff00ffffffff;
            default: delimiter_mask = 64'hffffffffffffffff;
        endcase
        // shift_reg stores the first received 32-bit word below the second,
        // whereas Burst_Profile stores the first octet in bits [63:56].
        serialized_delimiter = {active_delimiter[31:0],
                                active_delimiter[63:32]};
        found_match = 1'b0;
        lock_offset = 5'd0;
        // preamble_found = 1'b0;
        // Scan all possible starting bit positions where a 32-bit window fits.
        // combined[i +: 32] means: starting at bit i (LSB=0), take 32 bits upward.
        // Because prev_word is older and in the lower bits, this matches a
        // natural time ordering: combined[0] is the oldest bit.
        for (i = 0; i < 32; i = i + 1) begin
            if ((active_delimiter_length != 0) &&
                ((shift_reg[i +: 64] & delimiter_mask) ==
                 (serialized_delimiter & delimiter_mask))) begin
                found_match = 1'b1;
                lock_offset = i[4:0];
            end
        end
    end
    //=========================================================================
    // FSM
    //=========================================================================
    typedef enum logic [1:0] { ST_SEARCH, ST_LOCKED } state_t;
    typedef enum logic [1:0] { L_ST_IDLE, L_ST_ALLOC, L_ST_TAILER } locked_state_t;

    state_t  state;
    locked_state_t  locked_state;
    reg [4:0]  lock_offset_reg;
    logic [1:0] beat_cnt;
    logic [15:0] gs_cnt;

    // ------------------------------------------------------------------
    // aligned_valid/aligned_last correctness note (found empirically while
    // bringing up a second, back-to-back upstream capture in
    // tb/tb_xgspon_system.sv -- the FIRST capture in any given run never
    // exposed this, because nothing downstream ever read past its exact
    // configured byte count, so the extra/misplaced words below just sat
    // unread in the RX FIFO chain until a SECOND capture's re-arm drained
    // them as if they belonged to the new burst, corrupting it):
    //
    // The previous version of this FSM had a separate 1-cycle L_ST_HEADER
    // state between L_ST_IDLE and L_ST_ALLOC, and drove `aligned_valid`
    // (via `assign aligned_valid = locked;`) HIGH across the ENTIRE
    // ST_LOCKED period -- L_ST_IDLE through L_ST_TAILER inclusive -- while
    // only budgeting exactly `grant_size*4` words in the L_ST_ALLOC
    // sub-counter. Empirically, L_ST_HEADER's own single cycle already
    // presents the correct first real payload word (the shift-register tap
    // has already settled by then), so the old code effectively emitted
    // grant_size*4 + 2 "valid" words per burst: one extra real-but-early
    // word from L_ST_HEADER, and one extra stale/garbage word from
    // L_ST_TAILER's own entry cycle (since `locked` doesn't drop until the
    // cycle AFTER L_ST_TAILER is entered). Separately, `aligned_last` was a
    // REGISTERED flag set one cycle before it took effect, so it ended up
    // co-occurring with L_ST_TAILER's stale data instead of L_ST_ALLOC's
    // true last real word.
    //
    // Fix: L_ST_HEADER is removed -- L_ST_IDLE transitions directly into
    // L_ST_ALLOC, so L_ST_ALLOC's own first cycle is exactly what used to
    // be L_ST_HEADER's cycle (same shift-register settling time, same
    // correct first-word data), and the existing `grant_size*4`
    // L_ST_ALLOC budget now lands exactly on the true last real word with
    // no extra pre-count needed. `aligned_valid` is now gated to ONLY
    // L_ST_ALLOC (excludes L_ST_IDLE and L_ST_TAILER), and `aligned_last`
    // is now combinational so it co-occurs with the SAME cycle as the true
    // last word's `aligned_data`, instead of lagging one cycle into
    // L_ST_TAILER.
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            state         <= ST_SEARCH;
            locked_state <= L_ST_IDLE;
            lock_offset_reg   <= 5'd0;
            locked        <= 1'b0;
            aligned_data  <= 32'b0;
            beat_cnt <= 0;
            gs_cnt <= 0;
        end
        else begin
            case (state)
                ST_SEARCH: begin
                    locked  <= 1'b0;
                    aligned_data <= 32'b0;
                    if (found_match) begin
                        lock_offset_reg <= lock_offset;
                        state       <= ST_LOCKED;
                    end
                    else lock_offset_reg <= 0;
                end
                ST_LOCKED: begin
                    locked        <= 1'b1;
                    aligned_data  <=
                        shift_reg[lock_offset_reg +
                                  ((active_delimiter_length > 4) ? 32 : 0)
                                  +: 32];
                    case (locked_state)
                        L_ST_IDLE: begin
                            beat_cnt <= 0;
                            gs_cnt <= 0;
                            locked_state <= L_ST_ALLOC;
                        end
                        L_ST_ALLOC: begin
                            beat_cnt <= beat_cnt + 1;
                            if(beat_cnt == 3) begin
                                gs_cnt <= (gs_cnt == grant_size-1) ? 0 : gs_cnt + 1;
                                locked_state <= (gs_cnt == grant_size-1) ? L_ST_TAILER : L_ST_ALLOC;
                            end
                        end
                        L_ST_TAILER: begin
                            beat_cnt <= 0;
                            gs_cnt <= 0;
                            locked  <= 1'b0;
                            aligned_data <= 32'b0;
                            state <= ST_SEARCH;
                            locked_state <= L_ST_IDLE;
                        end
                        default: locked_state <= locked_state;
                    endcase
                end
                default: state <= state;
            endcase
        end
    end

    assign aligned_valid = locked && (locked_state == L_ST_ALLOC);
    assign aligned_last = aligned_valid && (beat_cnt == 2'd3) && (gs_cnt == grant_size - 1);

endmodule
