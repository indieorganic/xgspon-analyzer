// -----------------------------------------------------------------------------
// XGS-PON downstream descrambler, 32-bit parallel
// Polynomial: x^58 + x^39 + 1  (additive scrambler)
// Bit ordering: bit 0 of tdata is earliest in time (matches RXDATA[0])
//
// - LFSR_INIT is used only at reset (cold start).
// - frame_start is a 1-cycle pulse aligned with s_axis_tvalid
//   for the FIRST word after PSBd (or any scrambler restart).
// - When frame_start = 1 for a given word, LFSR is reloaded from seed_in
//   for that word, then continues from there.
// -----------------------------------------------------------------------------
module xgspon_ds_scrambler32 #(
    parameter [50:0] LFSR_INIT = 51'h7FFFFFFFFFFFF
)(
    input  wire        clk,
    input  wire        rst,

    // Frame-based reseed control
    input  wire        frame_start,  // 1-cycle pulse, aligned with s_axis_tvalid
    input  wire [50:0] seed_in,      // seed derived from SFC/PSBd

    // Input stream
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,

    // Output stream
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast
);

    // -------------------------------------------------------------------------
    // Output holding register
    // -------------------------------------------------------------------------
    reg [31:0] out_data;
    reg        out_valid;
    reg        out_last;

    // -------------------------------------------------------------------------
    // LFSR state
    // -------------------------------------------------------------------------
    reg [57:0] lfsr_reg;

    // -------------------------------------------------------------------------
    // Backpressure:
    //   - 下游可以接收 (m_axis_tready) 或 output 暫存器是空的，才能接受新資料
    //   - 等價：!out_valid || m_axis_tready
    // -------------------------------------------------------------------------
    assign s_axis_tready = !out_valid || m_axis_tready;

    // fire: 本 cycle 從上游真正消耗一筆資料
    wire fire = s_axis_tvalid && s_axis_tready;

    // -------------------------------------------------------------------------
    // Scratch (combinational inside always)
    // -------------------------------------------------------------------------
    reg [57:0] lfsr_tmp;
    reg [31:0] tmp_data;
    reg        fb;
    integer    i;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            lfsr_reg  <= { LFSR_INIT, 7'h7F };
            out_data  <= 32'd0;
            out_valid <= 1'b0;
            out_last  <= 1'b0;
        end else begin
            // ------------------------------------------------------------------
            // 下游握手：下游接走資料時清 valid
            // ------------------------------------------------------------------
            if (m_axis_tready)
                out_valid <= 1'b0;

            // ------------------------------------------------------------------
            // 上游握手：消耗一筆輸入，運算後填入輸出暫存器
            // ------------------------------------------------------------------
            if (fire) begin
                // 選擇 LFSR 起始狀態
                if (frame_start)
                    lfsr_tmp = { seed_in, 7'h7F };
                else
                    lfsr_tmp = lfsr_reg;

                // Parallel descramble: LSB-first (bit 0 earliest in time)
                for (i = 0; i < 32; i = i + 1) begin
                    tmp_data[i] = s_axis_tdata[i] ^ lfsr_tmp[57];
                    fb          = lfsr_tmp[57] ^ lfsr_tmp[38];
                    lfsr_tmp    = { lfsr_tmp[56:0], fb };
                end

                lfsr_reg  <= lfsr_tmp;
                out_data  <= tmp_data;
                out_valid <= 1'b1;
                out_last  <= s_axis_tlast;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Output
    // -------------------------------------------------------------------------
    assign m_axis_tvalid = out_valid;
    assign m_axis_tdata  = out_data;
    assign m_axis_tlast  = out_last;

endmodule
