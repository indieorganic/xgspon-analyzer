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
module xgspon_ds_descrambler32 #(
    // parameter TUSER_WIDTH       = 8,
    parameter [50:0] LFSR_INIT  = 51'h7FFFFFFFFFFFF
)(
    input  wire                  clk,
    input  wire                  rst,

    // Frame-based reseed control
    input  wire                  frame_start,   // 1-cycle pulse, aligned with s_axis_tvalid
    input  wire [50:0]           seed_in,       // seed derived from SFC/PSBd

    // Input stream (32 bits, LSB is earliest bit)
    input  wire [31:0]           s_axis_tdata,
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    input  wire                  s_axis_tlast,
    // input  wire [TUSER_WIDTH-1:0] s_axis_tuser,

    // Output stream
    output wire [31:0]           m_axis_tdata,
    output wire                  m_axis_tvalid,
    input  wire                  m_axis_tready,
    output wire                  m_axis_tlast
    // output wire [TUSER_WIDTH-1:0] m_axis_tuser
);

    // DS path normally doesn't backpressure; keep always-ready for now
    assign s_axis_tready = 1'b1;

    // LFSR state
    reg [57:0] lfsr_reg;

    // Output regs
    reg [31:0]           data_reg;
    reg                  valid_reg;
    reg                  last_reg;
    // reg [TUSER_WIDTH-1:0] user_reg;

    // assign m_axis_tdata  = data_reg;
    // assign m_axis_tvalid = valid_reg;
    // assign m_axis_tlast  = last_reg;
    // assign m_axis_tuser  = user_reg;

    // Scratch for 32-bit parallel processing
    reg [57:0] lfsr_tmp;
    reg [31:0] tmp_data;
    reg        fb;
    integer    i;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            lfsr_reg  <= { LFSR_INIT, 7'h7F };
            data_reg  <= 32'd0;
            valid_reg <= 1'b0;
            last_reg  <= 1'b0;
            // user_reg  <= {TUSER_WIDTH{1'b0}};
        end else begin
            // Default: no valid unless we consume a word
            valid_reg <= 1'b0;

            if (s_axis_tvalid && s_axis_tready) begin
                // Choose starting LFSR state for THIS word:
                //   - If frame_start = 1, reload from seed_in
                //   - Else continue from previous lfsr_reg
                if (frame_start)
                    lfsr_tmp =  { seed_in, 7'h7F };
                else
                    lfsr_tmp = lfsr_reg;

                // Parallel descramble: LSB-first (bit 0 earliest in time)
                for (i = 0; i < 32; i = i + 1) begin
                    tmp_data[i] = s_axis_tdata[i] ^ lfsr_tmp[57];
                    fb          = lfsr_tmp[57] ^ lfsr_tmp[38];
                    lfsr_tmp    = {lfsr_tmp[56:0], fb};
                end

                // Commit updated LFSR state for next word
                lfsr_reg <= lfsr_tmp;

                // Register outputs
                data_reg  <= tmp_data;
                valid_reg <= 1'b1;
                last_reg  <= s_axis_tlast;
                // user_reg  <= s_axis_tuser;
            end
        end
    end

    reg out_fifo_wvalid;
    reg out_fifo_wready;
    reg [32:0] out_fifo_wdata;
    reg out_fifo_rvalid;
    reg out_fifo_rready;
    reg [32:0] out_fifo_rdata;
    simple_fifo #(
        .WIDTH(33),
        .DEPTH(16)
    ) u_out_axis_fifo (
        .clock  (clk),
        .reset  (rst),
        .wvalid (out_fifo_wvalid),
        .wready (out_fifo_wready),
        .wdata  (out_fifo_wdata),
        .rvalid (out_fifo_rvalid),
        .rready (out_fifo_rready),
        .rdata  (out_fifo_rdata)
    );

    assign out_fifo_wvalid = valid_reg;
    assign out_fifo_wdata = { last_reg, data_reg };

    assign m_axis_tvalid = out_fifo_rvalid;
    assign out_fifo_rready = m_axis_tready;
    assign m_axis_tdata  = (m_axis_tvalid) ? out_fifo_rdata[31:0] : 0;
    assign m_axis_tlast  = (m_axis_tvalid) ? out_fifo_rdata[32] : 0;

endmodule
