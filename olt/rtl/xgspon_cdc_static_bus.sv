module xgspon_cdc_static_bus #(
  parameter integer WIDTH = 1
) (
  input wire src_clk,
  input wire [WIDTH-1:0] src_data,
  input wire dest_clk,
  output wire [WIDTH-1:0] dest_data
);
  // Configuration must remain unchanged while its associated DMA direction is
  // active. XPM applies a two-flop synchronizer to every bit of the static bus.
  xpm_cdc_array_single #(
    .DEST_SYNC_FF(2), .INIT_SYNC_FF(0), .SIM_ASSERT_CHK(0),
    .SRC_INPUT_REG(1), .WIDTH(WIDTH)
  ) cdc_i (
    .src_clk(src_clk), .src_in(src_data), .dest_clk(dest_clk),
    .dest_out(dest_data)
  );
endmodule
