// Report-driven bounded OLT DBA allocator. Occupancy bytes are rounded up to
// 16-byte GrantSize units and capped per allocation.
module olt_dba_allocator #(
  parameter logic [15:0] MAX_GRANT_UNITS = 16'd32,
  parameter logic [15:0] GUARD_UNITS = 16'd4,
  parameter logic [15:0] START_TIME_BASE = 16'd0
) (
  input  logic clk,
  input  logic reset,
  input  logic frame_start,
  input  logic report_valid,
  output logic report_ready,
  input  logic [13:0] report_alloc_id,
  input  logic [15:0] report_occupancy_bytes,
  input  logic [1:0] report_burst_profile,
  output logic grant_valid,
  input  logic grant_ready,
  output logic [13:0] grant_alloc_id,
  output logic [15:0] grant_start_time,
  output logic [15:0] grant_size,
  output logic [1:0] grant_burst_profile
);
  logic [15:0] next_start_time;
  logic [15:0] requested_units;

  always_comb begin
    if (report_occupancy_bytes >= (MAX_GRANT_UNITS << 4))
      requested_units = MAX_GRANT_UNITS;
    else
      requested_units = (report_occupancy_bytes + 15) >> 4;
  end

  assign report_ready = !grant_valid;

  always_ff @(posedge clk) begin
    if (reset) begin
      grant_valid <= 0;
      grant_alloc_id <= 0;
      grant_start_time <= 0;
      grant_size <= 0;
      grant_burst_profile <= 0;
      next_start_time <= START_TIME_BASE;
    end
    else begin
      if (frame_start)
        next_start_time <= START_TIME_BASE;
      if (grant_valid && grant_ready) begin
        grant_valid <= 0;
        next_start_time <= grant_start_time + grant_size + GUARD_UNITS;
      end
      if (report_valid && report_ready && (requested_units != 0)) begin
        grant_valid <= 1;
        grant_alloc_id <= report_alloc_id;
        grant_start_time <= next_start_time;
        grant_size <= requested_units;
        grant_burst_profile <= report_burst_profile;
      end
    end
  end
endmodule
