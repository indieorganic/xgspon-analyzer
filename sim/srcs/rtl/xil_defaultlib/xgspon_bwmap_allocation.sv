// Decode and classify one G.9807.1 BWmap allocation structure.
module xgspon_bwmap_allocation (
  input  logic [63:0] allocation,
  input  logic [2:0]  activation_state,
  input  logic [9:0]  onu_id,
  input  logic        provisioned_alloc_id,

  output logic [13:0] alloc_id,
  output logic        dbru,
  output logic        ploamu,
  output logic [15:0] start_time,
  output logic [15:0] grant_size,
  output logic        fwi,
  output logic [1:0]  burst_profile,
  output logic        discovery,
  output logic        ranging,
  output logic        normal,
  output logic        allocation_valid,
  output logic [17:0] payload_words
);
  localparam logic [2:0] O2_3_SERIAL_NUMBER = 3'd2;
  localparam logic [2:0] O4_RANGING = 3'd3;
  localparam logic [2:0] O5_OPERATION = 3'd4;

  logic [17:0] overhead_words;
  logic [17:0] total_words;

  always_comb begin
    alloc_id = allocation[63:50];
    dbru = allocation[49];
    ploamu = allocation[48];
    start_time = allocation[47:32];
    grant_size = allocation[31:16];
    fwi = allocation[15];
    burst_profile = allocation[14:13];

    discovery = (alloc_id == 14'h3fff);
    ranging = (alloc_id == {4'd0, onu_id}) &&
              (activation_state == O4_RANGING);
    normal = provisioned_alloc_id &&
             (activation_state == O5_OPERATION) &&
             !discovery;

    // GrantSize is expressed in 16-byte allocation units. DBRu occupies one
    // 32-bit word and a PLOAMu occupies twelve 32-bit words in the burst.
    total_words = {grant_size, 2'b00};
    overhead_words = (dbru ? 18'd1 : 18'd0) +
                     (ploamu ? 18'd12 : 18'd0);
    payload_words = (total_words > overhead_words) ?
                    total_words - overhead_words : 18'd0;

    allocation_valid = (start_time != 16'hffff) &&
                       (grant_size != 0) &&
                       (total_words >= overhead_words) &&
                       (((activation_state == O2_3_SERIAL_NUMBER) &&
                         discovery && ploamu && !dbru) ||
                        (ranging && ploamu && !dbru) ||
                        normal);
  end
endmodule
