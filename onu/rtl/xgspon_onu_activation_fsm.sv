// XGS-PON ONU activation-cycle controller, ITU-T G.9807.1 C.12.
module xgspon_onu_activation_fsm (
  input  logic clk,
  input  logic reset,
  input  logic dsync,
  input  logic profile_learned,
  input  logic sn_grant,
  input  logic assign_onu_id,
  input  logic [9:0] assigned_onu_id,
  input  logic ranging_grant,
  input  logic ranging_time_absolute,
  input  logic to1_expired,
  input  logic lods,
  input  logic to2_expired,
  input  logic deactivate,
  input  logic disable_serial_number,
  input  logic enable_serial_number,
  output logic [2:0] activation_state,
  output logic [9:0] onu_id,
  output logic serial_number_request,
  output logic registration_request,
  output logic quiet_window,
  output logic operational,
  output logic upstream_allowed
);
  typedef enum logic [2:0] {
    O1_OFF_SYNC         = 3'd0,
    O1_PROFILE_LEARNING = 3'd1,
    O2_SERIAL_NUMBER    = 3'd2,
    O4_RANGING          = 3'd3,
    O5_OPERATION        = 3'd4,
    O6_INTERMITTENT     = 3'd5,
    O7_EMERGENCY_STOP   = 3'd6
  } activation_state_t;

  activation_state_t state, next_state;

  always_comb begin
    next_state = state;
    unique case (state)
      O1_OFF_SYNC:
        if (dsync) next_state = O1_PROFILE_LEARNING;
      O1_PROFILE_LEARNING: begin
        if (lods) next_state = O1_OFF_SYNC;
        else if (profile_learned) next_state = O2_SERIAL_NUMBER;
      end
      O2_SERIAL_NUMBER: begin
        if (lods) next_state = O1_OFF_SYNC;
        else if (assign_onu_id) next_state = O4_RANGING;
      end
      O4_RANGING: begin
        if (lods || deactivate) next_state = O1_OFF_SYNC;
        else if (to1_expired) next_state = O2_SERIAL_NUMBER;
        else if (ranging_time_absolute) next_state = O5_OPERATION;
      end
      O5_OPERATION: begin
        if (deactivate) next_state = O1_OFF_SYNC;
        else if (lods) next_state = O6_INTERMITTENT;
      end
      O6_INTERMITTENT: begin
        if (to2_expired) next_state = O1_OFF_SYNC;
        else if (dsync) next_state = O5_OPERATION;
      end
      O7_EMERGENCY_STOP:
        if (enable_serial_number) next_state = O1_OFF_SYNC;
      default: next_state = O1_OFF_SYNC;
    endcase
    if (disable_serial_number)
      next_state = O7_EMERGENCY_STOP;
  end

  always_ff @(posedge clk) begin
    if (reset) begin
      state <= O1_OFF_SYNC;
      onu_id <= 10'h3ff;
    end
    else begin
      state <= next_state;
      if ((state == O2_SERIAL_NUMBER) && assign_onu_id)
        onu_id <= assigned_onu_id;
      if (((state == O4_RANGING) && to1_expired) ||
          (next_state == O1_OFF_SYNC) ||
          (next_state == O7_EMERGENCY_STOP))
        onu_id <= 10'h3ff;
    end
  end

  assign activation_state = state;
  assign serial_number_request = (state == O2_SERIAL_NUMBER) && sn_grant;
  assign registration_request = (state == O4_RANGING) && ranging_grant;
  assign quiet_window = (state == O2_SERIAL_NUMBER) ||
                        (state == O4_RANGING);
  assign operational = (state == O5_OPERATION);
  assign upstream_allowed = operational ||
                            serial_number_request ||
                            registration_request;
endmodule
