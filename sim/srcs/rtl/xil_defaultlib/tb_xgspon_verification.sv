`timescale 1ps/1ps

module tb_xgspon_verification #(
  parameter int EXPECTED_FRAME_WORDS = 29,
  parameter int SOP_DELAY_CYCLES = 2
) (
  input logic gtwiz_clk, gtwiz_reset,
  input logic olt_tx_clk, olt_tx_reset,
  input logic onu_tx_clk, onu_tx_reset,
  input logic onu2_tx_clk, onu2_tx_reset,
  input logic onu_rx_clk, onu_rx_reset,
  input logic olt_s_valid, olt_s_ready, input logic [31:0] olt_s_data,
  input logic [3:0] olt_s_keep, input logic olt_s_last,
  input logic onu_s_valid, onu_s_ready, input logic [31:0] onu_s_data,
  input logic [3:0] onu_s_keep, input logic onu_s_last,
  input logic onu2_s_valid, onu2_s_ready, input logic [31:0] onu2_s_data,
  input logic [3:0] onu2_s_keep, input logic onu2_s_last,
  input logic ds_m_valid, ds_m_ready, input logic [31:0] ds_m_data,
  input logic [3:0] ds_m_keep, input logic ds_m_last,
  input logic ds_frame_check_active,
  input logic [2:0] activation_state,
  input logic grant_valid, grant_ready,
  input logic [15:0] grant_start, grant_size,
  input logic [1:0] grant_profile,
  input logic schedule_fire, us_sop,
  input logic [15:0] observed_port_id,
  input logic xgem_accepted, xgem_rejected, xgem_malformed,
  input logic hec_corrected, hec_uncorrectable,
  output integer assertion_failures
);
  bit assertions_enabled, coverage_enabled;
  integer frame_words;
  logic [16:0] previous_grant_end;
  logic have_previous_grant;

  initial begin
    assertions_enabled = $test$plusargs("XGSPON_ASSERTIONS");
    coverage_enabled = $test$plusargs("XGSPON_COVERAGE");
    assertion_failures = 0;
    if (assertions_enabled) $display("XGS-PON SVA checks enabled");
    if (coverage_enabled) $display("XGS-PON functional coverage enabled");
  end

  function automatic bit legal_activation_transition(input logic [2:0] from_state,to_state);
    case (from_state)
      3'd0: legal_activation_transition = to_state inside {3'd0,3'd1,3'd6};
      3'd1: legal_activation_transition = to_state inside {3'd0,3'd1,3'd2,3'd6};
      3'd2: legal_activation_transition = to_state inside {3'd0,3'd2,3'd3,3'd6};
      3'd3: legal_activation_transition = to_state inside {3'd0,3'd2,3'd3,3'd4,3'd6};
      3'd4: legal_activation_transition = to_state inside {3'd0,3'd4,3'd5,3'd6};
      3'd5: legal_activation_transition = to_state inside {3'd0,3'd4,3'd5,3'd6};
      3'd6: legal_activation_transition = to_state inside {3'd0,3'd6};
      default: legal_activation_transition = 0;
    endcase
  endfunction

  property p_axis_stable(clk,reset,valid,ready,data,keep,last);
    @(posedge clk) disable iff (reset || !assertions_enabled)
      valid && !ready |=> valid && $stable({data,keep,last});
  endproperty
  a_olt_axis_stable: assert property(p_axis_stable(olt_tx_clk,olt_tx_reset,olt_s_valid,olt_s_ready,olt_s_data,olt_s_keep,olt_s_last))
    else begin assertion_failures++; $error("OLT AXI-Stream changed while stalled"); end
  a_onu_axis_stable: assert property(p_axis_stable(onu_tx_clk,onu_tx_reset,onu_s_valid,onu_s_ready,onu_s_data,onu_s_keep,onu_s_last))
    else begin assertion_failures++; $error("ONU1 AXI-Stream changed while stalled"); end
  a_onu2_axis_stable: assert property(p_axis_stable(onu2_tx_clk,onu2_tx_reset,onu2_s_valid,onu2_s_ready,onu2_s_data,onu2_s_keep,onu2_s_last))
    else begin assertion_failures++; $error("ONU2 AXI-Stream changed while stalled"); end
  a_ds_axis_stable: assert property(p_axis_stable(onu_rx_clk,onu_rx_reset,ds_m_valid,ds_m_ready,ds_m_data,ds_m_keep,ds_m_last))
    else begin assertion_failures++; $error("downstream AXI-Stream changed while stalled"); end

  a_activation_transition: assert property (@(posedge gtwiz_clk)
    disable iff (gtwiz_reset || !assertions_enabled)
    $changed(activation_state) |-> legal_activation_transition($past(activation_state),activation_state))
    else begin assertion_failures++; $error("illegal activation transition %0d -> %0d",$past(activation_state),activation_state); end

  a_sop_after_schedule: assert property (@(posedge olt_tx_clk)
    disable iff (olt_tx_reset || !assertions_enabled) schedule_fire |-> ##SOP_DELAY_CYCLES us_sop)
    else begin assertion_failures++; $error("SOP missing at scheduled delay"); end
  a_sop_has_schedule: assert property (@(posedge olt_tx_clk)
    disable iff (olt_tx_reset || !assertions_enabled) us_sop |-> $past(schedule_fire,SOP_DELAY_CYCLES))
    else begin assertion_failures++; $error("SOP without matching BWmap schedule"); end

  always @(posedge gtwiz_clk) begin
    if (gtwiz_reset) begin have_previous_grant <= 0; previous_grant_end <= 0; end
    else if (grant_valid && grant_ready) begin
      if (assertions_enabled && have_previous_grant && ({1'b0,grant_start} < previous_grant_end)) begin
        assertion_failures++; $error("overlapping DBA grant: start=%0d previous_end=%0d",grant_start,previous_grant_end);
      end
      previous_grant_end <= {1'b0,grant_start}+{1'b0,grant_size}; have_previous_grant <= 1;
    end
  end

  always @(posedge onu_rx_clk) begin
    if (onu_rx_reset) frame_words <= 0;
    else if (!ds_frame_check_active) frame_words <= 0;
    else if (ds_m_valid && ds_m_ready) begin
      if (assertions_enabled && ds_m_last && (frame_words+1 != EXPECTED_FRAME_WORDS)) begin
        assertion_failures++; $error("downstream frame length %0d, expected %0d",frame_words+1,EXPECTED_FRAME_WORDS);
      end
      if (assertions_enabled && !ds_m_last && (frame_words+1 >= EXPECTED_FRAME_WORDS)) begin
        assertion_failures++; $error("downstream frame exceeded %0d words",EXPECTED_FRAME_WORDS);
      end
      frame_words <= ds_m_last ? 0 : frame_words+1;
    end
  end

  covergroup protocol_cg @(posedge gtwiz_clk);
    option.per_instance = 1;
    cp_activation: coverpoint activation_state iff (coverage_enabled) {
      bins states[] = {[0:6]};
      bins o1_learn = (0=>1); bins learn_o2 = (1=>2); bins o2_o4 = (2=>3);
      bins o4_o5 = (3=>4); bins o5_o6 = (4=>5); bins o6_o5 = (5=>4);
      bins recovery[] = (3=>2),(3=>0),(4=>0),(5=>0),(6=>0);
      bins emergency[] = ([0:5]=>6);
    }
    cp_profile: coverpoint grant_profile iff (coverage_enabled && grant_valid && grant_ready) { bins profiles[]={[0:3]}; }
    cp_port: coverpoint observed_port_id iff (coverage_enabled && (xgem_accepted||xgem_rejected||xgem_malformed)) {
      bins provisioned={16'h1234}; bins broadcast={16'hffff}; bins default_port={16'h0000}; bins other=default;
    }
    cp_error: coverpoint {hec_uncorrectable,hec_corrected,xgem_malformed,xgem_rejected,xgem_accepted} iff (coverage_enabled) {
      bins accepted = {5'b00001}; bins rejected[] = {[5'b00010:5'b01000]};
      bins corrected = {5'b01001}; bins uncorrectable = {5'b10010};
    }
    profile_x_state: cross cp_profile,cp_activation iff (coverage_enabled);
  endgroup
  protocol_cg protocol_cov = new;

  cover property (@(posedge olt_tx_clk) coverage_enabled && schedule_fire ##SOP_DELAY_CYCLES us_sop);
  cover property (@(posedge onu_rx_clk) coverage_enabled && ds_frame_check_active && ds_m_valid && ds_m_ready && ds_m_last && (frame_words+1==EXPECTED_FRAME_WORDS));

  final if (coverage_enabled)
    $display("XGS-PON FUNCTIONAL COVERAGE: %0.2f%%",protocol_cov.get_inst_coverage());
endmodule
