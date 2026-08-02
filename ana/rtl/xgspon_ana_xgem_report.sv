// XGS-PON analyzer: passive XGEM header HEC report + verbatim passthrough.
//
// Modeled on onu/rtl/xgspon_onu_xgem_port_filter.sv's header-HEC-check logic
// (xgspon_hec_corrector over the 64-bit {header_word0,header_word1}
// codeword), but deliberately NOT that module: the port filter buffers a
// whole packet and DROPS anything not on its provisioned Port-ID list, which
// is exactly wrong for a passive monitor. onu/rtl/xgspon_onu_xgem_filter.sv
// (the other reference the task points at) turns out, on inspection, to be
// a structural HLEND/BWmap/PLOAM passthrough with no XGEM-header HEC check
// at all -- not actually a model for "HEC-checked passthrough" of XGEM
// packets. So this module is a new, small one, built in the same spirit as
// both: zero-latency wire-through of every word (s_axis mirrors straight to
// m_axis, same cycle, no buffering, so it can never stall or drop anything),
// with a side FSM that watches the same words to locate each packet's
// 2-word header (the stream's own m_axis_xgem_tlast from
// xgspon_onu_ds_framing_engine already marks individual XGEM packet
// boundaries) and reports accept/malformed + HEC status alongside it.
module xgspon_ana_xgem_report (
  input  wire        clock,
  input  wire        reset,

  input  wire        s_axis_tvalid,
  output wire         s_axis_tready,
  input  wire [31:0] s_axis_tdata,
  input  wire [3:0]  s_axis_tkeep,
  input  wire        s_axis_tlast,

  output wire        m_axis_tvalid,
  input  wire        m_axis_tready,
  output wire [31:0] m_axis_tdata,
  output wire [3:0]  m_axis_tkeep,
  output wire        m_axis_tlast,

  // Pulses one cycle per packet, aligned with the header word1 beat on
  // m_axis (i.e. exactly when {pkt_header_word0,pkt_header_word1} are both
  // valid/latched).
  output reg         pkt_header_valid,
  output reg  [31:0] pkt_header_word0,
  output reg  [31:0] pkt_header_word1,
  output reg         pkt_hec_ok,
  output reg         pkt_hec_corrected,
  output reg         pkt_hec_uncorrectable
);
  typedef enum logic [1:0] {HDR0, HDR1, PAY} state_t;
  state_t state;

  wire fire = s_axis_tvalid && s_axis_tready;

  // Pure wire-through: never buffers, never backpressures beyond whatever
  // the consumer (ds_capture's XGEM_CAP writer) asserts.
  assign s_axis_tready = m_axis_tready;
  assign m_axis_tvalid = s_axis_tvalid;
  assign m_axis_tdata  = s_axis_tdata;
  assign m_axis_tkeep  = s_axis_tkeep;
  assign m_axis_tlast  = s_axis_tlast;

  reg [31:0] header_word0_reg;
  wire [63:0] header_codeword = {header_word0_reg, s_axis_tdata};
  wire [63:0] corrected_header;
  wire corrected_header_valid, corrected_header_status, uncorrectable_header_status;

  xgspon_hec_corrector u_xgem_report_hec (
    .codeword_in(header_codeword),
    .codeword_out(corrected_header),
    .valid(corrected_header_valid),
    .corrected(corrected_header_status),
    .uncorrectable(uncorrectable_header_status)
  );

  always @(posedge clock) begin
    if (reset) begin
      state <= HDR0;
      header_word0_reg <= 32'd0;
      pkt_header_valid <= 1'b0;
      pkt_header_word0 <= 32'd0;
      pkt_header_word1 <= 32'd0;
      pkt_hec_ok <= 1'b0;
      pkt_hec_corrected <= 1'b0;
      pkt_hec_uncorrectable <= 1'b0;
    end else begin
      pkt_header_valid <= 1'b0;
      if (fire) begin
        case (state)
          HDR0: begin
            header_word0_reg <= s_axis_tdata;
            state <= s_axis_tlast ? HDR0 : HDR1;
          end
          HDR1: begin
            pkt_header_valid <= 1'b1;
            pkt_header_word0 <= header_word0_reg;
            pkt_header_word1 <= s_axis_tdata;
            pkt_hec_ok <= corrected_header_valid;
            pkt_hec_corrected <= corrected_header_status;
            pkt_hec_uncorrectable <= uncorrectable_header_status;
            state <= s_axis_tlast ? HDR0 : PAY;
          end
          PAY: if (s_axis_tlast) state <= HDR0;
          default: state <= HDR0;
        endcase
      end
    end
  end
endmodule
