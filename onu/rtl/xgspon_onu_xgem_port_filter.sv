// Buffered downstream XGEM Port-ID filter.
//
// The complete AXI packet is retained until its 64-bit XGEM header and PLI
// length have been validated.  This guarantees that a malformed packet cannot
// leak to the client before a late TLAST/length error is detected.
module xgspon_onu_xgem_port_filter #(
  parameter integer MAX_FRAME_BYTES = 2048,
  parameter integer PROVISION_SLOTS = 8,
  parameter logic [15:0] BROADCAST_PORT_ID = 16'hffff,
  parameter logic        DEFAULT_PORT_VALID = 1'b0,
  parameter logic [15:0] DEFAULT_PORT_ID = 16'd0
) (
  input  logic        clock,
  input  logic        reset,

  input  logic        provision_valid,
  input  logic        provision_add,
  input  logic [15:0] provision_port_id,

  input  logic        s_axis_tvalid,
  output logic        s_axis_tready,
  input  logic [31:0] s_axis_tdata,
  input  logic [3:0]  s_axis_tkeep,
  input  logic        s_axis_tlast,

  output logic        m_axis_tvalid,
  input  logic        m_axis_tready,
  output logic [31:0] m_axis_tdata,
  output logic [3:0]  m_axis_tkeep,
  output logic        m_axis_tlast,

  output logic        accepted,
  output logic        rejected,
  output logic        malformed,
  output logic        hec_corrected,
  output logic        hec_uncorrectable
);
  localparam integer MAX_FRAME_WORDS = (MAX_FRAME_BYTES + 3) / 4;
  localparam integer WORD_COUNT_W =
      (MAX_FRAME_WORDS <= 2) ? 1 : $clog2(MAX_FRAME_WORDS + 1);
  localparam integer BYTE_COUNT_W =
      (MAX_FRAME_BYTES <= 8) ? 4 : $clog2(MAX_FRAME_BYTES + 1);

  typedef enum logic [1:0] {COLLECT, DROP, SEND} state_t;
  state_t state;

  logic [31:0] frame_data [0:MAX_FRAME_WORDS-1];
  logic [3:0] frame_keep [0:MAX_FRAME_WORDS-1];
  logic [WORD_COUNT_W-1:0] write_word_count;
  logic [WORD_COUNT_W-1:0] frame_word_count;
  logic [WORD_COUNT_W-1:0] read_word_index;
  logic [BYTE_COUNT_W-1:0] byte_count;
  logic [15:0] provisioned_ports [0:PROVISION_SLOTS-1];
  logic [PROVISION_SLOTS-1:0] provisioned_valid;
  wire [63:0] collected_header =
      {frame_data[0], (write_word_count == 1) ?
       s_axis_tdata : frame_data[1]};
  wire [63:0] corrected_header;
  wire corrected_header_valid;
  wire corrected_header_status;
  wire uncorrectable_header_status;

  xgspon_hec_corrector u_xgem_hec_corrector (
    .codeword_in(collected_header),
    .codeword_out(corrected_header),
    .valid(corrected_header_valid),
    .corrected(corrected_header_status),
    .uncorrectable(uncorrectable_header_status)
  );

  function automatic [2:0] keep_bytes(input logic [3:0] keep);
    case (keep)
      4'b0000: keep_bytes = 0;
      4'b1000: keep_bytes = 1;
      4'b1100: keep_bytes = 2;
      4'b1110: keep_bytes = 3;
      4'b1111: keep_bytes = 4;
      default: keep_bytes = 7; // Invalid/non-contiguous TKEEP.
    endcase
  endfunction

  function automatic [11:0] hec_remainder(input logic [50:0] body);
    logic [11:0] remainder;
    logic feedback;
    begin
      remainder = '0;
      for (int bit_index = 50; bit_index >= 0; bit_index--) begin
        feedback = body[bit_index] ^ remainder[11];
        remainder = {remainder[10:0], 1'b0};
        if (feedback) begin
          remainder[10] ^= 1'b1;
          remainder[8]  ^= 1'b1;
          remainder[5]  ^= 1'b1;
          remainder[4]  ^= 1'b1;
          remainder[3]  ^= 1'b1;
          remainder[0]  ^= 1'b1;
        end
      end
      hec_remainder = remainder;
    end
  endfunction

  function automatic logic header_hec_valid(input logic [63:0] header);
    logic [11:0] expected_remainder;
    begin
      expected_remainder = hec_remainder(header[63:13]);
      header_hec_valid = (header[12:1] == expected_remainder) &&
                         (header[0] == ^{header[63:13],
                                        expected_remainder});
    end
  endfunction

  function automatic logic port_is_provisioned(input logic [15:0] port_id);
    logic match;
    begin
      match = (port_id == BROADCAST_PORT_ID);
      for (int slot = 0; slot < PROVISION_SLOTS; slot++)
        if (provisioned_valid[slot] &&
            (provisioned_ports[slot] == port_id))
          match = 1'b1;
      port_is_provisioned = match;
    end
  endfunction

  // DROP must keep accepting (and discarding) words: it is only left once a
  // tlast is observed, and the sole source of new words is this same
  // s_axis interface. Gating tready on (state==COLLECT) alone left DROP
  // permanently deadlocked -- the very first malformed/oversized mid-packet
  // word (e.g. a non-full TKEEP on a non-final beat) drove the FSM into
  // DROP and then s_axis_tready stayed 0 forever, since DROP's own exit
  // condition (`s_axis_tvalid && s_axis_tlast`) can never be satisfied
  // without ever accepting another word. Found empirically: real downstream
  // FS-frame payload beyond the handful of well-formed XGEM packets this
  // regression injects is not itself further XGEM-packet-structured, so the
  // very next real byte sequence the framing engine hands this filter
  // reliably triggers DROP and wedges the whole shared-backpressure
  // descrambler_tready fan-out (see xgspon_onu_top.sv's
  // framing_engine_2_desc_tready/xgem_2_desc_tready AND), silently
  // stalling the ONU's entire downstream receive path -- including the
  // unrelated legacy HLend/BWmap/PLOAM header monitor -- from the second
  // downstream frame onward.
  assign s_axis_tready = ((state == COLLECT) &&
                          (write_word_count < MAX_FRAME_WORDS)) ||
                         (state == DROP);
  assign m_axis_tvalid = (state == SEND);
  assign m_axis_tdata = (state == SEND) ?
                        frame_data[read_word_index] : 32'd0;
  assign m_axis_tkeep = (state == SEND) ?
                        frame_keep[read_word_index] : 4'd0;
  assign m_axis_tlast = (state == SEND) &&
                        (read_word_index == frame_word_count - 1'b1);

  always_ff @(posedge clock) begin : filter_sequential
    logic [63:0] completed_header;
    logic [BYTE_COUNT_W:0] completed_bytes;
    logic [2:0] current_bytes;
    logic packet_valid;
    logic port_allowed;
    logic provision_handled;

    accepted <= 1'b0;
    rejected <= 1'b0;
    malformed <= 1'b0;
    hec_corrected <= 1'b0;
    hec_uncorrectable <= 1'b0;

    if (reset) begin
      state <= COLLECT;
      write_word_count <= '0;
      frame_word_count <= '0;
      read_word_index <= '0;
      byte_count <= '0;
      provisioned_valid <= '0;
      for (int slot = 0; slot < PROVISION_SLOTS; slot++)
        provisioned_ports[slot] <= '0;
      provisioned_valid[0] <= DEFAULT_PORT_VALID;
      provisioned_ports[0] <= DEFAULT_PORT_ID;
    end
    else begin
      if (provision_valid) begin
        provision_handled = 1'b0;
        for (int slot = 0; slot < PROVISION_SLOTS; slot++) begin
          if (!provision_handled && provisioned_valid[slot] &&
              (provisioned_ports[slot] == provision_port_id)) begin
            provisioned_valid[slot] <= provision_add;
            provision_handled = 1'b1;
          end
        end
        if (provision_add && !provision_handled) begin
          for (int slot = 0; slot < PROVISION_SLOTS; slot++) begin
            if (!provision_handled && !provisioned_valid[slot]) begin
              provisioned_ports[slot] <= provision_port_id;
              provisioned_valid[slot] <= 1'b1;
              provision_handled = 1'b1;
            end
          end
        end
      end

      case (state)
        COLLECT: begin
          if (s_axis_tvalid && s_axis_tready) begin
            frame_data[write_word_count] <= s_axis_tdata;
            frame_keep[write_word_count] <= s_axis_tkeep;
            current_bytes = keep_bytes(s_axis_tkeep);
            completed_bytes = byte_count + current_bytes;

            if (s_axis_tlast) begin
              completed_header = corrected_header;
              packet_valid = (write_word_count >= 1) &&
                             (frame_keep[0] == 4'hf) &&
                             (s_axis_tkeep != 4'd0) &&
                             (current_bytes <= 4) &&
                             corrected_header_valid &&
                             (completed_bytes ==
                              (completed_header[63:50] + 8));
              port_allowed =
                  port_is_provisioned(completed_header[47:32]);
              write_word_count <= '0;
              byte_count <= '0;
              hec_corrected <= corrected_header_status;
              hec_uncorrectable <= uncorrectable_header_status;
              if (!packet_valid) begin
                malformed <= 1'b1;
              end
              else if (!port_allowed) begin
                rejected <= 1'b1;
              end
              else begin
                frame_data[0] <= corrected_header[63:32];
                frame_data[1] <= corrected_header[31:0];
                frame_word_count <= write_word_count + 1'b1;
                read_word_index <= '0;
                state <= SEND;
                accepted <= 1'b1;
              end
            end
            else if ((current_bytes != 4) ||
                     (write_word_count == MAX_FRAME_WORDS-1)) begin
              state <= DROP;
            end
            else begin
              write_word_count <= write_word_count + 1'b1;
              byte_count <= completed_bytes[BYTE_COUNT_W-1:0];
            end
          end
        end

        DROP: begin
          if (s_axis_tvalid && s_axis_tlast) begin
            state <= COLLECT;
            write_word_count <= '0;
            byte_count <= '0;
            malformed <= 1'b1;
          end
        end

        SEND: begin
          if (m_axis_tvalid && m_axis_tready) begin
            if (m_axis_tlast) begin
              state <= COLLECT;
              read_word_index <= '0;
            end
            else begin
              read_word_index <= read_word_index + 1'b1;
            end
          end
        end
      endcase
    end
  end
endmodule
