// Four independent upstream T-CONT queues with occupancy reporting.
module onu_tcont_queues #(
  parameter integer NUM_TCONTS = 4,
  parameter integer DEPTH = 16
) (
  input  logic clk,
  input  logic reset,
  input  logic [$clog2(NUM_TCONTS)-1:0] enqueue_tcont,
  input  logic s_axis_tvalid,
  output logic s_axis_tready,
  input  logic [31:0] s_axis_tdata,
  input  logic [3:0] s_axis_tkeep,
  input  logic s_axis_tlast,
  input  logic grant_valid,
  output logic grant_ready,
  input  logic [$clog2(NUM_TCONTS)-1:0] grant_tcont,
  input  logic [15:0] grant_words,
  output logic m_axis_tvalid,
  input  logic m_axis_tready,
  output logic [31:0] m_axis_tdata,
  output logic [3:0] m_axis_tkeep,
  output logic m_axis_tlast,
  output logic [NUM_TCONTS*16-1:0] occupancy_words
);
  localparam PTR_WIDTH = $clog2(DEPTH);
  logic [36:0] storage [0:NUM_TCONTS-1][0:DEPTH-1];
  logic [PTR_WIDTH-1:0] write_pointer [0:NUM_TCONTS-1];
  logic [PTR_WIDTH-1:0] read_pointer [0:NUM_TCONTS-1];
  logic [15:0] count [0:NUM_TCONTS-1];
  logic active_grant;
  logic [$clog2(NUM_TCONTS)-1:0] active_tcont;
  logic [15:0] remaining_words;
  logic enqueue_fire, dequeue_fire;

  assign s_axis_tready = (count[enqueue_tcont] < DEPTH);
  assign enqueue_fire = s_axis_tvalid && s_axis_tready;
  assign grant_ready = !active_grant;
  assign m_axis_tvalid = active_grant &&
                         (count[active_tcont] != 0);
  assign m_axis_tdata = storage[active_tcont][read_pointer[active_tcont]][36:5];
  assign m_axis_tkeep = storage[active_tcont][read_pointer[active_tcont]][4:1];
  assign m_axis_tlast =
      m_axis_tvalid && ((remaining_words == 1) ||
      storage[active_tcont][read_pointer[active_tcont]][0]);
  assign dequeue_fire = m_axis_tvalid && m_axis_tready;

  always_comb
    for (int queue = 0; queue < NUM_TCONTS; queue++)
      occupancy_words[queue*16 +: 16] = count[queue];

  always_ff @(posedge clk) begin
    if (reset) begin
      active_grant <= 0;
      active_tcont <= 0;
      remaining_words <= 0;
      for (int queue = 0; queue < NUM_TCONTS; queue++) begin
        write_pointer[queue] <= 0;
        read_pointer[queue] <= 0;
        count[queue] <= 0;
      end
    end
    else begin
      if (enqueue_fire) begin
        storage[enqueue_tcont][write_pointer[enqueue_tcont]] <=
            {s_axis_tdata, s_axis_tkeep, s_axis_tlast};
        write_pointer[enqueue_tcont] <= write_pointer[enqueue_tcont] + 1'b1;
      end
      if (grant_valid && grant_ready && (count[grant_tcont] != 0)) begin
        active_grant <= 1;
        active_tcont <= grant_tcont;
        remaining_words <= (grant_words < count[grant_tcont]) ?
                           grant_words : count[grant_tcont];
      end
      if (dequeue_fire) begin
        read_pointer[active_tcont] <= read_pointer[active_tcont] + 1'b1;
        remaining_words <= remaining_words - 1'b1;
        if ((remaining_words == 1) ||
            storage[active_tcont][read_pointer[active_tcont]][0])
          active_grant <= 0;
      end

      for (int queue = 0; queue < NUM_TCONTS; queue++) begin
        case ({enqueue_fire && (enqueue_tcont == queue),
               dequeue_fire && (active_tcont == queue)})
          2'b10: count[queue] <= count[queue] + 1'b1;
          2'b01: count[queue] <= count[queue] - 1'b1;
          default: count[queue] <= count[queue];
        endcase
      end
    end
  end
endmodule
