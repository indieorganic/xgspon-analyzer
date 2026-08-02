module xgspon_olt_tx_framer32 (
  input wire clk, input wire rst, input wire enable,
  input wire [63:0] psync, input wire [7:0] oc_pit,
  input wire [31:0] oc_pon_id, input wire [8:0] oc_tol,
  input wire [50:0] sfc_initial,
  input wire [31:0] s_tdata, input wire [3:0] s_tkeep,
  input wire s_tlast, input wire s_tvalid, output wire s_tready,
  output reg [31:0] m_tdata, output reg [3:0] m_tkeep,
  output reg m_tlast, output reg m_tvalid, input wire m_tready,
  output wire ds_sop, output wire [50:0] current_sfc
);
  localparam [63:0] PSBD_SCRAMBLE = 64'h0f0f0f0f0f0f0f0f;
  localparam [2:0] IDLE=0, PSYNC=1, SFC=2, OC=3, PAYLOAD=4;
  reg [2:0] state;
  reg word_select;
  reg [50:0] sfc_count;
  reg [57:0] lfsr;
  integer bit_index;
  reg [57:0] lfsr_next;
  reg [31:0] scrambled_word;
  reg feedback;

  function automatic [11:0] bch_rem12_51(input [50:0] body);
    reg [11:0] remainder; reg fb; integer k;
    begin
      remainder = 0;
      for (k=50; k>=0; k=k-1) begin
        fb = body[k] ^ remainder[11];
        remainder = {remainder[10:0],1'b0};
        if (fb) remainder = remainder ^ 12'h529;
      end
      bch_rem12_51 = remainder;
    end
  endfunction
  function automatic [63:0] build_hec(input [50:0] body);
    reg [11:0] remainder;
    begin
      remainder = bch_rem12_51(body);
      build_hec = {body, remainder, ^{body,remainder}};
    end
  endfunction
  wire [63:0] sfc_word = build_hec(sfc_count);
  wire [63:0] oc_word = build_hec({oc_pit,oc_pon_id,2'b00,oc_tol});
  wire fire = m_tvalid && m_tready;
  assign s_tready = (state == PAYLOAD) && m_tready;
  assign ds_sop = (state == PSYNC) && !word_select;
  assign current_sfc = sfc_count;

  always @* begin
    lfsr_next = lfsr;
    scrambled_word = 0;
    for (bit_index=0; bit_index<32; bit_index=bit_index+1) begin
      scrambled_word[bit_index] = s_tdata[bit_index] ^ lfsr_next[57];
      feedback = lfsr_next[57] ^ lfsr_next[38];
      lfsr_next = {lfsr_next[56:0],feedback};
    end
  end

  always @* begin
    m_tdata=0; m_tkeep=4'hf; m_tlast=0; m_tvalid=0;
    case (state)
      PSYNC: begin m_tvalid=1; m_tdata=word_select ? psync[31:0] : psync[63:32]; end
      SFC: begin m_tvalid=1; m_tdata=(word_select ? sfc_word[31:0] : sfc_word[63:32]) ^
                                     (word_select ? PSBD_SCRAMBLE[31:0] : PSBD_SCRAMBLE[63:32]); end
      OC: begin m_tvalid=1; m_tdata=(word_select ? oc_word[31:0] : oc_word[63:32]) ^
                                    (word_select ? PSBD_SCRAMBLE[31:0] : PSBD_SCRAMBLE[63:32]); end
      PAYLOAD: begin m_tvalid=s_tvalid; m_tdata=scrambled_word; m_tkeep=s_tkeep; m_tlast=s_tlast; end
      default: begin m_tdata=0; m_tkeep=0; m_tlast=0; m_tvalid=0; end
    endcase
  end

  always @(posedge clk) begin
    if (rst) begin state<=IDLE; word_select<=0; sfc_count<=sfc_initial; lfsr<={sfc_initial,7'h7f}; end
    else begin
      case (state)
        IDLE: begin
          if (!enable) begin sfc_count<=sfc_initial; lfsr<={sfc_initial,7'h7f}; end
          else if (s_tvalid) begin state<=PSYNC; word_select<=0; lfsr<={sfc_count,7'h7f}; end
        end
        PSYNC,SFC,OC: if (fire) begin
          if (!word_select) word_select<=1;
          else begin word_select<=0; if(state==PSYNC) state<=SFC; else if(state==SFC) state<=OC; else state<=PAYLOAD; end
        end
        PAYLOAD: if (fire) begin
          lfsr <= lfsr_next;
          if (s_tlast) begin state<=IDLE; sfc_count<=sfc_count+1'b1; end
        end
        default: state<=IDLE;
      endcase
    end
  end
endmodule
