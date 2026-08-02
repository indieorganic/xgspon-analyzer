//===============================================================================
// Filename        : onu_alloc_id_manager.sv
// Author          : Che-Wei Chang
// Created On      : 2026-06-18 11:00
//
// Description     : 1. Maintain Alloc-IDs
//                   2. Filter BWmaps and send them to T-CONT Engine and PHY Encap
//===============================================================================

module xgspon_onu_alloc_id_manager (
  input         clock,
  input         reset,

  // ---------------------------------------------------------
  // 32-bit AXI Stream Slave (Input Alloc-ID from PLOAM Engine)
  // ---------------------------------------------------------
  input                s_axis_alloc_id_tvalid,
  output logic         s_axis_alloc_id_tready,
  input [15:0]         s_axis_alloc_id_tdata,  // { type, alloc_id }, type 2'b00: create, 2'b01: add, 2'b10: delete, 2'b11: delete all

  // ---------------------------------------------------------
  // 64-bit AXI Stream Slave (Input BWmap from BWmap Engine)
  // ---------------------------------------------------------
  input                s_axis_bwmap_tvalid,
  output logic         s_axis_bwmap_tready,
  input [63:0]         s_axis_bwmap_tdata,

  // ---------------------------------------------------------
  // 64-bit AXI Stream Master (Output to T-CONT Manager)
  // ---------------------------------------------------------
  output logic         m_axis_bwmap_tvalid,
  input                m_axis_bwmap_tready,
  output logic [63:0]  m_axis_bwmap_tdata
);

// ========================================================
// Parameter
// ========================================================

parameter MAX_ALLOC_ID = 4;

// ========================================================
// Type define
// ========================================================

typedef enum logic [1:0] {
  ALLOC_CREATE     = 2'b00,
  ALLOC_ADD        = 2'b01,
  ALLOC_DELETE     = 2'b10,
  ALLOC_DELETE_ALL = 2'b11
} alloc_type_e;

typedef enum logic [1:0] {
  ST_IDLE   = 2'b00,
  ST_SEARCH = 2'b01
} state_e;

// ========================================================
// Signal define
// ========================================================

integer                  i, j;

logic                    in_alloc_id_fire;

logic [13:0]             alloc_ids      [0:MAX_ALLOC_ID-1];
logic                    alloc_id_valid [0:MAX_ALLOC_ID-1];

logic [MAX_ALLOC_ID-1:0] is_alloc_ids;

alloc_type_e             alloc_type;
logic [13:0]             alloc_id_in;

// FSM
state_e                  state;

// Search counter
logic [$clog2(MAX_ALLOC_ID)-1:0] search_idx;

// Latch operation when entering SEARCH
alloc_type_e             op_type;
logic [13:0]             op_alloc_id;

// ADD: track if already found an empty slot or existing entry
logic                    add_written;
logic                    add_exist;

// ========================================================
// Main code
// ========================================================

assign alloc_type  = alloc_type_e'(s_axis_alloc_id_tdata[15:14]);
assign alloc_id_in = s_axis_alloc_id_tdata[13:0];

// alloc_id fire only when IDLE
assign s_axis_alloc_id_tready = (state == ST_IDLE);
assign in_alloc_id_fire       = s_axis_alloc_id_tvalid & s_axis_alloc_id_tready;

// ========================================================
// FSM + Alloc-ID Table
// ========================================================

always_ff @(posedge clock) begin
  if (reset) begin
    state      <= ST_IDLE;
    search_idx <= '0;
    op_type    <= ALLOC_CREATE;
    op_alloc_id<= '0;
    add_written<= 1'b0;
    add_exist  <= 1'b0;
    for (i = 0; i < MAX_ALLOC_ID; i++) begin
      alloc_ids     [i] <= 14'h0;
      alloc_id_valid[i] <= 1'b0;
    end
  end
  else begin
    case (state)

      // ----------------------------------------------------
      // IDLE: wait for alloc_id command
      // ----------------------------------------------------
      ST_IDLE : begin
        if (in_alloc_id_fire) begin
          case (alloc_type)

            // CREATE: clear all, write slot[0] immediately
            ALLOC_CREATE : begin
              for (i = 0; i < MAX_ALLOC_ID; i++) begin
                alloc_ids     [i] <= 14'h0;
                alloc_id_valid[i] <= 1'b0;
              end
              alloc_ids     [0] <= alloc_id_in;
              alloc_id_valid[0] <= 1'b1;
              // No need to search, stay IDLE
            end

            // DELETE ALL: clear all immediately
            ALLOC_DELETE_ALL : begin
              for (i = 0; i < MAX_ALLOC_ID; i++) begin
                alloc_ids     [i] <= 14'h0;
                alloc_id_valid[i] <= 1'b0;
              end
              // No need to search, stay IDLE
            end

            // ADD / DELETE: need to search slot by slot
            ALLOC_ADD, ALLOC_DELETE : begin
              op_type     <= alloc_type;
              op_alloc_id <= alloc_id_in;
              search_idx  <= '0;
              add_written <= 1'b0;
              add_exist   <= 1'b0;
              state       <= ST_SEARCH;
            end

          endcase
        end
      end

      // ----------------------------------------------------
      // SEARCH: check one slot per cycle
      // ----------------------------------------------------
      ST_SEARCH : begin
        case (op_type)

          // --------------------------------------------------
          // ADD: find duplicate first, then find empty slot
          //   - If current slot matches op_alloc_id -> mark exist
          //   - If current slot is empty and not written
          //     and not exist -> write here, mark written
          // --------------------------------------------------
          ALLOC_ADD : begin
            // Check if already exist
            if (alloc_id_valid[search_idx] && (alloc_ids[search_idx] == op_alloc_id)) begin
              add_exist <= 1'b1;
            end

            // Write to first empty slot (only if not existed yet)
            // We confirm "not exist" only after full scan,
            // so write tentatively and cancel if exist found
            if (!alloc_id_valid[search_idx] && !add_written && !add_exist) begin
              alloc_ids     [search_idx] <= op_alloc_id;
              alloc_id_valid[search_idx] <= 1'b1;
              add_written               <= 1'b1;
            end

            // Last slot reached -> finish
            if (search_idx == MAX_ALLOC_ID-1) begin
              // If we found a duplicate after writing -> undo the write
              // But: if add_exist was set THIS cycle (same cycle as last slot),
              // combine both checks
              if (alloc_id_valid[search_idx] && (alloc_ids[search_idx] == op_alloc_id)) begin
                // exist detected on last slot, undo tentative write
                if (add_written) begin
                  // find which slot was written and clear it
                  // (written slot is tracked implicitly; undo all tentative)
                  for (i = 0; i < MAX_ALLOC_ID; i++) begin
                    if (alloc_id_valid[i] && (alloc_ids[i] == op_alloc_id) && (i != search_idx)) begin
                      alloc_ids     [i] <= 14'h0;
                      alloc_id_valid[i] <= 1'b0;
                    end
                  end
                end
              end
              state <= ST_IDLE;
            end
            else begin
              search_idx <= search_idx + 1'b1;
            end
          end

          // --------------------------------------------------
          // DELETE: clear the matched slot
          // --------------------------------------------------
          ALLOC_DELETE : begin
            if (alloc_id_valid[search_idx] && (alloc_ids[search_idx] == op_alloc_id)) begin
              alloc_ids     [search_idx] <= 14'h0;
              alloc_id_valid[search_idx] <= 1'b0;
            end

            if (search_idx == MAX_ALLOC_ID-1) begin
              state <= ST_IDLE;
            end
            else begin
              search_idx <= search_idx + 1'b1;
            end
          end

        endcase
      end

    endcase
  end
end

// ========================================================
// BWmap filter
// ========================================================

// Pull down bwmap ready during SEARCH
assign s_axis_bwmap_tready = m_axis_bwmap_tready & (state == ST_IDLE);

always_comb begin
  for (j = 0; j < MAX_ALLOC_ID; j++) begin
    is_alloc_ids[j] = s_axis_bwmap_tvalid
                    && alloc_id_valid[j]
                    && (alloc_ids[j] == s_axis_bwmap_tdata[63:50]);
  end
end

assign m_axis_bwmap_tvalid = s_axis_bwmap_tvalid & (|is_alloc_ids);
assign m_axis_bwmap_tdata  = s_axis_bwmap_tdata;

endmodule