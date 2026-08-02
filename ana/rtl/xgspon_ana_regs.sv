// XGS-PON protocol analyzer: AXI4-Lite config/status/IRQ register file.
// Same coding style as olt/rtl/xgspon_olt_regs.sv (this project's established
// template for an AXI4-Lite slave register bank). See
// ana/doc/XGSPON_ANALYZER_FPGA_CORE.md for the full register map table.
module xgspon_ana_regs #(
  parameter integer ADDR_WIDTH = 12
) (
  input  wire                  aclk,
  input  wire                  aresetn,
  input  wire [ADDR_WIDTH-1:0] s_axi_awaddr,
  input  wire                  s_axi_awvalid,
  output wire                  s_axi_awready,
  input  wire [31:0]           s_axi_wdata,
  input  wire [3:0]            s_axi_wstrb,
  input  wire                  s_axi_wvalid,
  output wire                  s_axi_wready,
  output reg  [1:0]            s_axi_bresp,
  output reg                   s_axi_bvalid,
  input  wire                  s_axi_bready,
  input  wire [ADDR_WIDTH-1:0] s_axi_araddr,
  input  wire                  s_axi_arvalid,
  output wire                  s_axi_arready,
  output reg  [31:0]           s_axi_rdata,
  output reg  [1:0]            s_axi_rresp,
  output reg                   s_axi_rvalid,
  input  wire                  s_axi_rready,

  // Status inputs (from the DS/US capture chains and write-DMA engines)
  input  wire                  ds_busy,
  input  wire                  us_busy,
  input  wire                  ds_done,
  input  wire                  us_done,
  input  wire                  ds_dma_error,
  input  wire                  us_dma_error,
  input  wire                  ds_locked,
  input  wire                  us_locked,
  input  wire [50:0]           ds_sfc,
  input  wire [31:0]           ds_capture_count,
  input  wire [31:0]           us_capture_count,

  // Control/config outputs
  output reg                   core_enable,
  output reg                   soft_reset,
  output reg                   ds_rx_start,
  output reg                   us_rx_start,
  output reg                   irq,
  output reg  [63:0]           ds_rx_address,
  output reg  [31:0]           ds_rx_length_bytes,
  output reg  [63:0]           us_rx_address,
  output reg  [31:0]           us_rx_length_bytes,
  output reg  [31:0]           ds_frame_bytes,
  output reg  [63:0]           psync,
  output reg  [7:0]            oc_pit,
  output reg  [31:0]           oc_pon_id,
  output reg  [8:0]            oc_tol,
  output reg  [15:0]           default_grant_size,
  output reg  [15:0]           teqd_cycles,
  output reg  [63:0]           delimiter [0:3],
  output reg  [3:0]            delimiter_length [0:3],
  output reg                   profile_fec [0:3]
);

  localparam [11:0] REG_ID              = 12'h000;
  localparam [11:0] REG_VERSION         = 12'h004;
  localparam [11:0] REG_CONTROL         = 12'h008;
  localparam [11:0] REG_STATUS          = 12'h00c;
  localparam [11:0] REG_IRQ_ENABLE      = 12'h010;
  localparam [11:0] REG_IRQ_STATUS      = 12'h014;
  localparam [11:0] REG_DS_RX_ADDR_LO   = 12'h020;
  localparam [11:0] REG_DS_RX_ADDR_HI   = 12'h024;
  localparam [11:0] REG_DS_RX_LENGTH    = 12'h028;
  localparam [11:0] REG_US_RX_ADDR_LO   = 12'h030;
  localparam [11:0] REG_US_RX_ADDR_HI   = 12'h034;
  localparam [11:0] REG_US_RX_LENGTH    = 12'h038;
  localparam [11:0] REG_DS_FRAME_BYTES  = 12'h040;
  localparam [11:0] REG_PSYNC_LO        = 12'h044;
  localparam [11:0] REG_PSYNC_HI        = 12'h048;
  localparam [11:0] REG_OC_PIT_TOL      = 12'h04c;
  localparam [11:0] REG_OC_PON_ID       = 12'h050;
  localparam [11:0] REG_GRANT_TEQD      = 12'h054;
  localparam [11:0] REG_PROFILE0        = 12'h080;
  localparam [11:0] REG_DS_SFC_LO       = 12'h0e0;
  localparam [11:0] REG_DS_SFC_HI       = 12'h0e4;
  localparam [11:0] REG_DS_CAPTURE_CNT  = 12'h0e8;
  localparam [11:0] REG_US_CAPTURE_CNT  = 12'h0ec;

  reg aw_hold, w_hold;
  reg [ADDR_WIDTH-1:0] awaddr_hold;
  reg [31:0] wdata_hold;
  reg [3:0] wstrb_hold;
  reg [2:0] irq_enable, irq_status;
  integer i;

  assign s_axi_awready = !aw_hold && !s_axi_bvalid;
  assign s_axi_wready  = !w_hold && !s_axi_bvalid;
  assign s_axi_arready = !s_axi_rvalid;

  function automatic [31:0] merge_wstrb;
    input [31:0] old_value;
    input [31:0] new_value;
    input [3:0] strobe;
    integer byte_index;
    begin
      merge_wstrb = old_value;
      for (byte_index = 0; byte_index < 4; byte_index = byte_index + 1)
        if (strobe[byte_index])
          merge_wstrb[byte_index*8 +: 8] = new_value[byte_index*8 +: 8];
    end
  endfunction

  wire write_fire = aw_hold && w_hold && !s_axi_bvalid;
  wire [11:0] wr_addr = {awaddr_hold[11:2], 2'b00};
  // event_bits: {dma_error, us_done, ds_done} -- matches irq_enable/irq_status bit order.
  wire [2:0] event_bits = {(ds_dma_error||us_dma_error), us_done, ds_done};

  always @(posedge aclk) begin
    if (!aresetn) begin
      aw_hold <= 1'b0;
      w_hold <= 1'b0;
      s_axi_bvalid <= 1'b0;
      s_axi_bresp <= 2'b00;
      s_axi_rvalid <= 1'b0;
      s_axi_rresp <= 2'b00;
      s_axi_rdata <= 32'd0;
      core_enable <= 1'b0;
      soft_reset <= 1'b0;
      ds_rx_start <= 1'b0;
      us_rx_start <= 1'b0;
      ds_rx_address <= 64'd0;
      ds_rx_length_bytes <= 32'd65536;
      us_rx_address <= 64'd0;
      us_rx_length_bytes <= 32'd65536;
      ds_frame_bytes <= 32'd135432;
      psync <= 64'hc5e51840fd59bb49;
      oc_pit <= 8'h0c;
      oc_pon_id <= 32'h12345678;
      oc_tol <= 9'h1ff;
      default_grant_size <= 16'd32;
      teqd_cycles <= 16'd200;
      irq_enable <= 3'd0;
      irq_status <= 3'd0;
      for (i = 0; i < 4; i = i + 1) begin
        delimiter[i] <= 64'ha37670c900000000;
        delimiter_length[i] <= 4'd4;
        profile_fec[i] <= (i != 0);
      end
    end else begin
      ds_rx_start <= 1'b0;
      us_rx_start <= 1'b0;
      soft_reset <= 1'b0;
      irq_status <= irq_status | event_bits;

      if (s_axi_awready && s_axi_awvalid) begin
        aw_hold <= 1'b1;
        awaddr_hold <= s_axi_awaddr;
      end
      if (s_axi_wready && s_axi_wvalid) begin
        w_hold <= 1'b1;
        wdata_hold <= s_axi_wdata;
        wstrb_hold <= s_axi_wstrb;
      end
      if (write_fire) begin
        aw_hold <= 1'b0;
        w_hold <= 1'b0;
        s_axi_bvalid <= 1'b1;
        s_axi_bresp <= 2'b00;
        case (wr_addr)
          REG_CONTROL: begin
            core_enable <= wdata_hold[0];
            soft_reset <= wdata_hold[1];
            ds_rx_start <= wdata_hold[2];
            us_rx_start <= wdata_hold[3];
          end
          REG_IRQ_ENABLE: irq_enable <= wdata_hold[2:0];
          REG_IRQ_STATUS: irq_status <= (irq_status | event_bits) & ~wdata_hold[2:0];
          REG_DS_RX_ADDR_LO: ds_rx_address[31:0] <= merge_wstrb(ds_rx_address[31:0], wdata_hold, wstrb_hold);
          REG_DS_RX_ADDR_HI: ds_rx_address[63:32] <= merge_wstrb(ds_rx_address[63:32], wdata_hold, wstrb_hold);
          REG_DS_RX_LENGTH: ds_rx_length_bytes <= merge_wstrb(ds_rx_length_bytes, wdata_hold, wstrb_hold);
          REG_US_RX_ADDR_LO: us_rx_address[31:0] <= merge_wstrb(us_rx_address[31:0], wdata_hold, wstrb_hold);
          REG_US_RX_ADDR_HI: us_rx_address[63:32] <= merge_wstrb(us_rx_address[63:32], wdata_hold, wstrb_hold);
          REG_US_RX_LENGTH: us_rx_length_bytes <= merge_wstrb(us_rx_length_bytes, wdata_hold, wstrb_hold);
          REG_DS_FRAME_BYTES: ds_frame_bytes <= merge_wstrb(ds_frame_bytes, wdata_hold, wstrb_hold);
          REG_PSYNC_LO: psync[31:0] <= merge_wstrb(psync[31:0], wdata_hold, wstrb_hold);
          REG_PSYNC_HI: psync[63:32] <= merge_wstrb(psync[63:32], wdata_hold, wstrb_hold);
          REG_OC_PIT_TOL: begin oc_pit <= wdata_hold[7:0]; oc_tol <= wdata_hold[16:8]; end
          REG_OC_PON_ID: oc_pon_id <= merge_wstrb(oc_pon_id, wdata_hold, wstrb_hold);
          REG_GRANT_TEQD: begin default_grant_size <= wdata_hold[15:0]; teqd_cycles <= wdata_hold[31:16]; end
          12'h080, 12'h090, 12'h0a0, 12'h0b0:
            delimiter[wr_addr[5:4]][31:0] <= wdata_hold;
          12'h084, 12'h094, 12'h0a4, 12'h0b4:
            delimiter[wr_addr[5:4]][63:32] <= wdata_hold;
          12'h088, 12'h098, 12'h0a8, 12'h0b8: begin
            delimiter_length[wr_addr[5:4]] <= wdata_hold[3:0];
            profile_fec[wr_addr[5:4]] <= wdata_hold[8];
          end
          default: s_axi_bresp <= 2'b10;
        endcase
      end
      if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 1'b0;

      if (s_axi_arready && s_axi_arvalid) begin
        s_axi_rvalid <= 1'b1;
        s_axi_rresp <= 2'b00;
        case ({s_axi_araddr[11:2], 2'b00})
          REG_ID: s_axi_rdata <= 32'h58475341; // "XGSA"
          REG_VERSION: s_axi_rdata <= 32'h00010000;
          REG_CONTROL: s_axi_rdata <= {28'd0, 3'd0, core_enable};
          REG_STATUS: s_axi_rdata <= {23'd0, us_dma_error, ds_dma_error, us_locked, ds_locked,
                                      (ds_dma_error||us_dma_error), us_done, ds_done, us_busy, ds_busy};
          REG_IRQ_ENABLE: s_axi_rdata <= {29'd0, irq_enable};
          REG_IRQ_STATUS: s_axi_rdata <= {29'd0, irq_status};
          REG_DS_RX_ADDR_LO: s_axi_rdata <= ds_rx_address[31:0];
          REG_DS_RX_ADDR_HI: s_axi_rdata <= ds_rx_address[63:32];
          REG_DS_RX_LENGTH: s_axi_rdata <= ds_rx_length_bytes;
          REG_US_RX_ADDR_LO: s_axi_rdata <= us_rx_address[31:0];
          REG_US_RX_ADDR_HI: s_axi_rdata <= us_rx_address[63:32];
          REG_US_RX_LENGTH: s_axi_rdata <= us_rx_length_bytes;
          REG_DS_FRAME_BYTES: s_axi_rdata <= ds_frame_bytes;
          REG_PSYNC_LO: s_axi_rdata <= psync[31:0];
          REG_PSYNC_HI: s_axi_rdata <= psync[63:32];
          REG_OC_PIT_TOL: s_axi_rdata <= {15'd0, oc_tol, oc_pit};
          REG_OC_PON_ID: s_axi_rdata <= oc_pon_id;
          REG_GRANT_TEQD: s_axi_rdata <= {teqd_cycles, default_grant_size};
          12'h080, 12'h090, 12'h0a0, 12'h0b0: s_axi_rdata <= delimiter[s_axi_araddr[5:4]][31:0];
          12'h084, 12'h094, 12'h0a4, 12'h0b4: s_axi_rdata <= delimiter[s_axi_araddr[5:4]][63:32];
          12'h088, 12'h098, 12'h0a8, 12'h0b8:
            s_axi_rdata <= {23'd0, profile_fec[s_axi_araddr[5:4]], 4'd0,
                            delimiter_length[s_axi_araddr[5:4]]};
          REG_DS_SFC_LO: s_axi_rdata <= ds_sfc[31:0];
          REG_DS_SFC_HI: s_axi_rdata <= {13'd0, ds_sfc[50:32]};
          REG_DS_CAPTURE_CNT: s_axi_rdata <= ds_capture_count;
          REG_US_CAPTURE_CNT: s_axi_rdata <= us_capture_count;
          default: begin s_axi_rdata <= 32'd0; s_axi_rresp <= 2'b10; end
        endcase
      end
      if (s_axi_rvalid && s_axi_rready) s_axi_rvalid <= 1'b0;
    end
  end

  always @* irq = |(irq_enable & irq_status);
endmodule
