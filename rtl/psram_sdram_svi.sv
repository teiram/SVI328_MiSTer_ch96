`timescale 1ns/1ps

// psram_sdram_svi -- SVI-328 SDRAM-compatible front end for two APS6404L
// QPI PSRAMs.
//
// The SVI core uses the legacy 16-bit SDRAM port only for storage behind
// svi_sdram_arb: the CAS tape image in the low 8 MiB and megaROM cartridge
// images at host address 0x1000000.  The host port is 8-bit (addr[0] selects
// the byte lane, wtbt is tied off by the core).  This bridge keeps that port
// in clk_ref (clk_sys) and moves all real PSRAM traffic into clk_ram/SCLK.
// A single outstanding host request is latched on the rd/we rising edge and
// handed to the PSRAM scheduler through conservative toggle synchronisers.
//
// Compact map (two 8 MiB chips):
//   0x000000..0x7fffff   -> PSRAM1 0x000000..0x7fffff (CAS tape image)
//   0x1000000..0x10fffff -> PSRAM2 0x080000..0x17ffff (up to 1 MiB megaROM)
//   other upper ranges   -> aliased into PSRAM1 low space
//
// Calibration uses 0x200000.  On chip 2 this is above the cartridge window;
// on chip 1 it is inside the tape range but calibration runs before any CAS
// download, so later loader writes overwrite it.  While cal_busy is high the
// calibrator owns both PSRAM host ports and the core is held in reset.

module psram_sdram_svi #(
    parameter integer S            = 20,
    parameter [22:0]  CAL_BASE     = 23'h200000,
    parameter [4:0]   DPS_CNTL     = 5'd2,
    parameter integer DPS_DIRUP    = 1,
    parameter integer OP_TMO       = 16384,
    parameter integer PWRUP_CYCLES = 30000,
    parameter integer RST_CYCLES   = 4000,
    parameter integer MID_CYCLES   = 100,
    parameter integer CAL_WORDS    = 16,
    parameter integer CAL_PASSES   = 4
) (
    // ---- physical PSRAM pads, chip 1 ----
    output              PSRAM_SCLK,
    output              PSRAM_CE_N,
    output        [3:0] PSRAM_SIO_OUT,
    output        [3:0] PSRAM_SIO_OE,
    input         [3:0] PSRAM_SIO_IN,

    // ---- physical PSRAM pads, chip 2 ----
    output              PSRAM2_SCLK,
    output              PSRAM2_CE_N,
    output        [3:0] PSRAM2_SIO_OUT,
    output        [3:0] PSRAM2_SIO_OE,
    input         [3:0] PSRAM2_SIO_IN,

    // ---- clocks / calibration plumbing ----
    input               init,            // held while either PLL is unlocked
    input               clk,             // clk_ram: fabric clock and SCLK pad
    input               clk_ref,         // clk_sys: host side of this bridge
    input               clk_cap,         // phase-shifted capture clock
    input               scanclk,         // PLL reference for DPS
    input               pll_phase_done,
    output              pll_phase_en,
    output              pll_updn,
    output        [4:0] pll_cntsel,
    output              cal_done,
    output              cal_fail,
    output              cal_busy,
    output       [63:0] cal_status,
    output              cal_ready,

    // ---- core-facing SDRAM-compatible port (clk_ref domain) ----
    input         [24:0] addr,
    input         [7:0]  din,
    output        [7:0]  dout,
    input                we,
    input                rd,
    output reg           ready
);

    assign PSRAM_SCLK  = clk;
    assign PSRAM2_SCLK = clk;

    wire rst_n = ~init;

    // ======================================================================
    // PSRAM controllers + shared calibration
    // ======================================================================
    wire        p1_ready, p2_ready;
    wire [15:0] p1_dout, p2_dout;
    reg  [22:0] p1_addr, p2_addr;
    reg  [1:0]  p1_wtbt, p2_wtbt;
    reg  [15:0] p1_din, p2_din;
    reg         p1_rd, p1_we, p2_rd, p2_we;

    wire [22:0] cal_addr;
    wire [1:0]  cal_wtbt;
    wire [15:0] cal_din;
    wire        cal_rd1, cal_we1, cal_rd2, cal_we2;
    wire [2:0]  cal_c;

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES  (RST_CYCLES),
        .MID_CYCLES  (MID_CYCLES),
        .LEAN        (1)
    ) psram1 (
        .clk    (clk),
        .reset  (init),
        .init   (init),
        .ce_n   (PSRAM_CE_N),
        .sio_out(PSRAM_SIO_OUT),
        .sio_oe (PSRAM_SIO_OE),
        .sio_in (PSRAM_SIO_IN),
        .clk_cap(clk_cap),
        .cap_sel(cal_c),
        .ready  (p1_ready),
        .addr   (cal_busy ? cal_addr : p1_addr),
        .wtbt   (cal_busy ? cal_wtbt : p1_wtbt),
        .rd     (cal_busy ? cal_rd1  : p1_rd),
        .we     (cal_busy ? cal_we1  : p1_we),
        .din    (cal_busy ? cal_din  : p1_din),
        .dout   (p1_dout)
    );

    psram #(
        .PWRUP_CYCLES(PWRUP_CYCLES),
        .RST_CYCLES  (RST_CYCLES),
        .MID_CYCLES  (MID_CYCLES),
        .LEAN        (1)
    ) psram2 (
        .clk    (clk),
        .reset  (init),
        .init   (init),
        .ce_n   (PSRAM2_CE_N),
        .sio_out(PSRAM2_SIO_OUT),
        .sio_oe (PSRAM2_SIO_OE),
        .sio_in (PSRAM2_SIO_IN),
        .clk_cap(clk_cap),
        .cap_sel(cal_c),
        .ready  (p2_ready),
        .addr   (cal_busy ? cal_addr : p2_addr),
        .wtbt   (cal_busy ? cal_wtbt : p2_wtbt),
        .rd     (cal_busy ? cal_rd2  : p2_rd),
        .we     (cal_busy ? cal_we2  : p2_we),
        .din    (cal_busy ? cal_din  : p2_din),
        .dout   (p2_dout)
    );

    reg clk_det = 1'b0;
    always @(posedge clk_cap) clk_det <= clk;

    wire dps_phase_en, dps_updn;
    wire dps_req_tgl, dps_req_up, dps_done_tgl, dps_err;

    psram_cal3 #(
        .CHIPS     (2),
        .BASE_ADDR (CAL_BASE),
        .N_WORDS   (CAL_WORDS),
        .PASSES    (CAL_PASSES),
        .S         (S),
        .DEF_C     (3'd3)
    ) cal (
        .clk        (clk),
        .rst_n      (rst_n),
        .recal      (1'b0),
        .ready1     (p1_ready),
        .dout1      (p1_dout),
        .rd1        (cal_rd1),
        .we1        (cal_we1),
        .ready2     (p2_ready),
        .dout2      (p2_dout),
        .rd2        (cal_rd2),
        .we2        (cal_we2),
        .addr       (cal_addr),
        .wtbt       (cal_wtbt),
        .din        (cal_din),
        .cap_c      (cal_c),
        .dps_req_tgl(dps_req_tgl),
        .dps_req_up (dps_req_up),
        .dps_done_tgl(dps_done_tgl),
        .dps_err    (dps_err),
        .clk_det    (clk_det),
        .busy       (cal_busy),
        .done       (cal_done),
        .fail       (cal_fail),
        .status     (cal_status)
    );

    psram_dps #(
        .CNTSEL (DPS_CNTL),
        .DIR_UP (DPS_DIRUP)
    ) dps (
        .scanclk    (scanclk),
        .rst_n      (rst_n),
        .req_tgl    (dps_req_tgl),
        .req_up     (dps_req_up),
        .done_tgl   (dps_done_tgl),
        .err        (dps_err),
        .phase_en   (dps_phase_en),
        .updn       (dps_updn),
        .cntsel     (pll_cntsel),
        .phase_done (pll_phase_done)
    );

    assign pll_phase_en = dps_phase_en;
    assign pll_updn     = dps_updn;

    // ======================================================================
    // clk_ref domain: latch one host request, publish one byte result
    // ======================================================================
    reg cd0 = 1'b0, cd1 = 1'b0;
    always @(posedge clk_ref) begin
        if (init) begin
            cd0 <= 1'b0;
            cd1 <= 1'b0;
        end else begin
            cd0 <= cal_done;
            cd1 <= cd0;
        end
    end
    assign cal_ready = cd1;

    reg old_rd = 1'b0, old_we = 1'b0;
    reg host_active = 1'b0;
    reg req_tgl = 1'b0;

    reg [2:0] rs = 3'd0;
    reg       res_seen = 1'b0;
    reg [7:0] res_data = 8'd0;

    // Request payload is level-held until the response handshake completes.
    reg        h_we_sync = 1'b0;
    reg [24:0] h_addr_sync = 25'd0;
    reg [7:0]  h_din_sync = 8'd0;

    wire res_pending = (rs[1] != res_seen);
    wire start = ready && cal_ready && !host_active && !res_pending &&
                 ((rd && !old_rd) || (we && !old_we));

    assign dout = res_data;

    always @(posedge clk_ref) begin
        old_rd <= rd;
        old_we <= we;

        if (init || !cal_ready) begin
            ready       <= 1'b0;
            host_active <= 1'b0;
            req_tgl     <= 1'b0;
            rs          <= 3'd0;
            res_seen    <= 1'b0;
            res_data    <= 8'd0;
            h_we_sync   <= 1'b0;
            h_addr_sync <= 25'd0;
            h_din_sync  <= 8'd0;
        end else begin
            rs <= {rs[1:0], res_tgl};

            if (!host_active && !res_pending) ready <= 1'b1;

            if (start) begin
                // Writes win if both strobes are asserted, like sdram.sv.
                h_we_sync   <= we;
                h_addr_sync <= addr;
                h_din_sync  <= din;
                req_tgl     <= ~req_tgl;
                host_active <= 1'b1;
                ready       <= 1'b0;
            end

            if (res_pending) begin
                res_data    <= res_data_svi;
                res_seen    <= rs[1];
                host_active <= 1'b0;
                ready       <= 1'b1;
            end
        end
    end

    // ======================================================================
    // clk domain: one-at-a-time PSRAM scheduler
    // ======================================================================
    function automatic [23:0] remap_addr(input logic [24:0] a);
        reg        chip;
        reg [22:0] phys;
        begin
            if (a[24]) begin
                // 0x1000000..0x10fffff -> PSRAM2 0x080000..0x17ffff.
                // Higher host aliases wrap inside the same 1 MiB cartridge
                // window; svi_megarom never generates addresses above it.
                chip = 1'b1;
                phys = 23'h080000 + {a[19:1], 1'b0};
            end else begin
                // CAS/tape addresses map into PSRAM1.  Any host address above
                // the 8 MiB device size aliases into the low 8 MiB; loader and
                // tape player only use the mapped region in practice.
                chip = 1'b0;
                phys = {a[22:1], 1'b0};
            end
            remap_addr = {chip, phys};
        end
    endfunction

    reg [2:0] rq = 3'd0;
    reg       req_seen = 1'b0;

    reg        op_valid = 1'b0;
    reg        op_we = 1'b0;
    reg        op_chip = 1'b0;
    reg        op_lane = 1'b0;
    reg  [1:0] op_wtbt = 2'b00;
    reg [22:0] op_addr = 23'd0;
    reg [15:0] op_din = 16'd0;

    reg  [7:0] res_data_svi = 8'd0;
    reg        res_tgl = 1'b0;
    reg [15:0] etmo = 16'd0;

    localparam [2:0] E_IDLE = 3'd0, E_RDY = 3'd1, E_LOW = 3'd2,
                     E_HIGH = 3'd3, E_FIN = 3'd4;
    reg [2:0] est = E_IDLE;

    wire host_req_svi = (rq[2] != req_seen);
    wire op_ready = op_chip ? p2_ready : p1_ready;
    wire [15:0] op_dout = op_chip ? p2_dout : p1_dout;

    wire [23:0] remapped = remap_addr(h_addr_sync);
    wire        remap_chip = remapped[23];
    wire [22:0] remap_phys = remapped[22:0];

    always @(posedge clk) begin
        if (init || cal_busy) begin
            rq         <= 3'd0;
            req_seen   <= 1'b0;
            est        <= E_IDLE;
            op_valid   <= 1'b0;
            op_we      <= 1'b0;
            op_chip    <= 1'b0;
            op_lane    <= 1'b0;
            op_wtbt    <= 2'b00;
            op_addr    <= 23'd0;
            op_din     <= 16'd0;
            res_data_svi<= 8'd0;
            res_tgl    <= 1'b0;
            etmo       <= 16'd0;
            p1_rd      <= 1'b0;
            p1_we      <= 1'b0;
            p2_rd      <= 1'b0;
            p2_we      <= 1'b0;
            p1_addr    <= 23'd0;
            p2_addr    <= 23'd0;
            p1_wtbt    <= 2'b00;
            p2_wtbt    <= 2'b00;
            p1_din     <= 16'd0;
            p2_din     <= 16'd0;
        end else begin
            rq <= {rq[1:0], req_tgl};

            p1_rd <= 1'b0;
            p1_we <= 1'b0;
            p2_rd <= 1'b0;
            p2_we <= 1'b0;

            case (est)
                E_IDLE: if (host_req_svi) begin
                    req_seen <= rq[2];

                    op_valid <= 1'b1;
                    op_we    <= h_we_sync;
                    op_chip  <= remap_chip;
                    op_lane  <= h_addr_sync[0];
                    op_addr  <= remap_phys;
                    op_din   <= {h_din_sync, h_din_sync};
                    // Reads fetch a full 16-bit word; writes hit one lane.
                    op_wtbt  <= h_we_sync ? (h_addr_sync[0] ? 2'b10 : 2'b00) : 2'b11;
                    etmo     <= 16'd0;
                    est      <= E_RDY;
                end

                E_RDY: if (op_ready) begin
                    if (op_chip) begin
                        p2_addr <= op_addr;
                        p2_wtbt <= op_wtbt;
                        p2_din  <= op_din;
                        p2_rd   <= ~op_we;
                        p2_we   <= op_we;
                    end else begin
                        p1_addr <= op_addr;
                        p1_wtbt <= op_wtbt;
                        p1_din  <= op_din;
                        p1_rd   <= ~op_we;
                        p1_we   <= op_we;
                    end
                    etmo <= 16'd0;
                    est  <= E_LOW;
                end else if (etmo >= OP_TMO) begin
                    res_data_svi <= 8'hff;
                    est <= E_FIN;
                end else etmo <= etmo + 16'd1;

                E_LOW: if (!op_ready) begin
                    etmo <= 16'd0;
                    est  <= E_HIGH;
                end else if (etmo >= OP_TMO) begin
                    res_data_svi <= 8'hff;
                    est <= E_FIN;
                end else etmo <= etmo + 16'd1;

                E_HIGH: if (op_ready) begin
                    res_data_svi <= op_lane ? op_dout[15:8] : op_dout[7:0];
                    est <= E_FIN;
                end else if (etmo >= OP_TMO) begin
                    res_data_svi <= 8'hff;
                    est <= E_FIN;
                end else etmo <= etmo + 16'd1;

                E_FIN: begin
                    res_tgl  <= ~res_tgl;
                    op_valid <= 1'b0;
                    etmo     <= 16'd0;
                    est      <= E_IDLE;
                end

                default: est <= E_IDLE;
            endcase
        end
    end

endmodule
