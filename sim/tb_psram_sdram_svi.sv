`timescale 1ns/1ps

// tb_psram_sdram_svi -- SVI psram_sdram_svi + two APS6404L behavioural models.
//
// Exercises the 8-bit SDRAM-compatible host port with the SVI map: CAS tape
// data in PSRAM1 and megaROM cartridge pages in PSRAM2.  Byte lanes, loader
// style back-to-back writes and the real svi_sdram_arb read handshake are
// covered.  Calibration runs through the DPS phase-step handshake.
//
// Build/run (from SVI328_MiSTer_ch96):
//   sim/tb_psram_sdram_svi.sh

`ifndef T_NS
  `define T_NS 7.7601423198       // 128.863616 MHz
`endif
`ifndef T_REF_NS
  `define T_REF_NS 23.2804267786  // 42.954539 MHz
`endif
`ifndef PHI0_NS
  `define PHI0_NS 1.16
`endif
`ifndef STEP_NS
  `define STEP_NS 0.1940035580    // VCO/8 for 644.318080 MHz VCO
`endif
`ifndef DSKEW_NS
  `define DSKEW_NS 0.3
`endif
`ifndef DFWD_NS
  `define DFWD_NS 0.4
`endif
`ifndef DBACK_NS
  `define DBACK_NS 0.4
`endif

module pll_dps_model #(
    parameter real  PHI0 = `PHI0_NS,
    parameter real  STEP = `STEP_NS,
    parameter [4:0] CNT  = 5'd2
) (
    input  wire       clk,
    input  wire       scanclk,
    input  wire       phase_en,
    input  wire       updn,
    input  wire [4:0] cntsel,
    output reg        phase_done,
    output wire       clk_cap
);
    real phi;
    reg cap_r;
    initial begin phi = PHI0; phase_done = 1'b1; cap_r = 1'b0; end
    always @(clk) cap_r <= #(phi) clk;
    assign clk_cap = cap_r;

    always @(posedge phase_en) begin
        @(posedge scanclk);
        phase_done = 1'b0;
        if (cntsel == CNT) phi = phi + (updn ? STEP : -STEP);
        #25.0;
        phase_done = 1'b1;
    end
endmodule

module ps_pads #(
    parameter real      DSKEW = `DSKEW_NS,
    parameter real      TACLK = 3.5,
    parameter integer   DEPTH = 1 << 23
) (
    input  wire       sclk_f,
    input  wire       ce_n_f,
    input  wire [3:0] sio_out_f,
    input  wire [3:0] sio_oe_f,
    output wire [3:0] sio_in_b
);
    reg        sclk_d  = 1'b0;
    reg        ce_d    = 1'b1;
    reg [3:0]  sio_fwd = 4'bzzzz;
    tri  [3:0] sio_dev;
    reg [3:0]  sio_back = 4'h0;

    always @(sclk_f)                sclk_d  <= #(`DFWD_NS) sclk_f;
    always @(ce_n_f)                ce_d    <= #(`DFWD_NS + DSKEW) ce_n_f;
    always @(sio_out_f or sio_oe_f) sio_fwd <= #(`DFWD_NS + DSKEW) ((sio_oe_f != 4'h0) ? sio_out_f : 4'bzzzz);
    assign sio_dev = sio_fwd;
    always @(sio_dev)               sio_back <= #(`DBACK_NS) sio_dev;
    assign sio_in_b = sio_back;

    aps6404l_model #(
        .DEPTH(DEPTH), .TACLK_NS(TACLK), .TOH_NS(0.0), .WAIT_EB(5)
    ) u_mem (.sclk(sclk_d), .ce_n(ce_d), .sio(sio_dev));
endmodule

module tb_psram_sdram_svi;
    reg clk     = 1'b0;
    reg clk_ref = 1'b0;
    reg clk_50  = 1'b0;
    always #(`T_NS/2)     clk     = ~clk;
    always #(`T_REF_NS/2) clk_ref = ~clk_ref;
    always #10.0          clk_50  = ~clk_50;

    wire clk_cap;
    reg  init = 1'b1;

    // Direct host port (used by the simple byte tasks).
    reg  [24:0] addr_r = 25'd0;
    reg  [7:0]  din_r  = 8'd0;
    reg         rd_r   = 1'b0;
    reg         we_r   = 1'b0;

    // svi_sdram_arb host port (used by the arbitration tasks).
    reg         host_sel = 1'b0;
    reg         cas_rd = 1'b0;
    reg  [24:0] cas_addr = 25'd0;
    wire [7:0]  cas_data;
    wire        cas_ready;
    reg         mr_req = 1'b0;
    reg  [24:0] mr_addr = 25'd0;
    wire        mr_ack;
    wire [7:0]  mr_data;
    wire        arb_rd;
    wire [24:0] arb_addr;

    wire [7:0]  dout;
    wire        ready;

    wire pll_pen, pll_upd, pll_phdone;
    wire [4:0] pll_cntsel;
    wire cal_done, cal_fail, cal_busy;
    wire [63:0] cal_status;
    wire cal_ready;

    wire p1_sclk, p1_ce_n;
    wire [3:0] p1_sio_out, p1_sio_oe, p1_sio_in;
    wire p2_sclk, p2_ce_n;
    wire [3:0] p2_sio_out, p2_sio_oe, p2_sio_in;

    integer errors = 0;

`ifdef VCD
    initial begin
        $dumpfile("sim/vcd/tb_psram_sdram_svi.vcd");
        $dumpvars(0, tb_psram_sdram_svi);
    end
`endif

    pll_dps_model #(
        .PHI0(`PHI0_NS), .STEP(`STEP_NS), .CNT(5'd2)
    ) u_pll (
        .clk(clk), .scanclk(clk_50),
        .phase_en(pll_pen), .updn(pll_upd), .cntsel(pll_cntsel),
        .phase_done(pll_phdone), .clk_cap(clk_cap)
    );

    psram_sdram_svi #(
        .S(20),
        .PWRUP_CYCLES(2000),
        .RST_CYCLES(400),
        .MID_CYCLES(20),
        .CAL_WORDS(4),
        .CAL_PASSES(1)
    ) dut (
        .init(init),
        .clk(clk),
        .clk_ref(clk_ref),
        .clk_cap(clk_cap),
        .scanclk(clk_50),

        .pll_phase_done(pll_phdone),
        .pll_phase_en(pll_pen),
        .pll_updn(pll_upd),
        .pll_cntsel(pll_cntsel),

        .cal_done(cal_done),
        .cal_fail(cal_fail),
        .cal_busy(cal_busy),
        .cal_status(cal_status),
        .cal_ready(cal_ready),

        .PSRAM_SCLK(p1_sclk),
        .PSRAM_CE_N(p1_ce_n),
        .PSRAM_SIO_OUT(p1_sio_out),
        .PSRAM_SIO_OE(p1_sio_oe),
        .PSRAM_SIO_IN(p1_sio_in),

        .PSRAM2_SCLK(p2_sclk),
        .PSRAM2_CE_N(p2_ce_n),
        .PSRAM2_SIO_OUT(p2_sio_out),
        .PSRAM2_SIO_OE(p2_sio_oe),
        .PSRAM2_SIO_IN(p2_sio_in),

        .addr(host_sel ? arb_addr : addr_r),
        .din(din_r),
        .dout(dout),
        .we(host_sel ? 1'b0 : we_r),
        .rd(host_sel ? arb_rd : rd_r),
        .ready(ready)
    );

    svi_sdram_arb u_arb (
        .clk(clk_ref),
        .hold(1'b0),
        .cas_rd(cas_rd),
        .cas_addr(cas_addr),
        .cas_data(cas_data),
        .cas_ready(cas_ready),
        .mr_req(mr_req),
        .mr_addr(mr_addr),
        .mr_ack(mr_ack),
        .mr_data(mr_data),
        .rd(arb_rd),
        .addr(arb_addr),
        .dout(dout),
        .ready(ready)
    );

    ps_pads u_pads1 (
        .sclk_f(p1_sclk), .ce_n_f(p1_ce_n),
        .sio_out_f(p1_sio_out), .sio_oe_f(p1_sio_oe), .sio_in_b(p1_sio_in)
    );
    ps_pads u_pads2 (
        .sclk_f(p2_sclk), .ce_n_f(p2_ce_n),
        .sio_out_f(p2_sio_out), .sio_oe_f(p2_sio_oe), .sio_in_b(p2_sio_in)
    );

    task automatic do_byte(
        input  logic         we_i,
        input  logic [24:0]  addr_i,
        input  logic [7:0]   din_i,
        output logic [7:0]   dout_o
    );
        integer timeout;
        begin
            host_sel = 1'b0;
            timeout = 0;
            @(negedge clk_ref);
            while (!ready && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            if (!ready) begin
                $display("FAIL: ready not high before request at %0t", $time);
                errors = errors + 1;
            end

            addr_r = addr_i;
            din_r  = din_i;
            rd_r   = 1'b0;
            we_r   = 1'b0;

            @(negedge clk_ref);
            if (we_i) we_r = 1'b1;
            else      rd_r = 1'b1;

            @(posedge clk_ref);
            @(negedge clk_ref);
            rd_r = 1'b0;
            we_r = 1'b0;

            timeout = 0;
            while (ready && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            while (!ready && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            if (!ready) begin
                $display("FAIL: timeout waiting for ready at %0t", $time);
                errors = errors + 1;
                dout_o = 8'hxx;
            end else begin
                dout_o = dout;
            end
        end
    endtask

    task automatic check_byte(
        input  logic [7:0]  tag_i,
        input  logic [24:0] addr_i,
        input  logic [7:0]  expected_i
    );
        logic [7:0] got;
        begin
            do_byte(1'b0, addr_i, 8'd0, got);
            if (got !== expected_i) begin
                $display("FAIL %0d addr=%h expected=%h got=%h", tag_i, addr_i, expected_i, got);
                errors = errors + 1;
            end else begin
                $display("PASS %0d addr=%h data=%h", tag_i, addr_i, got);
            end
        end
    endtask

    // Drive the real svi_sdram_arb tape-read handshake.
    task automatic do_cas_read(
        input  logic [24:0] addr_i,
        output logic [7:0]  data_o
    );
        integer timeout;
        begin
            host_sel = 1'b1;
            timeout = 0;
            @(negedge clk_ref);
            while (!cas_ready && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            cas_addr = addr_i;
            cas_rd   = 1'b0;
            @(negedge clk_ref);
            cas_rd   = 1'b1;
            @(negedge clk_ref);
            cas_rd   = 1'b0;

            timeout = 0;
            while (cas_ready && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            while (!cas_ready && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            if (!cas_ready) begin
                $display("FAIL: CAS arbiter timeout at %0t", $time);
                errors = errors + 1;
                data_o = 8'hxx;
            end else begin
                data_o = cas_data;
            end
        end
    endtask

    // Drive the real svi_sdram_arb megaROM-prefetch handshake.
    task automatic do_mega_read(
        input  logic [24:0] addr_i,
        output logic [7:0]  data_o
    );
        integer timeout;
        begin
            host_sel = 1'b1;
            timeout = 0;
            @(negedge clk_ref);
            while (!ready && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            mr_addr = addr_i;
            mr_req  = 1'b0;
            @(negedge clk_ref);
            mr_req  = 1'b1;
            timeout = 0;
            while (!mr_ack && timeout < 200000) begin
                @(negedge clk_ref);
                timeout = timeout + 1;
            end
            if (!mr_ack) begin
                $display("FAIL: megaROM arbiter timeout at %0t", $time);
                errors = errors + 1;
                data_o = 8'hxx;
            end else begin
                data_o = mr_data;
            end
            @(negedge clk_ref);
            mr_req = 1'b0;
        end
    endtask

    initial begin : main
        logic [7:0] got;
        integer timeout;

        repeat (40) @(negedge clk_ref);
        if (dut.ready !== 1'b0) begin
            $display("FAIL: host ready asserted while init is held");
            errors = errors + 1;
        end
        init = 1'b0;

        // A loader write attempted during calibration must be ignored.  The
        // core holds ioctl_wait from !cal_ready for exactly this reason.
        addr_r = 25'h000300;
        din_r  = 8'h99;
        rd_r   = 1'b0;
        we_r   = 1'b0;
        @(negedge clk_ref);
        we_r = 1'b1;
        if (dut.ready !== 1'b0) begin
            $display("FAIL: host ready asserted before cal_ready");
            errors = errors + 1;
        end
        @(negedge clk_ref);
        we_r = 1'b0;

        timeout = 0;
        while (!cal_ready && timeout < 400000) begin
            @(posedge clk_ref);
            timeout = timeout + 1;
        end
        if (!cal_ready) begin
            $display("FAIL: calibration did not complete");
            errors = errors + 1;
        end else begin
            $display("calibration done: fail=%b busy=%b status=%h", cal_fail, cal_busy, cal_status);
        end
        if (cal_fail) begin
            $display("FAIL: calibration reported failure");
            errors = errors + 1;
        end

        // The pre-calibration write must not have landed.
        check_byte(8'd12, 25'h000300, 8'h00);

        // PSRAM1: even/odd byte lanes stay independent.
        do_byte(1'b1, 25'h000100, 8'ha5, got);
        do_byte(1'b1, 25'h000101, 8'h5a, got);
        check_byte(8'd1, 25'h000100, 8'ha5);
        check_byte(8'd2, 25'h000101, 8'h5a);

        // PSRAM1 tape region and a back-to-back loader-style pair.
        do_byte(1'b1, 25'h004000, 8'hc3, got);
        do_byte(1'b1, 25'h004001, 8'h3c, got);
        check_byte(8'd3, 25'h004000, 8'hc3);
        check_byte(8'd4, 25'h004001, 8'h3c);

        // PSRAM2 megaROM window: first page, a later page and the last page.
        do_byte(1'b1, 25'h1000000, 8'h33, got);
        do_byte(1'b1, 25'h1000001, 8'h44, got);
        do_byte(1'b1, 25'h1004000, 8'h55, got);
        do_byte(1'b1, 25'h10fffc, 8'h66, got);
        do_byte(1'b1, 25'h10fffd, 8'h77, got);
        check_byte(8'd5, 25'h1000000, 8'h33);
        check_byte(8'd6, 25'h1000001, 8'h44);
        check_byte(8'd7, 25'h1004000, 8'h55);
        check_byte(8'd8, 25'h10fffc, 8'h66);
        check_byte(8'd9, 25'h10fffd, 8'h77);

        // Prove the two chips do not alias at the same low physical address.
        check_byte(8'd10, 25'h000100, 8'ha5);
        check_byte(8'd11, 25'h1000000, 8'h33);

        // Now exercise the core's real arbiter against the same bridge.
        do_cas_read(25'h004000, got);
        if (got !== 8'hc3) begin
            $display("FAIL CAS arbiter expected=%h got=%h", 8'hc3, got);
            errors = errors + 1;
        end else begin
            $display("PASS CAS arbiter data=%h", got);
        end

        do_mega_read(25'h1004000, got);
        if (got !== 8'h55) begin
            $display("FAIL megaROM arbiter expected=%h got=%h", 8'h55, got);
            errors = errors + 1;
        end else begin
            $display("PASS megaROM arbiter data=%h", got);
        end

        repeat (20) @(posedge clk_ref);
        $display("RESULT: %0d errors", errors);
        $finish;
    end
endmodule
