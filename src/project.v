/*
 * Copyright (c) 2027 Tejas Patel
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_free95_protohub (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    localparam [7:0] CHIP_ID = 8'h46; // 'F'
    localparam [7:0] VERSION = 8'h01;

    // -------------------------------------------------------------------------
    // 1. Host SPI Controller
    // -------------------------------------------------------------------------
    wire       host_miso;
    wire [6:0] bus_addr;
    wire [7:0] bus_wdata;
    wire       bus_we;
    wire       bus_re;
    reg  [7:0] bus_rdata;

    host_spi #(
        .CHIP_ID(CHIP_ID)
    ) u_host_spi (
        .clk       (clk),
        .rst_n     (rst_n),
        .sclk_raw  (ui_in[0]),
        .mosi_raw  (ui_in[1]),
        .cs_n_raw  (ui_in[2]),
        .miso      (host_miso),
        .bus_addr  (bus_addr),
        .bus_wdata (bus_wdata),
        .bus_we    (bus_we),
        .bus_re    (bus_re),
        .bus_rdata (bus_rdata)
    );

    // -------------------------------------------------------------------------
    // 2. Global & Crossbar Registers
    // -------------------------------------------------------------------------
    reg [7:0]  global_ctrl;
    reg [3:0]  irq_enable;
    reg [7:0]  scratch_reg;
    reg [39:0] cfg_uio;
    reg [23:0] cfg_uo;
    reg [31:0] cfg_tile_in;
    reg [11:0] cfg_stream;  // 4 x 3-bit stream routing

    wire [3:0] irq_status = 4'b0000;
    wire [7:0] tile_in;

    // scratch_reg drives tile_out so crossbar can be tested
    wire [7:0] tile_out = scratch_reg;
    wire [7:0] tile_oe  = 8'hFF;

    always @(posedge clk) begin
        if (!rst_n) begin
            global_ctrl <= 8'h00;
            irq_enable  <= 4'h0;
            scratch_reg <= 8'h00;
            cfg_uio     <= 40'd0;
            cfg_uo      <= 24'd0;
            cfg_tile_in <= 32'd0;
            cfg_stream  <= 12'd0;
        end else if (bus_we) begin
            case (bus_addr)
                7'h02: global_ctrl <= bus_wdata;
                7'h04: irq_enable  <= bus_wdata[3:0];
                7'h05: scratch_reg <= bus_wdata;

                // XBAR_UIO[0..7]
                7'h10: cfg_uio[4:0]   <= bus_wdata[4:0];
                7'h11: cfg_uio[9:5]   <= bus_wdata[4:0];
                7'h12: cfg_uio[14:10] <= bus_wdata[4:0];
                7'h13: cfg_uio[19:15] <= bus_wdata[4:0];
                7'h14: cfg_uio[24:20] <= bus_wdata[4:0];
                7'h15: cfg_uio[29:25] <= bus_wdata[4:0];
                7'h16: cfg_uio[34:30] <= bus_wdata[4:0];
                7'h17: cfg_uio[39:35] <= bus_wdata[4:0];

                // XBAR_UO[0..5]
                7'h18: cfg_uo[3:0]   <= bus_wdata[3:0];
                7'h19: cfg_uo[7:4]   <= bus_wdata[3:0];
                7'h1A: cfg_uo[11:8]  <= bus_wdata[3:0];
                7'h1B: cfg_uo[15:12] <= bus_wdata[3:0];
                7'h1C: cfg_uo[19:16] <= bus_wdata[3:0];
                7'h1D: cfg_uo[23:20] <= bus_wdata[3:0];

                // XBAR_TIN[0..3]
                7'h20: cfg_tile_in[7:0]   <= bus_wdata;
                7'h21: cfg_tile_in[15:8]  <= bus_wdata;
                7'h22: cfg_tile_in[23:16] <= bus_wdata;
                7'h23: cfg_tile_in[31:24] <= bus_wdata;

                // XBAR_STREAM[0..3]
                7'h24: cfg_stream[2:0]  <= bus_wdata[2:0];
                7'h25: cfg_stream[5:3]  <= bus_wdata[2:0];
                7'h26: cfg_stream[8:6]  <= bus_wdata[2:0];
                7'h27: cfg_stream[11:9] <= bus_wdata[2:0];
                default: ;
            endcase
        end
    end

    // Combinational register readback
    always @(*) begin
        case (bus_addr)
            7'h00: bus_rdata = CHIP_ID;
            7'h01: bus_rdata = VERSION;
            7'h02: bus_rdata = global_ctrl;
            7'h03: bus_rdata = {4'h0, irq_status};
            7'h04: bus_rdata = {4'h0, irq_enable};
            7'h05: bus_rdata = scratch_reg;
            7'h06: bus_rdata = tile_in;

            7'h10: bus_rdata = {3'b000, cfg_uio[4:0]};
            7'h11: bus_rdata = {3'b000, cfg_uio[9:5]};
            7'h12: bus_rdata = {3'b000, cfg_uio[14:10]};
            7'h13: bus_rdata = {3'b000, cfg_uio[19:15]};
            7'h14: bus_rdata = {3'b000, cfg_uio[24:20]};
            7'h15: bus_rdata = {3'b000, cfg_uio[29:25]};
            7'h16: bus_rdata = {3'b000, cfg_uio[34:30]};
            7'h17: bus_rdata = {3'b000, cfg_uio[39:35]};

            7'h18: bus_rdata = {4'h0, cfg_uo[3:0]};
            7'h19: bus_rdata = {4'h0, cfg_uo[7:4]};
            7'h1A: bus_rdata = {4'h0, cfg_uo[11:8]};
            7'h1B: bus_rdata = {4'h0, cfg_uo[15:12]};
            7'h1C: bus_rdata = {4'h0, cfg_uo[19:16]};
            7'h1D: bus_rdata = {4'h0, cfg_uo[23:20]};

            7'h20: bus_rdata = cfg_tile_in[7:0];
            7'h21: bus_rdata = cfg_tile_in[15:8];
            7'h22: bus_rdata = cfg_tile_in[23:16];
            7'h23: bus_rdata = cfg_tile_in[31:24];

            7'h24: bus_rdata = {5'd0, cfg_stream[2:0]};
            7'h25: bus_rdata = {5'd0, cfg_stream[5:3]};
            7'h26: bus_rdata = {5'd0, cfg_stream[8:6]};
            7'h27: bus_rdata = {5'd0, cfg_stream[11:9]};
            default: bus_rdata = 8'h00;
        endcase
    end

    // -------------------------------------------------------------------------
    // 3. Non-Blocking Pin Crossbar
    // -------------------------------------------------------------------------
    wire [5:0] uo_out_tiles;

    pin_crossbar u_pin_crossbar (
        .tile_out     (tile_out),
        .tile_oe      (tile_oe),
        .tile_in      (tile_in),
        .cfg_uio      (cfg_uio),
        .cfg_uo       (cfg_uo),
        .cfg_tile_in  (cfg_tile_in),
        .ui_in_tiles  (ui_in[7:3]),
        .uio_in       (uio_in),
        .uo_out_tiles (uo_out_tiles),
        .uio_out      (uio_out),
        .uio_oe       (uio_oe)
    );

    // -------------------------------------------------------------------------
    // 4. Top-Level Output Assignments
    // -------------------------------------------------------------------------
    wire host_irq_n = ~(|(irq_status & irq_enable));
    assign uo_out   = {uo_out_tiles, host_irq_n, host_miso};

    wire _unused = &{ena, bus_re, global_ctrl, cfg_stream, 1'b0};

endmodule
