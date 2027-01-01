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
    reg [11:0] cfg_stream; // 4 x 3-bit: 0=Host, 1..4=Tile 0..3 RX FIFO

    wire [7:0] tile_in_raw;
    reg  [7:0] tile_in_sync1;
    reg  [7:0] tile_in_sync2;

    wire [7:0]  tile_out;
    wire [7:0]  tile_oe;
    wire [3:0]  irq_status;
    wire [31:0] tile_rdata;

    // 2-FF input synchronizers on all 8 protocol inputs
    always @(posedge clk) begin
        if (!rst_n) begin
            tile_in_sync1 <= 8'h00;
            tile_in_sync2 <= 8'h00;
        end else begin
            tile_in_sync1 <= tile_in_raw;
            tile_in_sync2 <= tile_in_sync1;
        end
    end

    // -------------------------------------------------------------------------
    // 3. Tile-to-Tile Stream Crossbar (Zero-CPU Hardware Bridging)
    // -------------------------------------------------------------------------
    wire [31:0] strm_rx_data;
    wire [3:0]  strm_rx_valid;
    wire [3:0]  strm_rx_ready;
    wire [31:0] strm_tx_data;
    wire [3:0]  strm_tx_valid;
    wire [3:0]  strm_tx_ready;

    wire [2:0] strm_cfg0 = cfg_stream[2:0];
    wire [2:0] strm_cfg1 = cfg_stream[5:3];
    wire [2:0] strm_cfg2 = cfg_stream[8:6];
    wire [2:0] strm_cfg3 = cfg_stream[11:9];

    genvar d;
    generate
        for (d = 0; d < 4; d = d + 1) begin : gen_strm_mux
            wire [2:0] sel = cfg_stream[d*3 +: 3];
            reg  [7:0] mux_data;
            reg        mux_valid;

            always @(*) begin
                case (sel)
                    3'd1: begin 
                        mux_data = strm_rx_data[7:0];   
                        mux_valid = strm_rx_valid[0]; 
                    end
                    3'd2: begin 
                        mux_data = strm_rx_data[15:8];  
                        mux_valid = strm_rx_valid[1]; 
                    end
                    3'd3: begin 
                        mux_data = strm_rx_data[23:16]; 
                        mux_valid = strm_rx_valid[2]; 
                    end
                    3'd4: begin 
                        mux_data = strm_rx_data[31:24]; 
                        mux_valid = strm_rx_valid[3]; 
                    end
                    default: begin 
                        mux_data = 8'h00;            
                        mux_valid = 1'b0;             
                    end
                endcase
            end

            assign strm_tx_data[d*8 +: 8] = mux_data;
            assign strm_tx_valid[d]       = mux_valid;
        end
    endgenerate

    assign strm_rx_ready[0] = ((strm_cfg0 == 3'd1) & strm_tx_ready[0]) |
                              ((strm_cfg1 == 3'd1) & strm_tx_ready[1]) |
                              ((strm_cfg2 == 3'd1) & strm_tx_ready[2]) |
                              ((strm_cfg3 == 3'd1) & strm_tx_ready[3]);
    assign strm_rx_ready[1] = ((strm_cfg0 == 3'd2) & strm_tx_ready[0]) |
                              ((strm_cfg1 == 3'd2) & strm_tx_ready[1]) |
                              ((strm_cfg2 == 3'd2) & strm_tx_ready[2]) |
                              ((strm_cfg3 == 3'd2) & strm_tx_ready[3]);
    assign strm_rx_ready[2] = ((strm_cfg0 == 3'd3) & strm_tx_ready[0]) |
                              ((strm_cfg1 == 3'd3) & strm_tx_ready[1]) |
                              ((strm_cfg2 == 3'd3) & strm_tx_ready[2]) |
                              ((strm_cfg3 == 3'd3) & strm_tx_ready[3]);
    assign strm_rx_ready[3] = ((strm_cfg0 == 3'd4) & strm_tx_ready[0]) |
                              ((strm_cfg1 == 3'd4) & strm_tx_ready[1]) |
                              ((strm_cfg2 == 3'd4) & strm_tx_ready[2]) |
                              ((strm_cfg3 == 3'd4) & strm_tx_ready[3]);

    // -------------------------------------------------------------------------
    // 4. Four Identical Proto-Tiles (Windows 0x30-0x3F .. 0x60-0x6F)
    // -------------------------------------------------------------------------
    wire [3:0] tile_sel;
    assign tile_sel[0] = (bus_addr[6:4] == 3'b011); // 0x30 - 0x3F
    assign tile_sel[1] = (bus_addr[6:4] == 3'b100); // 0x40 - 0x4F
    assign tile_sel[2] = (bus_addr[6:4] == 3'b101); // 0x50 - 0x5F
    assign tile_sel[3] = (bus_addr[6:4] == 3'b110); // 0x60 - 0x6F

    genvar t;
    generate
        for (t = 0; t < 4; t = t + 1) begin : gen_tiles
            proto_tile u_tile (
                .clk             (clk),
                .rst_n           (rst_n),
                .tile_en         (global_ctrl[t]),
                .tile_soft_rst   (global_ctrl[t + 4]),
                .reg_addr        (bus_addr[3:0]),
                .reg_wdata       (bus_wdata),
                .reg_we          (bus_we & tile_sel[t]),
                .reg_re          (bus_re & tile_sel[t]),
                .reg_rdata       (tile_rdata[t*8 +: 8]),
                .pin_in          (tile_in_sync2[t*2 +: 2]),
                .pin_out         (tile_out[t*2 +: 2]),
                .pin_oe          (tile_oe[t*2 +: 2]),
                .irq_out         (irq_status[t]),
                .stream_rx_data  (strm_rx_data[t*8 +: 8]),
                .stream_rx_valid (strm_rx_valid[t]),
                .stream_rx_ready (strm_rx_ready[t]),
                .stream_tx_data  (strm_tx_data[t*8 +: 8]),
                .stream_tx_valid (strm_tx_valid[t]),
                .stream_tx_ready (strm_tx_ready[t])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 5. Global & Crossbar Register Writes / Readback
    // -------------------------------------------------------------------------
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

                7'h10: cfg_uio[4:0]   <= bus_wdata[4:0];
                7'h11: cfg_uio[9:5]   <= bus_wdata[4:0];
                7'h12: cfg_uio[14:10] <= bus_wdata[4:0];
                7'h13: cfg_uio[19:15] <= bus_wdata[4:0];
                7'h14: cfg_uio[24:20] <= bus_wdata[4:0];
                7'h15: cfg_uio[29:25] <= bus_wdata[4:0];
                7'h16: cfg_uio[34:30] <= bus_wdata[4:0];
                7'h17: cfg_uio[39:35] <= bus_wdata[4:0];

                7'h18: cfg_uo[3:0]   <= bus_wdata[3:0];
                7'h19: cfg_uo[7:4]   <= bus_wdata[3:0];
                7'h1A: cfg_uo[11:8]  <= bus_wdata[3:0];
                7'h1B: cfg_uo[15:12] <= bus_wdata[3:0];
                7'h1C: cfg_uo[19:16] <= bus_wdata[3:0];
                7'h1D: cfg_uo[23:20] <= bus_wdata[3:0];

                7'h20: cfg_tile_in[7:0]   <= bus_wdata;
                7'h21: cfg_tile_in[15:8]  <= bus_wdata;
                7'h22: cfg_tile_in[23:16] <= bus_wdata;
                7'h23: cfg_tile_in[31:24] <= bus_wdata;

                7'h24: cfg_stream[2:0]  <= bus_wdata[2:0];
                7'h25: cfg_stream[5:3]  <= bus_wdata[2:0];
                7'h26: cfg_stream[8:6]  <= bus_wdata[2:0];
                7'h27: cfg_stream[11:9] <= bus_wdata[2:0];
                default: ;
            endcase
        end
    end

    always @(*) begin
        if (tile_sel[0])      bus_rdata = tile_rdata[7:0];
        else if (tile_sel[1]) bus_rdata = tile_rdata[15:8];
        else if (tile_sel[2]) bus_rdata = tile_rdata[23:16];
        else if (tile_sel[3]) bus_rdata = tile_rdata[31:24];
        else begin
            case (bus_addr)
                7'h00: bus_rdata = CHIP_ID;
                7'h01: bus_rdata = VERSION;
                7'h02: bus_rdata = global_ctrl;
                7'h03: bus_rdata = {4'h0, irq_status};
                7'h04: bus_rdata = {4'h0, irq_enable};
                7'h05: bus_rdata = scratch_reg;
                7'h06: bus_rdata = tile_in_sync2;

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
    end

    // -------------------------------------------------------------------------
    // 6. Non-Blocking Pin Crossbar & Top-Level Outputs
    // -------------------------------------------------------------------------
    wire [5:0] uo_out_tiles;

    pin_crossbar u_pin_crossbar (
        .tile_out     (tile_out),
        .tile_oe      (tile_oe),
        .tile_in      (tile_in_raw),
        .cfg_uio      (cfg_uio),
        .cfg_uo       (cfg_uo),
        .cfg_tile_in  (cfg_tile_in),
        .ui_in_tiles  (ui_in[7:3]),
        .uio_in       (uio_in),
        .uo_out_tiles (uo_out_tiles),
        .uio_out      (uio_out),
        .uio_oe       (uio_oe)
    );

    wire host_irq_n = ~(|(irq_status & irq_enable));
    assign uo_out   = {uo_out_tiles, host_irq_n, host_miso};

    wire _unused = &{ena, 1'b0};

endmodule

