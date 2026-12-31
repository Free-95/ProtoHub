`default_nettype none

module pin_crossbar (
    // Tile-side signals (2 outputs, 2 OEs, 2 inputs per tile x 4 tiles)
    input  wire [7:0] tile_out,
    input  wire [7:0] tile_oe,
    output reg  [7:0] tile_in,

    // Configuration registers (flattened for Verilog-2001 compatibility)
    input  wire [39:0] cfg_uio,      // 8 x 5-bit: {pin_en, open_drain, src[2:0]}
    input  wire [23:0] cfg_uo,       // 6 x 4-bit: {pin_en, src[2:0]}
    input  wire [31:0] cfg_tile_in,  // 8 x 4-bit: input pin select per tile_in

    // Physical Tiny Tapeout pins (excluding Host SPI pins)
    input  wire [4:0] ui_in_tiles,   // ui_in[7:3]
    input  wire [7:0] uio_in,
    output reg  [5:0] uo_out_tiles,  // uo_out[7:2]
    output reg  [7:0] uio_out,
    output reg  [7:0] uio_oe
);

    integer i;
    reg [2:0] src_sel;
    reg       pin_en;
    reg       open_drain;
    reg       sel_out;
    reg       sel_oe;
    reg [3:0] in_sel;

    // 1. Bidirectional pins with push-pull and open-drain modes
    always @(*) begin
        for (i = 0; i < 8; i = i + 1) begin
            src_sel    = cfg_uio[i*5 +: 3];
            open_drain = cfg_uio[i*5 + 3];
            pin_en     = cfg_uio[i*5 + 4];
            sel_out    = tile_out[src_sel];
            sel_oe     = tile_oe[src_sel];

            if (!pin_en) begin
                uio_out[i] = 1'b0;
                uio_oe[i]  = 1'b0; // Safe high-Z input
            end else if (open_drain) begin
                // Open-drain: drive 0 when active low, release (high-Z) when high
                uio_out[i] = 1'b0;
                uio_oe[i]  = sel_oe & ~sel_out;
            end else begin
                uio_out[i] = sel_out;
                uio_oe[i]  = sel_oe;
            end
        end
    end

    // 2. Dedicated output pins (uo_out[7:2])
    always @(*) begin
        for (i = 0; i < 6; i = i + 1) begin
            src_sel = cfg_uo[i*4 +: 3];
            pin_en  = cfg_uo[i*4 + 3];
            uo_out_tiles[i] = pin_en ? tile_out[src_sel] : 1'b0;
        end
    end

    // 3. Tile inputs (tile_in[7:0]) from uio_in[7:0], ui_in[7:3], or constants
    always @(*) begin
        for (i = 0; i < 8; i = i + 1) begin
            in_sel = cfg_tile_in[i*4 +: 4];
            case (in_sel)
                4'd0:  tile_in[i] = uio_in[0];
                4'd1:  tile_in[i] = uio_in[1];
                4'd2:  tile_in[i] = uio_in[2];
                4'd3:  tile_in[i] = uio_in[3];
                4'd4:  tile_in[i] = uio_in[4];
                4'd5:  tile_in[i] = uio_in[5];
                4'd6:  tile_in[i] = uio_in[6];
                4'd7:  tile_in[i] = uio_in[7];
                4'd8:  tile_in[i] = ui_in_tiles[0]; // ui_in[3]
                4'd9:  tile_in[i] = ui_in_tiles[1]; // ui_in[4]
                4'd10: tile_in[i] = ui_in_tiles[2]; // ui_in[5]
                4'd11: tile_in[i] = ui_in_tiles[3]; // ui_in[6]
                4'd12: tile_in[i] = ui_in_tiles[4]; // ui_in[7]
                4'd13: tile_in[i] = 1'b0;
                4'd14: tile_in[i] = 1'b1;
                default: tile_in[i] = 1'b0;
            endcase
        end
    end

endmodule
