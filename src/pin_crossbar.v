`default_nettype none

module pin_crossbar (
    // Tile-side signals (2 outputs, 2 OEs, 2 inputs per tile x 4 tiles)
    input  wire [7:0] tile_out,
    input  wire [7:0] tile_oe,
    output wire [7:0] tile_in,

    // Configuration registers (flattened for Verilog-2001 compatibility)
    input  wire [39:0] cfg_uio,      // 8 x 5-bit: {pin_en, open_drain, src[2:0]}
    input  wire [23:0] cfg_uo,       // 6 x 4-bit: {pin_en, src[2:0]}
    input  wire [31:0] cfg_tile_in,  // 8 x 4-bit: input pin select per tile_in

    // Physical Tiny Tapeout pins (excluding Host SPI pins)
    input  wire [4:0] ui_in_tiles,  // ui_in[7:3]
    input  wire [7:0] uio_in,
    output wire [5:0] uo_out_tiles, // uo_out[7:2]
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe
);

    genvar g;

    // 1. Bidirectional pins (uio[7:0]) with push-pull and open-drain modes
    generate
        for (g = 0; g < 8; g = g + 1) begin : gen_uio
            wire [2:0] src_sel    = cfg_uio[g*5 +: 3];
            wire       open_drain = cfg_uio[g*5 + 3];
            wire       pin_en     = cfg_uio[g*5 + 4];
            wire       sel_out    = tile_out[src_sel];
            wire       sel_oe     = tile_oe[src_sel];

            assign uio_out[g] = (!pin_en || open_drain) ? 1'b0 : sel_out;
            assign uio_oe[g]  = !pin_en ? 1'b0 : (open_drain ? (sel_oe & ~sel_out) : sel_oe);
        end
    endgenerate

    // 2. Dedicated output pins (uo_out[7:2])
    generate
        for (g = 0; g < 6; g = g + 1) begin : gen_uo
            wire [2:0] src_sel = cfg_uo[g*4 +: 3];
            wire       pin_en  = cfg_uo[g*4 + 3];

            assign uo_out_tiles[g] = pin_en ? tile_out[src_sel] : 1'b0;
        end
    endgenerate

    // 3. Tile inputs (tile_in[7:0]) from uio_in[7:0], ui_in[7:3], or constants
    generate
        for (g = 0; g < 8; g = g + 1) begin : gen_tin
            wire [3:0] in_sel = cfg_tile_in[g*4 +: 4];
            reg        in_val;

            always @(*) begin
                case (in_sel)
                    4'd0   : in_val = uio_in[0];
                    4'd1   : in_val = uio_in[1];
                    4'd2   : in_val = uio_in[2];
                    4'd3   : in_val = uio_in[3];
                    4'd4   : in_val = uio_in[4];
                    4'd5   : in_val = uio_in[5];
                    4'd6   : in_val = uio_in[6];
                    4'd7   : in_val = uio_in[7];
                    4'd8   : in_val = ui_in_tiles[0]; // ui_in[3]
                    4'd9   : in_val = ui_in_tiles[1]; // ui_in[4]
                    4'd10  : in_val = ui_in_tiles[2]; // ui_in[5]
                    4'd11  : in_val = ui_in_tiles[3]; // ui_in[6]
                    4'd12  : in_val = ui_in_tiles[4]; // ui_in[7]
                    4'd13  : in_val = 1'b0;
                    4'd14  : in_val = 1'b1;
                    default: in_val = 1'b0;
                endcase
            end

            assign tile_in[g] = in_val;
        end
    endgenerate

endmodule

