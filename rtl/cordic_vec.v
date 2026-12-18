// CORDIC in vectoring mode: from (x, y) get magnitude and angle.
//   mag = sqrt(x^2 + y^2)            (gain corrected)
//   ang = atan2(y, x) in turns, signed 32 bit: 2^32 = one full turn
// 16 iterations, one per clock. Inputs must stay below 2^30 in magnitude.
module cordic_vec (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,         // pulse while busy is low
    input  wire signed [33:0] x_in,
    input  wire signed [33:0] y_in,
    output reg                busy,
    output reg                done,          // one clock
    output reg         [33:0] mag,
    output reg  signed [31:0] ang
);
    reg signed [33:0] x, y;
    reg signed [31:0] z;
    reg [4:0]  i;
    reg [31:0] atan;
    // atan(2^-i) / (2*pi) * 2^32
    always @(*) case (i[3:0])
        4'd0:  atan = 32'd536870912;  4'd1:  atan = 32'd316933406;
        4'd2:  atan = 32'd167458907;  4'd3:  atan = 32'd85004756;
        4'd4:  atan = 32'd42667331;   4'd5:  atan = 32'd21354465;
        4'd6:  atan = 32'd10679838;   4'd7:  atan = 32'd5340245;
        4'd8:  atan = 32'd2670163;    4'd9:  atan = 32'd1335087;
        4'd10: atan = 32'd667544;     4'd11: atan = 32'd333772;
        4'd12: atan = 32'd166886;     4'd13: atan = 32'd83443;
        4'd14: atan = 32'd41722;      default: atan = 32'd20861;
    endcase

    wire signed [33:0] xs = x >>> i[3:0];
    wire signed [33:0] ys = y >>> i[3:0];
    wire [50:0] scaled = x[33:0] * 17'd39797;            // x is >= 0 at the end

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) busy <= 1'b0;
        else if (!busy) begin
            if (start) begin
                if (x_in < 0) begin                      // rotate by half a turn first
                    x <= -x_in;  y <= -y_in;  z <= 32'h8000_0000;
                end else begin
                    x <= x_in;   y <= y_in;   z <= 32'd0;
                end
                i    <= 5'd0;
                busy <= 1'b1;
            end
        end else if (i < 5'd16) begin
            if (y >= 0) begin                            // rotate clockwise
                x <= x + ys;  y <= y - xs;  z <= z + atan;
            end else begin                               // rotate counter-clockwise
                x <= x - ys;  y <= y + xs;  z <= z - atan;
            end
            i <= i + 5'd1;
        end else begin
            mag  <= scaled[49:16];
            ang  <= z;
            busy <= 1'b0;
            done <= 1'b1;
        end
    end
endmodule
