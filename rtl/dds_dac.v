// DDS sine generator with a 1-bit delta-sigma output.
//   f_out = inc * 50e6 / 2^32     (resolution 0.0116 Hz)
// The 32-bit phase accumulator is the time base the DFT uses. The sine comes
// from the quarter-wave ROM (12-bit phase). The 1-bit output needs an analog
// RC low-pass filter; its output swings 0 to 3.3 V around 1.65 V.
module dds_dac (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,            // 0 = output rests at mid-scale
    input  wire [31:0] inc,
    output reg  [31:0] phase,
    output wire        dac_out
);
    wire signed [15:0] s, c_unused;
    sincos u_sc (.clk(clk), .ph(phase[31:20]), .sin_o(s), .cos_o(c_unused));

    // offset binary, 16 bit: 32768 +- 32767 * AMP (AMP = 1: full swing)
    wire [15:0] code = en ? (16'd32768 + s) : 16'd32768;

    reg [16:0] acc;
    always @(posedge clk) begin
        if (rst) begin
            phase <= 32'd0;
            acc   <= 17'd0;
        end else begin
            if (en) phase <= phase + inc;
            acc <= {1'b0, acc[15:0]} + {1'b0, code};
        end
    end
    assign dac_out = acc[16];
endmodule
