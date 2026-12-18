// sin and cos of a 12-bit phase (4096 steps per turn), signed 16 bit (+-32767).
// Output is valid 3 clocks after ph changes. cos(p) = sin(p + 90 degrees).
// The table holds sin at the middle of each step, so the angle is (ph + 0.5)/4096 turns.
module sincos (
    input  wire               clk,
    input  wire        [11:0] ph,
    output reg  signed [15:0] sin_o,
    output reg  signed [15:0] cos_o
);
    wire [11:0] phc = ph + 12'd1024;
    reg  [9:0]  as, ac;
    reg         ns1, nc1, ns2, nc2;
    wire [14:0] qs, qc;
    sine_rom r_s (.clk(clk), .addr(as), .q(qs));
    sine_rom r_c (.clk(clk), .addr(ac), .q(qc));
    always @(posedge clk) begin
        // stage 1: fold into the first quadrant
        as  <= ph[10]  ? ~ph[9:0]  : ph[9:0];
        ac  <= phc[10] ? ~phc[9:0] : phc[9:0];
        ns1 <= ph[11];
        nc1 <= phc[11];
        // stage 2: ROM output arrives next clock
        ns2 <= ns1;
        nc2 <= nc1;
        // stage 3: apply sign
        sin_o <= ns2 ? -$signed({1'b0, qs}) : $signed({1'b0, qs});
        cos_o <= nc2 ? -$signed({1'b0, qc}) : $signed({1'b0, qc});
    end
endmodule
