// 8-bit PWM. Output duty = duty/256, period 256 clocks (195 kHz at 50 MHz).
// Follow it with an RC low-pass filter. duty = 0 gives a constant 0.
module pwm_dac (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] duty,
    output reg        pwm_out
);
    reg [7:0] cnt = 8'd0;
    always @(posedge clk) begin
        if (!rst_n) begin
            cnt     <= 8'd0;
            pwm_out <= 1'b0;
        end else begin
            cnt     <= cnt + 8'd1;
            pwm_out <= (cnt < duty);
        end
    end
endmodule
