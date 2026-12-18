// Serial restoring divider: quot = num / den, one result bit per clock.
// W+1 clocks from start to done. Division by zero gives all ones.
module udiv #(
    parameter integer W = 48
) (
    input  wire         clk,
    input  wire         rst,
    input  wire         start,          // pulse while busy is low
    input  wire [W-1:0] num,
    input  wire [W-1:0] den,
    output reg          busy,
    output reg          done,           // one clock, quot is valid
    output reg  [W-1:0] quot
);
    reg [W-1:0] n, d;
    reg [W-1:0] rem;
    reg [7:0]   cnt;
    reg [W:0]   t;

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
        end else if (!busy) begin
            if (start) begin
                n    <= num;
                d    <= den;
                rem  <= {W{1'b0}};
                quot <= {W{1'b0}};
                cnt  <= W[7:0];
                busy <= 1'b1;
            end
        end else begin
            t = {rem, n[W-1]};              // shift the next numerator bit in
            n <= {n[W-2:0], 1'b0};
            if (t >= {1'b0, d}) begin
                rem  <= t - {1'b0, d};
                quot <= {quot[W-2:0], 1'b1};
            end else begin
                rem  <= t[W-1:0];
                quot <= {quot[W-2:0], 1'b0};
            end
            cnt <= cnt - 8'd1;
            if (cnt == 8'd1) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end
endmodule
