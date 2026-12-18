// Integer square root: root = floor(sqrt(x)). One result bit per clock
// (16 clocks). Tries each bit from the top and keeps it if root^2 <= x.
module isqrt32 (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,           // pulse while busy is low
    input  wire [31:0] x,
    output reg         busy,
    output reg         done,            // one clock, root is valid
    output reg  [15:0] root
);
    reg [31:0] xr;
    reg [3:0]  bitn;
    wire [15:0] trial = root | (16'd1 << bitn);
    wire [31:0] sq    = trial * trial;

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
        end else if (!busy) begin
            if (start) begin
                xr   <= x;
                root <= 16'd0;
                bitn <= 4'd15;
                busy <= 1'b1;
            end
        end else begin
            if (sq <= xr) root <= trial;
            bitn <= bitn - 4'd1;
            if (bitn == 4'd0) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end
endmodule
