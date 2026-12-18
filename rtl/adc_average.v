// Reads IN0, IN1, IN2 sixteen times each and returns the sum for each channel.
// average code = sum / 16
module adc_average #(
    parameter integer HALF = 16
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,        // pulse while busy is low
    output reg         busy,
    output reg         done,         // one clock, sums are valid
    output reg  [15:0] sum0,
    output reg  [15:0] sum1,
    output reg  [15:0] sum2,
    output wire        adc_cs_n,
    output wire        adc_sclk,
    output wire        adc_din,
    input  wire        adc_dout
);
    // Frame 0 only sends an address. Frames 1..48 carry the 48 results.
    localparam [5:0] LAST = 6'd48;

    reg [5:0] frame;
    reg [1:0] send_ch;    // channel requested in this frame
    reg [1:0] data_ch;    // channel this frame's result belongs to
    reg       go;

    wire        frame_busy, frame_done;
    wire [11:0] data;

    spi_adc #(.HALF(HALF)) u_spi (
        .clk(clk), .rst(rst), .start(go), .next_ch({1'b0, send_ch}),
        .busy(frame_busy), .done(frame_done), .data(data),
        .adc_cs_n(adc_cs_n), .adc_sclk(adc_sclk),
        .adc_din(adc_din), .adc_dout(adc_dout)
    );

    always @(posedge clk) begin
        go   <= 1'b0;
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
        end else if (!busy) begin
            if (start && !frame_busy) begin
                busy    <= 1'b1;
                go      <= 1'b1;
                frame   <= 6'd0;
                send_ch <= 2'd0;
                sum0 <= 16'd0;  sum1 <= 16'd0;  sum2 <= 16'd0;
            end
        end else if (frame_done) begin
            if (frame != 6'd0) begin
                case (data_ch)
                    2'd0:    sum0 <= sum0 + data;
                    2'd1:    sum1 <= sum1 + data;
                    default: sum2 <= sum2 + data;
                endcase
            end
            if (frame == LAST) begin
                busy <= 1'b0;
                done <= 1'b1;
            end else begin
                frame   <= frame + 6'd1;
                data_ch <= send_ch;
                send_ch <= (send_ch == 2'd2) ? 2'd0 : send_ch + 2'd1;
                go      <= 1'b1;
            end
        end
    end
endmodule
