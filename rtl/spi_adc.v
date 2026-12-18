// One 16-clock frame with the ADC128S022.
// Note: the result of a frame belongs to the channel sent in the PREVIOUS frame.
// HALF = system clocks per half SCLK period. 16 gives 50 MHz / 32 = 1.5625 MHz.
module spi_adc #(
    parameter integer HALF = 16
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,       // pulse while busy is low
    input  wire [2:0]  next_ch,     // channel for the NEXT conversion
    output wire        busy,
    output reg         done,        // one clock, data is valid
    output reg  [11:0] data,
    output reg         adc_cs_n,
    output reg         adc_sclk,
    output reg         adc_din,     // ADC_SADDR
    input  wire        adc_dout     // ADC_SDAT
);
    localparam [1:0] IDLE = 2'd0, LOW = 2'd1, HIGH = 2'd2, GAP = 2'd3;

    reg [1:0]  state;
    reg [7:0]  cnt;                 // counts clocks within a half period
    reg [3:0]  bitn;                // SCLK cycle 0..15
    reg [15:0] tx, rx;

    wire tick = (cnt == HALF - 1);
    assign busy = (state != IDLE);

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            state    <= IDLE;
            cnt      <= 8'd0;
            adc_cs_n <= 1'b1;
            adc_sclk <= 1'b1;
            adc_din  <= 1'b0;
        end else begin
            cnt <= (state == IDLE || tick) ? 8'd0 : cnt + 8'd1;
            case (state)
                IDLE: if (start) begin
                    adc_cs_n <= 1'b0;                  // CS falls, SCLK still high
                    // Control byte: xx ADD2 ADD1 ADD0 xxx, then zeros
                    tx    <= {2'b00, next_ch, 11'd0};
                    bitn  <= 4'd0;
                    state <= HIGH;
                end
                HIGH: if (tick) begin
                    // Falling edge: put out the next DIN bit
                    adc_sclk <= 1'b0;
                    adc_din  <= tx[15];
                    tx       <= {tx[14:0], 1'b0};
                    state    <= LOW;
                end
                LOW: if (tick) begin
                    // Rising edge: ADC reads DIN, we read DOUT
                    adc_sclk <= 1'b1;
                    rx       <= {rx[14:0], adc_dout};
                    if (bitn == 4'd15) begin
                        state <= GAP;
                    end else begin
                        bitn  <= bitn + 4'd1;
                        state <= HIGH;
                    end
                end
                GAP: if (tick) begin                   // hold, then raise CS
                    adc_cs_n <= 1'b1;
                    data     <= rx[11:0];
                    done     <= 1'b1;
                    state    <= IDLE;
                end
            endcase
        end
    end
endmodule
