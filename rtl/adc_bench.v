// ADC bench check (top-level for testing only): press KEY0, get "ADC,<in0_mV>,<in1_mV>,<in2_mV>"
module adc_bench (
    input  wire       CLOCK_50,
    input  wire [1:0] KEY,
    output wire [7:0] LED,
    output wire       PWM_GATE_OUT,
    output wire       UART_TX,
    output wire       ADC_CS_N,
    output wire       ADC_SCLK,
    output wire       ADC_SADDR,
    input  wire       ADC_SDAT
);
    // Set this to the ADC's 3.3 V supply as measured with your DMM
    localparam [15:0] VREF_MV = 16'd3300;

    wire [7:0] duty_test = KEY[1] ? 8'd128 : 8'd200;
    pwm_dac u_pwm (
        .clk(CLOCK_50), .rst_n(1'b1), .duty(duty_test), .pwm_out(PWM_GATE_OUT)
    );

    // Power-on reset pulse (~1.3 ms)
    reg [15:0] por_cnt = 16'd0;
    wire       por_rst = ~(&por_cnt);
    always @(posedge CLOCK_50)
        if (por_rst) por_cnt <= por_cnt + 16'd1;

    // ~1 Hz heartbeat
    reg [25:0] hb_cnt = 26'd0;
    always @(posedge CLOCK_50)
        hb_cnt <= hb_cnt + 26'd1;

    // Synchronize, debounce and edge-detect KEY[0] (active low)
    reg        key_meta = 1'b0, key_sync = 1'b0, key_state = 1'b0;
    reg [19:0] db_cnt   = 20'd0;
    always @(posedge CLOCK_50) begin
        key_meta <= ~KEY[0];
        key_sync <= key_meta;
        if (key_sync == key_state) begin
            db_cnt <= 20'd0;
        end else begin
            db_cnt <= db_cnt + 20'd1;
            if (&db_cnt) key_state <= key_sync;
        end
    end
    wire pressed = key_sync && !key_state && (&db_cnt);

    wire        adc_busy, adc_done, fmt_busy;
    wire [15:0] sum0, sum1, sum2;

    adc_average u_adc (
        .clk(CLOCK_50), .rst(por_rst),
        .start(pressed && !fmt_busy), .busy(adc_busy), .done(adc_done),
        .sum0(sum0), .sum1(sum1), .sum2(sum2),
        .adc_cs_n(ADC_CS_N), .adc_sclk(ADC_SCLK),
        .adc_din(ADC_SADDR), .adc_dout(ADC_SDAT)
    );

    // mV = (sum / 16) * VREF_MV / 4096 = sum * VREF_MV / 65536, rounded
    wire [31:0] p0 = sum0 * VREF_MV + 32'd32768;
    wire [31:0] p1 = sum1 * VREF_MV + 32'd32768;
    wire [31:0] p2 = sum2 * VREF_MV + 32'd32768;

    wire [7:0] tx_data;
    wire       tx_valid, tx_ready;

    ascii_formatter u_fmt (
        .clk(CLOCK_50), .rst(por_rst),
        .start(adc_done), .rec_type(3'd4),
        .val0({16'd0, p0[31:16]}),
        .val1({16'd0, p1[31:16]}),
        .val2({16'd0, p2[31:16]}),
        .busy(fmt_busy),
        .data(tx_data), .valid(tx_valid), .ready(tx_ready)
    );

    uart_tx #(.CLK_HZ(50_000_000), .BAUD(115_200)) u_uart (
        .clk(CLOCK_50), .rst(por_rst),
        .data(tx_data), .valid(tx_valid), .ready(tx_ready), .tx(UART_TX)
    );

    assign LED = {hb_cnt[25], 3'd0, adc_busy, tx_ready, ~KEY[1], ~KEY[0]};
endmodule
