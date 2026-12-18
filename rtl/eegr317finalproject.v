// MOSFET curve tracer and Bode analyzer, DE0-Nano.
//   KEY0 : curve trace   (IV lines, FIT line, DONE)
//   KEY1 : Bode sweep    (BODE lines, an FC line with the -3 dB corners, DONE)
//   SW0  : with KEY0: 1 = fast curve trace (settle time / 8), to compare with a slow one
//          with KEY1: 1 = second-harmonic measurement at 1 kHz (prints one HARM line)
//   SW3:1: points per decade for the Bode sweep (0 = 10, see bode_ctrl.v)
//
// Fixture: gate RC output -> ADC IN0 (and the gate), source node -> IN1,
//          drain divider -> IN2.
// Bode:    SIG_DAC_OUT -> RC filter -> reference (IN0) -> attenuator -> amplifier
//          amplifier output after the level shifter -> IN1.
module eegr317finalproject (
    input  wire       CLOCK_50,
    input  wire [1:0] KEY,
    input  wire [3:0] SW,
    output wire [7:0] LED,
    output wire       PWM_GATE_OUT,
    output wire       SIG_DAC_OUT,
    output wire       UART_TX,
    output wire       ADC_CS_N,
    output wire       ADC_SCLK,
    output wire       ADC_SADDR,
    input  wire       ADC_SDAT
);
    // ======== set these for your board and your team ========
    localparam integer VREF_MV         = 3336;      // measured 3.3 V supply (DMM), in mV
    localparam integer RSENSE_MOHM     = 22000;     // measured source resistor, milliohm
    localparam integer K_VD            = 2;         // drain divider ratio (VD = K_VD * pin)
    localparam integer IMAX_UA         = 20000;     // team I_max (set D = 20 mA)
    localparam integer IMIN_UA         = 200;       // team minimum fit current (set D)
    localparam integer TRACE_SETTLE    = 5_000_000; // clocks; 100 ms, see README (>= 8 RC)
    localparam integer BODE_SETTLE     = 2_000_000; // clocks; 40 ms after each frequency
    localparam integer GAIN_CAL        = 1000;      // gain = ADC1/ADC0 * GAIN_CAL / 1000
    // ========================================================

    // power-on reset (~1.3 ms) and heartbeat
    reg [15:0] por_cnt = 16'd0;
    wire       rst = ~(&por_cnt);
    always @(posedge CLOCK_50) if (rst) por_cnt <= por_cnt + 16'd1;
    reg [25:0] hb = 26'd0;
    always @(posedge CLOCK_50) hb <= hb + 26'd1;

    wire key0, key1;
    key_pulse k0 (.clk(CLOCK_50), .key_n(KEY[0]), .pulse(key0));
    key_pulse k1 (.clk(CLOCK_50), .key_n(KEY[1]), .pulse(key1));

    wire trace_busy, bode_busy;
    wire trace_go = key0 && !trace_busy && !bode_busy;
    wire bode_go  = key1 && !trace_busy && !bode_busy;

    // ---------------- curve tracer ----------------
    wire [7:0] duty;
    wire       t_adc_start, adc_busy, adc_done;
    wire [15:0] sum0, sum1, sum2;
    wire       t_fs;   wire [2:0] t_ft;  wire signed [31:0] t_v0, t_v1, t_v2;
    wire       fmt_busy;

    curve_tracer #(.SETTLE_CLKS(TRACE_SETTLE), .VREF_MV(VREF_MV), .RSENSE_MOHM(RSENSE_MOHM),
                   .K_VD(K_VD), .IMAX_UA(IMAX_UA), .IMIN_UA(IMIN_UA)) u_trace (
        .clk(CLOCK_50), .rst(rst), .start(trace_go), .fast(SW[0]), .busy(trace_busy), .duty(duty),
        .adc_start(t_adc_start), .adc_busy(adc_busy), .adc_done(adc_done),
        .sum0(sum0), .sum1(sum1), .sum2(sum2),
        .fmt_start(t_fs), .fmt_type(t_ft), .fmt_v0(t_v0), .fmt_v1(t_v1), .fmt_v2(t_v2),
        .fmt_busy(fmt_busy));

    pwm_dac u_pwm (.clk(CLOCK_50), .rst_n(1'b1), .duty(duty), .pwm_out(PWM_GATE_OUT));

    wire t_cs, t_sclk, t_din;
    adc_average u_adc (.clk(CLOCK_50), .rst(rst), .start(t_adc_start), .busy(adc_busy), .done(adc_done),
        .sum0(sum0), .sum1(sum1), .sum2(sum2),
        .adc_cs_n(t_cs), .adc_sclk(t_sclk), .adc_din(t_din), .adc_dout(ADC_SDAT));

    // ---------------- Bode analyzer ----------------
    wire       b_fs;   wire [2:0] b_ft;  wire signed [31:0] b_v0, b_v1, b_v2;
    wire       b_cs, b_sclk, b_din;

    bode_ctrl #(.SETTLE_CLKS(BODE_SETTLE), .GAIN_CAL(GAIN_CAL), .VREF_MV(VREF_MV)) u_bode (
        .clk(CLOCK_50), .rst(rst), .start(bode_go), .ppd_sel(SW[3:1]), .harm_mode(SW[0]),
        .busy(bode_busy),
        .dac_out(SIG_DAC_OUT),
        .adc_cs_n(b_cs), .adc_sclk(b_sclk), .adc_din(b_din), .adc_dout(ADC_SDAT),
        .fmt_start(b_fs), .fmt_type(b_ft), .fmt_v0(b_v0), .fmt_v1(b_v1), .fmt_v2(b_v2),
        .fmt_busy(fmt_busy));

    // ---------------- shared ADC pins, formatter and UART ----------------
    assign ADC_CS_N  = bode_busy ? b_cs   : t_cs;
    assign ADC_SCLK  = bode_busy ? b_sclk : t_sclk;
    assign ADC_SADDR = bode_busy ? b_din  : t_din;

    wire [7:0] tx_data;  wire tx_valid, tx_ready;
    ascii_formatter u_fmt (
        .clk(CLOCK_50), .rst(rst),
        .start(bode_busy ? b_fs : t_fs), .rec_type(bode_busy ? b_ft : t_ft),
        .val0(bode_busy ? b_v0 : t_v0), .val1(bode_busy ? b_v1 : t_v1),
        .val2(bode_busy ? b_v2 : t_v2),
        .busy(fmt_busy), .data(tx_data), .valid(tx_valid), .ready(tx_ready));

    uart_tx #(.CLK_HZ(50_000_000), .BAUD(115_200)) u_uart (
        .clk(CLOCK_50), .rst(rst), .data(tx_data), .valid(tx_valid), .ready(tx_ready), .tx(UART_TX));

    assign LED = {hb[25], trace_busy, bode_busy, 3'd0, ~KEY[1], ~KEY[0]};
endmodule
