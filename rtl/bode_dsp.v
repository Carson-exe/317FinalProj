// Samples ADC IN0 (reference) and IN1 (amplifier output) alternately and does
// a single-bin DFT of each against the DDS phase.
//
// Each ADC frame latches the DDS phase at the moment it starts, so each
// channel is correlated against the phase of ITS OWN sample instant. The
// different sampling instants of the two channels are therefore handled
// automatically (any fixed delay inside the ADC is the same for both and
// cancels in the phase difference).
//
// The window runs for exactly k_cycles whole DDS cycles (counted by phase
// wraps), starting at the first wrap after arm. The ADC result of a frame
// belongs to the channel requested in the PREVIOUS frame.
//
// Sums per channel: SXC = sum x*cos, SXS = sum x*sin, SC, SS, SX, N.
module bode_dsp #(
    parameter integer HALF = 16
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        arm,                 // pulse while busy is low
    input  wire [15:0] k_cycles,
    input  wire        harm2,               // 1 = correlate against 2x the DDS phase
    input  wire [31:0] phase_acc,           // from dds_dac
    output reg         busy,
    output reg         done,                // one clock, sums valid
    output reg  signed [47:0] sxc0, sxs0, sxc1, sxs1,
    output reg  signed [31:0] sc0, ss0, sc1, ss1,
    output reg         [31:0] sx0, sx1,
    output reg         [15:0] n0, n1,
    output wire        adc_cs_n,
    output wire        adc_sclk,
    output wire        adc_din,
    input  wire        adc_dout
);
    reg         go, send_ch;
    reg         have_prev;                  // the frame before this one asked for a channel
    reg         fr_data_ch, fr_valid, fr_win;
    reg  [31:0] prev_ph, fr_ph;
    reg         armed, in_win;
    reg  [15:0] cycles;
    wire        sp_busy, sp_done;
    wire [11:0] sp_data;

    spi_adc #(.HALF(HALF)) u_spi (
        .clk(clk), .rst(rst), .start(go), .next_ch({2'b00, send_ch}),
        .busy(sp_busy), .done(sp_done), .data(sp_data),
        .adc_cs_n(adc_cs_n), .adc_sclk(adc_sclk), .adc_din(adc_din), .adc_dout(adc_dout));

    wire signed [15:0] sn, cs;
    wire [11:0] ph_use = harm2 ? fr_ph[30:19] : fr_ph[31:20];
    sincos u_sc (.clk(clk), .ph(ph_use), .sin_o(sn), .cos_o(cs));

    wire wrap = (phase_acc < prev_ph);

    wire signed [12:0] xs = {1'b0, sp_data};
    wire signed [28:0] pxc = xs * cs;
    wire signed [28:0] pxs = xs * sn;

    always @(posedge clk) begin
        go   <= 1'b0;
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
        end else if (!busy) begin
            if (arm) begin
                busy <= 1'b1;
                sxc0 <= 0; sxs0 <= 0; sxc1 <= 0; sxs1 <= 0;
                sc0 <= 0; ss0 <= 0; sc1 <= 0; ss1 <= 0;
                sx0 <= 0; sx1 <= 0; n0 <= 0; n1 <= 0;
                armed <= 1'b1;  in_win <= 1'b0;  cycles <= 16'd0;
                send_ch <= 1'b1;  have_prev <= 1'b0;   // first request will be IN0
                prev_ph <= phase_acc;
            end
        end else begin
            // ---- start a new frame whenever the SPI engine is idle ----
            if (!sp_busy && !go && !sp_done) begin
                prev_ph <= phase_acc;
                fr_ph   <= phase_acc;
                if (armed && wrap) begin
                    armed <= 1'b0;  in_win <= 1'b1;  cycles <= 16'd0;
                    fr_win <= 1'b1;
                end else if (in_win && wrap) begin
                    if (cycles + 16'd1 >= k_cycles) begin       // window complete
                        in_win <= 1'b0;
                        busy   <= 1'b0;
                        done   <= 1'b1;
                        fr_win <= 1'b0;
                    end else begin
                        cycles <= cycles + 16'd1;
                        fr_win <= 1'b1;
                    end
                end else fr_win <= in_win;
                if (!(in_win && wrap && cycles + 16'd1 >= k_cycles)) begin
                    go         <= 1'b1;
                    fr_valid   <= have_prev;
                    fr_data_ch <= send_ch;         // old value = channel requested last frame
                    have_prev  <= 1'b1;
                    send_ch    <= ~send_ch;
                end
            end
            // ---- accumulate the finished frame ----
            if (sp_done && fr_valid && fr_win) begin
                if (!fr_data_ch) begin
                    sxc0 <= sxc0 + pxc;  sxs0 <= sxs0 + pxs;
                    sc0  <= sc0 + cs;    ss0  <= ss0 + sn;
                    sx0  <= sx0 + sp_data;  n0 <= n0 + 16'd1;
                end else begin
                    sxc1 <= sxc1 + pxc;  sxs1 <= sxs1 + pxs;
                    sc1  <= sc1 + cs;    ss1  <= ss1 + sn;
                    sx1  <= sx1 + sp_data;  n1 <= n1 + 16'd1;
                end
            end
        end
    end
endmodule
