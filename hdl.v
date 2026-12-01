//============================================================================
// hdl.v - UART transceiver, all RTL modules merged into one file for
//         ChipInventor. Top module: uart_top (OpenLane DESIGN_NAME = uart_top)
// Module order: uart_baud_gen, uart_tx, uart_rx, uart_top
//============================================================================
`timescale 1ns/1ps

//============================================================================
// Module  : uart_baud_gen
// Purpose : Generates a one-cycle clock-enable tick at OVERSAMPLE x BAUD_RATE.
//           TX and RX share this tick. It is a clock ENABLE, never a clock.
//
// Ports   : i_clk    - system clock
//           i_rst_n  - asynchronous active-low reset
//           o_tick   - one-cycle high pulse every c_DIVISOR clock cycles
//
// Timing  : c_DIVISOR = round(CLK_FREQ / (BAUD_RATE * OVERSAMPLE)).
//           Defaults: 50 MHz / (115200 * 16) = 27.13 -> 27
//           -> real baud = 50e6 / (27 * 16) = 115,741 (+0.47 % error).
//           o_tick is registered, so it is glitch-free.
//============================================================================
module uart_baud_gen #(
    parameter CLK_FREQ   = 50_000_000,
    parameter BAUD_RATE  = 115200,
    parameter OVERSAMPLE = 16
) (
    input  wire i_clk,
    input  wire i_rst_n,
    output wire o_tick
);

    // Rounded integer divide: (a + b/2) / b
    localparam integer c_TICK_RATE = BAUD_RATE * OVERSAMPLE;
    localparam integer c_DIVISOR   = (CLK_FREQ + (c_TICK_RATE / 2)) / c_TICK_RATE;
    // Counter width; at least 1 bit so a divisor of 1 still elaborates
    localparam integer c_CNT_W     = (c_DIVISOR > 1) ? $clog2(c_DIVISOR) : 1;
    localparam [c_CNT_W-1:0] c_CNT_MAX = c_DIVISOR - 1;

    reg [c_CNT_W-1:0] r_cnt;
    reg               r_tick;

    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_cnt  <= {c_CNT_W{1'b0}};
            r_tick <= 1'b0;
        end else if (r_cnt == c_CNT_MAX) begin
            r_cnt  <= {c_CNT_W{1'b0}};
            r_tick <= 1'b1;
        end else begin
            r_cnt  <= r_cnt + 1'b1;
            r_tick <= 1'b0;
        end
    end

    assign o_tick = r_tick;

endmodule


//============================================================================
// Module  : uart_tx
// Purpose : UART transmitter. Frame = start(0), 8 data bits LSB first,
//           optional parity, stop(1). Line idles high.
//
// Ports   : i_clk, i_rst_n  - clock, async active-low reset
//           i_tick          - 16x baud clock enable from uart_baud_gen
//           i_parity_en     - 1 = send a parity bit
//           i_parity_odd    - 1 = odd parity, 0 = even parity
//           i_data[7:0]     - byte to send
//           i_start         - request to send i_data (ignored while busy)
//           o_busy          - high from accepting i_start to end of stop bit
//           o_done          - one-cycle pulse when the stop bit has finished
//           o_tx            - serial output (registered, idle high)
//
// Timing  : i_start is sampled on a clock edge while IDLE; i_data and the
//           parity settings are latched at that edge, so they may change
//           afterwards. Every bit lasts OVERSAMPLE ticks. The start bit begins
//           on the cycle after acceptance and its first tick can arrive up to
//           one tick period later, so the start bit is between
//           OVERSAMPLE-1 and OVERSAMPLE ticks long (< 1/16 bit, absorbed by
//           the receiver's mid-bit sampling). o_done rises in the same cycle
//           o_busy falls.
//============================================================================
module uart_tx #(
    parameter OVERSAMPLE = 16
) (
    input  wire       i_clk,
    input  wire       i_rst_n,
    input  wire       i_tick,
    input  wire       i_parity_en,
    input  wire       i_parity_odd,
    input  wire [7:0] i_data,
    input  wire       i_start,
    output wire       o_busy,
    output wire       o_done,
    output wire       o_tx
);

    // FSM states
    localparam [2:0] c_IDLE   = 3'd0;
    localparam [2:0] c_START  = 3'd1;
    localparam [2:0] c_DATA   = 3'd2;
    localparam [2:0] c_PARITY = 3'd3;
    localparam [2:0] c_STOP   = 3'd4;

    localparam integer c_TICK_W = (OVERSAMPLE > 1) ? $clog2(OVERSAMPLE) : 1;
    localparam [c_TICK_W-1:0] c_TICK_LAST = OVERSAMPLE - 1;

    reg [2:0]          r_state;
    reg [c_TICK_W-1:0] r_tick_cnt;   // ticks elapsed in the current bit
    reg [2:0]          r_bit_idx;    // data bit index 0..7
    reg [7:0]          r_shift;      // data shift register, LSB goes out first
    reg                r_parity_bit; // parity bit computed at acceptance
    reg                r_parity_en;  // latched parity enable
    reg                r_tx;
    reg                r_busy;
    reg                r_done;

    // Last tick of the current bit
    wire w_bit_end = i_tick && (r_tick_cnt == c_TICK_LAST);

    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_state      <= c_IDLE;
            r_tick_cnt   <= {c_TICK_W{1'b0}};
            r_bit_idx    <= 3'd0;
            r_shift      <= 8'd0;
            r_parity_bit <= 1'b0;
            r_parity_en  <= 1'b0;
            r_tx         <= 1'b1;
            r_busy       <= 1'b0;
            r_done       <= 1'b0;
        end else begin
            r_done <= 1'b0;                         // default: pulse low

            // Tick counter: counts inside every non-idle state
            if (r_state != c_IDLE && i_tick) begin
                if (r_tick_cnt == c_TICK_LAST)
                    r_tick_cnt <= {c_TICK_W{1'b0}};
                else
                    r_tick_cnt <= r_tick_cnt + 1'b1;
            end

            case (r_state)
                c_IDLE: begin
                    r_tx <= 1'b1;
                    if (i_start) begin
                        r_shift      <= i_data;
                        // even: XOR of data bits; odd: inverted
                        r_parity_bit <= (^i_data) ^ i_parity_odd;
                        r_parity_en  <= i_parity_en;
                        r_tick_cnt   <= {c_TICK_W{1'b0}};
                        r_bit_idx    <= 3'd0;
                        r_busy       <= 1'b1;
                        r_tx         <= 1'b0;       // start bit
                        r_state      <= c_START;
                    end
                end

                c_START: begin
                    if (w_bit_end) begin
                        r_tx    <= r_shift[0];      // data bit 0
                        r_state <= c_DATA;
                    end
                end

                c_DATA: begin
                    if (w_bit_end) begin
                        if (r_bit_idx == 3'd7) begin
                            if (r_parity_en) begin
                                r_tx    <= r_parity_bit;
                                r_state <= c_PARITY;
                            end else begin
                                r_tx    <= 1'b1;    // stop bit
                                r_state <= c_STOP;
                            end
                        end else begin
                            r_bit_idx <= r_bit_idx + 1'b1;
                            r_shift   <= {1'b0, r_shift[7:1]};
                            r_tx      <= r_shift[1]; // next data bit
                        end
                    end
                end

                c_PARITY: begin
                    if (w_bit_end) begin
                        r_tx    <= 1'b1;            // stop bit
                        r_state <= c_STOP;
                    end
                end

                c_STOP: begin
                    if (w_bit_end) begin
                        r_busy  <= 1'b0;
                        r_done  <= 1'b1;
                        r_state <= c_IDLE;
                    end
                end

                default: begin                      // illegal state recovery
                    r_tx    <= 1'b1;
                    r_busy  <= 1'b0;
                    r_state <= c_IDLE;
                end
            endcase
        end
    end

    assign o_tx   = r_tx;
    assign o_busy = r_busy;
    assign o_done = r_done;

endmodule


//============================================================================
// Module  : uart_rx
// Purpose : UART receiver with 2-flop input synchronizer and 16x oversampling.
//           Frame = start(0), 8 data bits LSB first, optional parity, stop(1).
//
// Ports   : i_clk, i_rst_n    - clock, async active-low reset
//           i_tick            - 16x baud clock enable from uart_baud_gen
//           i_parity_en       - 1 = expect a parity bit
//           i_parity_odd      - 1 = odd parity, 0 = even parity
//           i_rx              - asynchronous serial input
//           o_data[7:0]       - received byte (held until the next frame)
//           o_valid           - one-cycle pulse, o_data valid
//           o_framing_error   - one-cycle pulse with o_valid: stop bit was 0
//           o_parity_error    - one-cycle pulse with o_valid: parity mismatch
//
// Timing  : i_rx -> 2 flops (metastability) before any logic sees it.
//           IDLE waits for a 1->0 edge, then counts ticks. On the 8th tick
//           (mid start bit) the line must still be low, else it was a glitch
//           and the FSM returns to IDLE. Each later bit is sampled every
//           OVERSAMPLE ticks after that point, i.e. at mid-bit. The frame is
//           finished at the middle of the stop bit, so the receiver is back
//           in IDLE half a bit early and can catch a back-to-back start bit
//           even from a slightly fast transmitter. Data is delivered even
//           when an error flag is set. Parity settings are latched at the
//           start bit.
//============================================================================
module uart_rx #(
    parameter OVERSAMPLE = 16
) (
    input  wire       i_clk,
    input  wire       i_rst_n,
    input  wire       i_tick,
    input  wire       i_parity_en,
    input  wire       i_parity_odd,
    input  wire       i_rx,
    output wire [7:0] o_data,
    output wire       o_valid,
    output wire       o_framing_error,
    output wire       o_parity_error
);

    // FSM states
    localparam [2:0] c_IDLE   = 3'd0;
    localparam [2:0] c_START  = 3'd1;
    localparam [2:0] c_DATA   = 3'd2;
    localparam [2:0] c_PARITY = 3'd3;
    localparam [2:0] c_STOP   = 3'd4;

    localparam integer c_TICK_W = (OVERSAMPLE > 1) ? $clog2(OVERSAMPLE) : 1;
    localparam [c_TICK_W-1:0] c_TICK_LAST = OVERSAMPLE - 1;       // full bit
    localparam [c_TICK_W-1:0] c_TICK_MID  = (OVERSAMPLE / 2) - 1; // half bit

    // ---------------- Input synchronizer + edge detect ----------------
    // Reset to 1 (idle level) so reset release never looks like a start bit
    reg r_sync_1;
    reg r_sync_2;
    reg r_rx_prev;

    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_sync_1  <= 1'b1;
            r_sync_2  <= 1'b1;
            r_rx_prev <= 1'b1;
        end else begin
            r_sync_1  <= i_rx;
            r_sync_2  <= r_sync_1;
            r_rx_prev <= r_sync_2;
        end
    end

    wire w_rx      = r_sync_2;                 // safe, synchronized rx
    wire w_fall    = r_rx_prev & ~r_sync_2;    // 1 -> 0 edge

    // ---------------- Receive FSM ----------------
    reg [2:0]          r_state;
    reg [c_TICK_W-1:0] r_tick_cnt;
    reg [2:0]          r_bit_idx;
    reg [7:0]          r_shift;
    reg                r_parity_bit;    // sampled parity bit
    reg                r_parity_en;     // latched settings
    reg                r_parity_odd;
    reg [7:0]          r_data;
    reg                r_valid;
    reg                r_framing_error;
    reg                r_parity_error;

    wire w_mid_start = i_tick && (r_tick_cnt == c_TICK_MID);
    wire w_bit_end   = i_tick && (r_tick_cnt == c_TICK_LAST);
    // Expected parity of the received data (even: XOR, odd: inverted)
    wire w_parity_exp = (^r_shift) ^ r_parity_odd;

    always @(posedge i_clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_state         <= c_IDLE;
            r_tick_cnt      <= {c_TICK_W{1'b0}};
            r_bit_idx       <= 3'd0;
            r_shift         <= 8'd0;
            r_parity_bit    <= 1'b0;
            r_parity_en     <= 1'b0;
            r_parity_odd    <= 1'b0;
            r_data          <= 8'd0;
            r_valid         <= 1'b0;
            r_framing_error <= 1'b0;
            r_parity_error  <= 1'b0;
        end else begin
            // Default: status outputs are single-cycle pulses
            r_valid         <= 1'b0;
            r_framing_error <= 1'b0;
            r_parity_error  <= 1'b0;

            case (r_state)
                c_IDLE: begin
                    if (w_fall) begin
                        r_tick_cnt   <= {c_TICK_W{1'b0}};
                        r_parity_en  <= i_parity_en;
                        r_parity_odd <= i_parity_odd;
                        r_state      <= c_START;
                    end
                end

                c_START: begin
                    if (w_mid_start) begin
                        r_tick_cnt <= {c_TICK_W{1'b0}};
                        if (!w_rx) begin            // real start bit
                            r_bit_idx <= 3'd0;
                            r_state   <= c_DATA;
                        end else begin              // glitch: abort
                            r_state   <= c_IDLE;
                        end
                    end else if (i_tick) begin
                        r_tick_cnt <= r_tick_cnt + 1'b1;
                    end
                end

                c_DATA: begin
                    if (w_bit_end) begin
                        r_tick_cnt <= {c_TICK_W{1'b0}};
                        r_shift    <= {w_rx, r_shift[7:1]};  // LSB first
                        if (r_bit_idx == 3'd7) begin
                            if (r_parity_en)
                                r_state <= c_PARITY;
                            else
                                r_state <= c_STOP;
                        end else begin
                            r_bit_idx <= r_bit_idx + 1'b1;
                        end
                    end else if (i_tick) begin
                        r_tick_cnt <= r_tick_cnt + 1'b1;
                    end
                end

                c_PARITY: begin
                    if (w_bit_end) begin
                        r_tick_cnt   <= {c_TICK_W{1'b0}};
                        r_parity_bit <= w_rx;
                        r_state      <= c_STOP;
                    end else if (i_tick) begin
                        r_tick_cnt <= r_tick_cnt + 1'b1;
                    end
                end

                c_STOP: begin
                    if (w_bit_end) begin
                        r_tick_cnt      <= {c_TICK_W{1'b0}};
                        r_data          <= r_shift;
                        r_valid         <= 1'b1;
                        r_framing_error <= ~w_rx;
                        r_parity_error  <= r_parity_en &
                                           (r_parity_bit != w_parity_exp);
                        r_state         <= c_IDLE;
                    end else if (i_tick) begin
                        r_tick_cnt <= r_tick_cnt + 1'b1;
                    end
                end

                default: begin                      // illegal state recovery
                    r_tick_cnt <= {c_TICK_W{1'b0}};
                    r_state    <= c_IDLE;
                end
            endcase
        end
    end

    assign o_data          = r_data;
    assign o_valid         = r_valid;
    assign o_framing_error = r_framing_error;
    assign o_parity_error  = r_parity_error;

endmodule


//============================================================================
// Module  : uart_top   (OpenLane DESIGN_NAME = uart_top)
// Purpose : Top-level UART transceiver: reset synchronizer, shared 16x baud
//           tick generator, transmitter and receiver.
//
// Ports   : clk            - 50 MHz system clock
//           rst_n          - asynchronous active-low reset
//           parity_en      - 1 = parity bit on (TX and RX)
//           parity_odd     - 1 = odd parity, 0 = even
//           tx_data[7:0]   - byte to send
//           tx_start       - start sending tx_data (ignored while tx_busy)
//           tx_busy        - transmitter busy
//           tx_done        - one-cycle pulse when a frame is sent
//           tx             - serial output, idle high
//           rx             - serial input (asynchronous)
//           rx_data[7:0]   - received byte
//           rx_valid       - one-cycle pulse when rx_data is valid
//           framing_error  - one-cycle pulse with rx_valid: stop bit was 0
//           parity_error   - one-cycle pulse with rx_valid: parity mismatch
//
// Timing  : rst_n asserts asynchronously and is released synchronously
//           (2-flop reset synchronizer), so every flop leaves reset on the
//           same clock edge. Internal reset release lags rst_n by 2 cycles.
//           All logic is on posedge clk; the baud tick is a clock enable.
//============================================================================
module uart_top #(
    parameter CLK_FREQ   = 50_000_000,
    parameter BAUD_RATE  = 115200,
    parameter OVERSAMPLE = 16
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       parity_en,
    input  wire       parity_odd,
    input  wire [7:0] tx_data,
    input  wire       tx_start,
    output wire       tx_busy,
    output wire       tx_done,
    output wire       tx,
    input  wire       rx,
    output wire [7:0] rx_data,
    output wire       rx_valid,
    output wire       framing_error,
    output wire       parity_error
);

    // ---------------- Reset synchronizer ----------------
    // Asynchronous assert, synchronous de-assert
    reg r_rst_meta;
    reg r_rst_sync;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_rst_meta <= 1'b0;
            r_rst_sync <= 1'b0;
        end else begin
            r_rst_meta <= 1'b1;
            r_rst_sync <= r_rst_meta;
        end
    end

    wire w_rst_n = r_rst_sync;
    wire w_tick;

    // ---------------- Baud tick generator ----------------
    uart_baud_gen #(
        .CLK_FREQ   (CLK_FREQ),
        .BAUD_RATE  (BAUD_RATE),
        .OVERSAMPLE (OVERSAMPLE)
    ) u_baud_gen (
        .i_clk   (clk),
        .i_rst_n (w_rst_n),
        .o_tick  (w_tick)
    );

    // ---------------- Transmitter ----------------
    uart_tx #(
        .OVERSAMPLE (OVERSAMPLE)
    ) u_tx (
        .i_clk        (clk),
        .i_rst_n      (w_rst_n),
        .i_tick       (w_tick),
        .i_parity_en  (parity_en),
        .i_parity_odd (parity_odd),
        .i_data       (tx_data),
        .i_start      (tx_start),
        .o_busy       (tx_busy),
        .o_done       (tx_done),
        .o_tx         (tx)
    );

    // ---------------- Receiver ----------------
    uart_rx #(
        .OVERSAMPLE (OVERSAMPLE)
    ) u_rx (
        .i_clk           (clk),
        .i_rst_n         (w_rst_n),
        .i_tick          (w_tick),
        .i_parity_en     (parity_en),
        .i_parity_odd    (parity_odd),
        .i_rx            (rx),
        .o_data          (rx_data),
        .o_valid         (rx_valid),
        .o_framing_error (framing_error),
        .o_parity_error  (parity_error)
    );

endmodule
