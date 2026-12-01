//============================================================================
// Testbench : testbench
// Purpose   : Self-checking testbench for uart_top.
//
// Two DUT instances share clk / rst_n / parity pins:
//   u_fast : BAUD_RATE = 781250 -> divisor 4 (1 bit = 1280 ns), bulk tests
//   u_real : BAUD_RATE = 115200 -> divisor 27 (1 bit = 8640 ns), test 10
//
// Two drive modes per DUT (selected by *_loop):
//   loopback : rx <= tx, checks TX and RX together
//   driver   : rx driven by drive_frame(), an independent bit-timing model
//              that runs at the NOMINAL baud (1e9/BAUD ns per bit) and can
//              inject parity errors, a 0 stop bit, or a +/-2 % bit time.
//
// Checkers:
//   - RX scoreboard per DUT: every rx_valid is compared (data, framing_error,
//     parity_error) with the next expected entry. An rx_valid with nothing
//     expected is a failure (catches glitches / extra frames).
//   - TX line monitor (fast DUT, loopback tests): samples the tx pin at
//     mid-bit with its own timing and checks start, data, parity, stop.
//   - tx_done pulse count vs frames sent; error flags never pulse alone.
//
// Ends with exactly one line: RESULT: PASS (n/n checks) or
// RESULT: FAIL (p/n checks passed); each failure is printed when it happens
// with expected vs actual.
//============================================================================
`timescale 1ns/1ps

module testbench;

    // ------------------------------------------------------------------
    // Parameters
    // ------------------------------------------------------------------
    localparam integer CLK_FREQ   = 50_000_000;
    localparam real    CLK_PERIOD = 20.0;
    localparam integer FAST_BAUD  = 781_250;    // 50e6/(781250*16) = 4
    localparam integer REAL_BAUD  = 115_200;    // divisor 27
    localparam real    FAST_BIT   = 1.0e9 / FAST_BAUD;   // 1280.0 ns
    localparam real    REAL_BIT   = 1.0e9 / REAL_BAUD;   // 8680.6 ns (nominal)
    localparam integer N_RANDOM   = 50;    // 200 in the full local run (tb/tb_uart.v);
                                            // 50 here to fit ChipInventor's sim time limit

    // ------------------------------------------------------------------
    // Shared signals
    // ------------------------------------------------------------------
    reg clk;
    reg rst_n;
    reg parity_en;
    reg parity_odd;

    initial clk = 1'b0;
    always #(CLK_PERIOD / 2.0) clk = ~clk;

    // The 115200-baud DUT is only needed in T0 and T10. Its clock is gated
    // off in between to cut simulation time (real_clk_en only changes while
    // clk is low, so the gated clock has no glitches).
    reg  real_clk_en;
    wire clk_real = clk & real_clk_en;

    // ------------------------------------------------------------------
    // Fast DUT
    // ------------------------------------------------------------------
    reg  [7:0] fast_tx_data;
    reg        fast_tx_start;
    wire       fast_tx_busy, fast_tx_done, fast_tx;
    wire [7:0] fast_rx_data;
    wire       fast_rx_valid, fast_ferr, fast_perr;
    reg        fast_loop;       // 1 = loopback, 0 = testbench driver
    reg        fast_rx_drv;
    wire       fast_rx = fast_loop ? fast_tx : fast_rx_drv;

    uart_top #(
        .CLK_FREQ   (CLK_FREQ),
        .BAUD_RATE  (FAST_BAUD),
        .OVERSAMPLE (16)
    ) u_fast (
        .clk           (clk),
        .rst_n         (rst_n),
        .parity_en     (parity_en),
        .parity_odd    (parity_odd),
        .tx_data       (fast_tx_data),
        .tx_start      (fast_tx_start),
        .tx_busy       (fast_tx_busy),
        .tx_done       (fast_tx_done),
        .tx            (fast_tx),
        .rx            (fast_rx),
        .rx_data       (fast_rx_data),
        .rx_valid      (fast_rx_valid),
        .framing_error (fast_ferr),
        .parity_error  (fast_perr)
    );

    // ------------------------------------------------------------------
    // Real-baud DUT
    // ------------------------------------------------------------------
    reg  [7:0] real_tx_data;
    reg        real_tx_start;
    wire       real_tx_busy, real_tx_done, real_tx;
    wire [7:0] real_rx_data;
    wire       real_rx_valid, real_ferr, real_perr;
    reg        real_loop;
    reg        real_rx_drv;
    wire       real_rx = real_loop ? real_tx : real_rx_drv;

    uart_top #(
        .CLK_FREQ   (CLK_FREQ),
        .BAUD_RATE  (REAL_BAUD),
        .OVERSAMPLE (16)
    ) u_real (
        .clk           (clk_real),
        .rst_n         (rst_n),
        .parity_en     (parity_en),
        .parity_odd    (parity_odd),
        .tx_data       (real_tx_data),
        .tx_start      (real_tx_start),
        .tx_busy       (real_tx_busy),
        .tx_done       (real_tx_done),
        .tx            (real_tx),
        .rx            (real_rx),
        .rx_data       (real_rx_data),
        .rx_valid      (real_rx_valid),
        .framing_error (real_ferr),
        .parity_error  (real_perr)
    );

    // ------------------------------------------------------------------
    // Check bookkeeping
    // ------------------------------------------------------------------
    integer n_pass;
    integer n_fail;
    // Result flags for the waveform viewer (log output may not be shown):
    //   tb_done goes 1 at the end; tb_pass = 1 means every check passed
    reg tb_done;
    reg tb_pass;
    initial begin
        tb_done = 1'b0;
        tb_pass = 1'b0;
    end
    reg [8*40-1:0] test_name;

    initial begin
        n_pass = 0;
        n_fail = 0;
    end

    task check;
        input              cond;
        input [8*48-1:0]   what;
        begin
            if (cond) begin
                n_pass = n_pass + 1;
            end else begin
                n_fail = n_fail + 1;
                $display("FAIL [%0s] %0s  (t=%0t ns)", test_name, what, $time);
            end
        end
    endtask

    task next_test;
        input [8*40-1:0] name;
        begin
            $display("[%0d ns] %0s ... (so far: %0d passed, %0d failed)",
                     $time, name, n_pass, n_fail);
            test_name = name;
        end
    endtask

    // ------------------------------------------------------------------
    // RX scoreboards
    // ------------------------------------------------------------------
    reg [7:0] f_exp_data [0:2047];
    reg       f_exp_fe   [0:2047];
    reg       f_exp_pe   [0:2047];
    integer   f_wr, f_rd, f_valid_cnt;

    reg [7:0] r_exp_data [0:63];
    reg       r_exp_fe   [0:63];
    reg       r_exp_pe   [0:63];
    integer   r_wr, r_rd, r_valid_cnt;

    initial begin
        f_wr = 0; f_rd = 0; f_valid_cnt = 0;
        r_wr = 0; r_rd = 0; r_valid_cnt = 0;
    end

    task fast_expect;
        input [7:0] d;
        input       fe;
        input       pe;
        begin
            f_exp_data[f_wr] = d;
            f_exp_fe[f_wr]   = fe;
            f_exp_pe[f_wr]   = pe;
            f_wr = f_wr + 1;
        end
    endtask

    task real_expect;
        input [7:0] d;
        input       fe;
        input       pe;
        begin
            r_exp_data[r_wr] = d;
            r_exp_fe[r_wr]   = fe;
            r_exp_pe[r_wr]   = pe;
            r_wr = r_wr + 1;
        end
    endtask

    // Compare every rx_valid against the expected queue
    always @(posedge clk) begin
        if (fast_rx_valid) begin
            f_valid_cnt = f_valid_cnt + 1;
            if (f_rd == f_wr) begin
                n_fail = n_fail + 1;
                $display("FAIL [%0s] fast: unexpected rx_valid, got data=%02h fe=%b pe=%b (t=%0t ns)",
                         test_name, fast_rx_data, fast_ferr, fast_perr, $time);
            end else begin
                if (fast_rx_data === f_exp_data[f_rd] &&
                    fast_ferr    === f_exp_fe[f_rd]   &&
                    fast_perr    === f_exp_pe[f_rd]) begin
                    n_pass = n_pass + 1;
                end else begin
                    n_fail = n_fail + 1;
                    $display("FAIL [%0s] fast frame %0d: expected data=%02h fe=%b pe=%b, got data=%02h fe=%b pe=%b (t=%0t ns)",
                             test_name, f_rd, f_exp_data[f_rd], f_exp_fe[f_rd], f_exp_pe[f_rd],
                             fast_rx_data, fast_ferr, fast_perr, $time);
                end
                f_rd = f_rd + 1;
            end
        end
        if ((fast_ferr || fast_perr) && !fast_rx_valid) begin
            n_fail = n_fail + 1;
            $display("FAIL [%0s] fast: error flag without rx_valid (t=%0t ns)", test_name, $time);
        end
    end

    always @(posedge clk) begin
        if (real_rx_valid) begin
            r_valid_cnt = r_valid_cnt + 1;
            if (r_rd == r_wr) begin
                n_fail = n_fail + 1;
                $display("FAIL [%0s] real: unexpected rx_valid, got data=%02h fe=%b pe=%b (t=%0t ns)",
                         test_name, real_rx_data, real_ferr, real_perr, $time);
            end else begin
                if (real_rx_data === r_exp_data[r_rd] &&
                    real_ferr    === r_exp_fe[r_rd]   &&
                    real_perr    === r_exp_pe[r_rd]) begin
                    n_pass = n_pass + 1;
                end else begin
                    n_fail = n_fail + 1;
                    $display("FAIL [%0s] real frame %0d: expected data=%02h fe=%b pe=%b, got data=%02h fe=%b pe=%b (t=%0t ns)",
                             test_name, r_rd, r_exp_data[r_rd], r_exp_fe[r_rd], r_exp_pe[r_rd],
                             real_rx_data, real_ferr, real_perr, $time);
                end
                r_rd = r_rd + 1;
            end
        end
        if ((real_ferr || real_perr) && !real_rx_valid) begin
            n_fail = n_fail + 1;
            $display("FAIL [%0s] real: error flag without rx_valid (t=%0t ns)", test_name, $time);
        end
    end

    // ------------------------------------------------------------------
    // tx_done counters
    // ------------------------------------------------------------------
    integer f_sent, f_done_cnt, r_sent, r_done_cnt;
    initial begin
        f_sent = 0; f_done_cnt = 0; r_sent = 0; r_done_cnt = 0;
    end
    always @(posedge clk) begin
        if (fast_tx_done) f_done_cnt = f_done_cnt + 1;
        if (real_tx_done) r_done_cnt = r_done_cnt + 1;
    end

    // ------------------------------------------------------------------
    // Independent TX line monitor (fast DUT)
    // ------------------------------------------------------------------
    reg       mon_en;
    reg [7:0] m_exp [0:2047];
    integer   m_wr, m_rd, m_i;
    reg [7:0] m_bits;
    reg       m_start, m_par, m_stop, m_par_ok;

    initial begin
        mon_en = 1'b0; m_wr = 0; m_rd = 0;
    end

    always begin
        @(negedge fast_tx);
        if (mon_en) begin
            #(FAST_BIT * 0.5);
            m_start = fast_tx;
            for (m_i = 0; m_i < 8; m_i = m_i + 1) begin
                #(FAST_BIT);
                m_bits[m_i] = fast_tx;
            end
            m_par_ok = 1'b1;
            if (parity_en) begin
                #(FAST_BIT);
                m_par    = fast_tx;
                m_par_ok = (m_par === ((^m_exp[m_rd]) ^ parity_odd));
            end
            #(FAST_BIT);
            m_stop = fast_tx;
            if (m_rd == m_wr) begin
                n_fail = n_fail + 1;
                $display("FAIL [%0s] tx monitor: unexpected frame %02h", test_name, m_bits);
            end else begin
                if (m_start === 1'b0 && m_bits === m_exp[m_rd] &&
                    m_par_ok && m_stop === 1'b1) begin
                    n_pass = n_pass + 1;
                end else begin
                    n_fail = n_fail + 1;
                    $display("FAIL [%0s] tx monitor frame %0d: expected start=0 data=%02h parity_ok=1 stop=1, got start=%b data=%02h parity_ok=%b stop=%b",
                             test_name, m_rd, m_exp[m_rd], m_start, m_bits, m_par_ok, m_stop);
                end
                m_rd = m_rd + 1;
            end
        end
    end

    // ------------------------------------------------------------------
    // Stimulus tasks
    // ------------------------------------------------------------------

    // Send one byte from the fast DUT TX. chk=1 -> push expected entries.
    task fast_send;
        input [7:0] b;
        input       chk;
        begin
            @(negedge clk);
            while (fast_tx_busy) @(negedge clk);
            if (chk) begin
                fast_expect(b, 1'b0, 1'b0);
                if (mon_en) begin
                    m_exp[m_wr] = b;
                    m_wr = m_wr + 1;
                end
            end
            fast_tx_data  = b;
            fast_tx_start = 1'b1;
            @(negedge clk);
            fast_tx_start = 1'b0;
            f_sent = f_sent + 1;
        end
    endtask

    task real_send;
        input [7:0] b;
        begin
            @(negedge clk);
            while (real_tx_busy) @(negedge clk);
            real_expect(b, 1'b0, 1'b0);
            real_tx_data  = b;
            real_tx_start = 1'b1;
            @(negedge clk);
            real_tx_start = 1'b0;
            r_sent = r_sent + 1;
        end
    endtask

    // Drive one frame on the rx line with the testbench timing model.
    //   sel        : 0 = fast DUT, 1 = real DUT
    //   bad_parity : 1 = invert the parity bit
    //   stop_val   : value driven during the stop bit
    //   bit_ns     : bit time in ns (nominal, or +/-2 %)
    task set_line;
        input sel;
        input v;
        begin
            if (sel) real_rx_drv = v;
            else     fast_rx_drv = v;
        end
    endtask

    task drive_frame;
        input       sel;
        input [7:0] b;
        input       bad_parity;
        input       stop_val;
        input real  bit_ns;
        integer i;
        begin
            set_line(sel, 1'b0);                                 // start
            #(bit_ns);
            for (i = 0; i < 8; i = i + 1) begin                  // data, LSB first
                set_line(sel, b[i]);
                #(bit_ns);
            end
            if (parity_en) begin                                 // parity
                set_line(sel, ((^b) ^ parity_odd) ^ bad_parity);
                #(bit_ns);
            end
            set_line(sel, stop_val);                             // stop
            #(bit_ns);
            set_line(sel, 1'b1);                                 // idle
        end
    endtask

    // Drive a frame on the fast DUT and push what the receiver must report
    task fast_drive_chk;
        input [7:0] b;
        input       bad_parity;
        input       stop_val;
        input real  bit_ns;
        begin
            fast_expect(b, ~stop_val, parity_en & bad_parity);
            drive_frame(1'b0, b, bad_parity, stop_val, bit_ns);
        end
    endtask

    // Wait until every expected frame has arrived and TX is idle
    task fast_drain;
        integer t;
        begin
            t = 0;
            while ((f_rd != f_wr || m_rd != m_wr || fast_tx_busy) && t < 200_000) begin
                @(negedge clk);
                t = t + 1;
            end
            if (t >= 200_000) begin
                n_fail = n_fail + 1;
                $display("FAIL [%0s] fast drain timeout: expected %0d frames, got %0d",
                         test_name, f_wr, f_rd);
            end
            repeat (20) @(negedge clk);
        end
    endtask

    task real_drain;
        integer t;
        begin
            t = 0;
            while ((r_rd != r_wr || real_tx_busy) && t < 500_000) begin
                @(negedge clk);
                t = t + 1;
            end
            if (t >= 500_000) begin
                n_fail = n_fail + 1;
                $display("FAIL [%0s] real drain timeout: expected %0d frames, got %0d",
                         test_name, r_wr, r_rd);
            end
            repeat (20) @(negedge clk);
        end
    endtask

    // Measure clock cycles between two baud ticks
    task measure_tick;
        input  sel;
        output integer cycles;
        begin
            cycles = 0;
            if (sel) begin
                @(posedge clk_real); while (!u_real.w_tick) @(posedge clk_real);
                @(posedge clk_real); cycles = 1;
                while (!u_real.w_tick) begin @(posedge clk_real); cycles = cycles + 1; end
            end else begin
                @(posedge clk); while (!u_fast.w_tick) @(posedge clk);
                @(posedge clk); cycles = 1;
                while (!u_fast.w_tick) begin @(posedge clk); cycles = cycles + 1; end
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Global timeout
    // ------------------------------------------------------------------
    initial begin
        #(60_000_000);   // 60 ms simulated time
        $display("FAIL [timeout] simulation did not finish");
        $display("RESULT: FAIL (%0d/%0d checks passed, global timeout)",
                 n_pass, n_pass + n_fail + 1);
        $finish;
    end

    // ChipInventor only picks up a dump file named "testbench.vcd"
    initial begin
        $dumpfile("testbench.vcd");
        // Level 1 only: testbench-level signals, not the variables inside
        // testbench tasks (those show up as red X lines in the viewer)
        $dumpvars(1, testbench);
        $dumpvars(1, testbench.u_fast.u_tx);   // TX FSM internals
        $dumpvars(1, testbench.u_fast.u_rx);   // RX FSM internals
    end

    // ------------------------------------------------------------------
    // Main test sequence
    // ------------------------------------------------------------------
    integer seed, k, cyc, v0, d0;
    reg [7:0] rnd;

    initial begin
        seed          = 32'h1234_5678;
        test_name     = "reset";
        rst_n         = 1'b0;
        parity_en     = 1'b0;
        parity_odd    = 1'b0;
        fast_tx_data  = 8'h00;
        fast_tx_start = 1'b0;
        fast_loop     = 1'b1;
        fast_rx_drv   = 1'b1;
        real_tx_data  = 8'h00;
        real_tx_start = 1'b0;
        real_loop     = 1'b1;
        real_rx_drv   = 1'b1;
        real_clk_en   = 1'b1;

        repeat (10) @(negedge clk);
        rst_n = 1'b1;
        repeat (10) @(negedge clk);
        check(fast_tx === 1'b1 && fast_tx_busy === 1'b0, "tx idle high after reset");

        // ---------------- Test 0: baud divisor ----------------
        next_test("T0 baud divisor");
        measure_tick(1'b0, cyc);
        check(cyc == 4, "fast tick period = 4 cycles");
        if (cyc != 4) $display("      expected 4, got %0d", cyc);
        measure_tick(1'b1, cyc);
        check(cyc == 27, "real tick period = 27 cycles");
        if (cyc != 27) $display("      expected 27, got %0d", cyc);
        @(negedge clk);
        real_clk_en = 1'b0;             // park the 115200 DUT until T10

        // ---------------- Test 1: directed bytes ----------------
        next_test("T1 directed loopback");
        mon_en = 1'b1;
        fast_send(8'h00, 1'b1);
        fast_send(8'hFF, 1'b1);
        fast_send(8'h55, 1'b1);
        fast_send(8'hAA, 1'b1);
        fast_send(8'h01, 1'b1);
        fast_send(8'h80, 1'b1);
        fast_drain;
        check(f_done_cnt == f_sent, "T1 tx_done count == frames sent");

        next_test("T1 directed driver");
        fast_loop = 1'b0;
        fast_drive_chk(8'h00, 1'b0, 1'b1, FAST_BIT);
        fast_drive_chk(8'hFF, 1'b0, 1'b1, FAST_BIT);
        fast_drive_chk(8'h55, 1'b0, 1'b1, FAST_BIT);
        fast_drive_chk(8'hAA, 1'b0, 1'b1, FAST_BIT);
        fast_drive_chk(8'h01, 1'b0, 1'b1, FAST_BIT);
        fast_drive_chk(8'h80, 1'b0, 1'b1, FAST_BIT);
        fast_drain;
        fast_loop = 1'b1;

        // ---------------- Test 2: 200 random, parity off ----------------
        // Waveform paused during the 600 random frames of T2/T3 to keep
        // testbench.vcd small (all checks still run). Resumed after T3.
        $dumpoff;
        next_test("T2 random no parity");
        for (k = 0; k < N_RANDOM; k = k + 1) begin
            rnd = $random(seed);
            fast_send(rnd, 1'b1);
        end
        fast_drain;
        check(f_done_cnt == f_sent, "T2 tx_done count == frames sent");

        // ---------------- Test 3: 200 random, even then odd ----------------
        next_test("T3 random even parity");
        parity_en  = 1'b1;
        parity_odd = 1'b0;
        for (k = 0; k < N_RANDOM; k = k + 1) begin
            rnd = $random(seed);
            fast_send(rnd, 1'b1);
        end
        fast_drain;

        next_test("T3 random odd parity");
        parity_odd = 1'b1;
        for (k = 0; k < N_RANDOM; k = k + 1) begin
            rnd = $random(seed);
            fast_send(rnd, 1'b1);
        end
        fast_drain;
        check(f_done_cnt == f_sent, "T3 tx_done count == frames sent");
        check(m_rd == m_wr, "T1-T3 tx monitor saw every frame");
        mon_en = 1'b0;
        $dumpon;

        // ---------------- Test 4: wrong parity injected ----------------
        next_test("T4 parity error");
        fast_loop  = 1'b0;
        parity_en  = 1'b1;
        parity_odd = 1'b0;
        fast_drive_chk(8'h5A, 1'b1, 1'b1, FAST_BIT);   // bad even parity
        fast_drive_chk(8'h5A, 1'b0, 1'b1, FAST_BIT);   // good even parity
        parity_odd = 1'b1;
        fast_drive_chk(8'hC3, 1'b1, 1'b1, FAST_BIT);   // bad odd parity
        fast_drive_chk(8'hC3, 1'b0, 1'b1, FAST_BIT);   // good odd parity
        fast_drive_chk(8'h07, 1'b1, 1'b1, FAST_BIT);   // bad odd parity
        fast_drain;

        // ---------------- Test 5: stop bit forced to 0 ----------------
        next_test("T5 framing error");
        parity_en  = 1'b0;
        fast_drive_chk(8'h3C, 1'b0, 1'b0, FAST_BIT);
        #(2 * FAST_BIT);                                 // line back to idle
        parity_en  = 1'b1;
        parity_odd = 1'b0;
        fast_drive_chk(8'h96, 1'b0, 1'b0, FAST_BIT);   // framing, parity OK
        #(2 * FAST_BIT);
        fast_drive_chk(8'h96, 1'b1, 1'b0, FAST_BIT);   // framing + parity
        #(2 * FAST_BIT);
        parity_en  = 1'b0;
        fast_drive_chk(8'hE1, 1'b0, 1'b1, FAST_BIT);   // recovery frame
        fast_drain;

        // ---------------- Test 6: glitch rejection ----------------
        next_test("T6 glitch");
        v0 = f_valid_cnt;
        fast_rx_drv = 1'b0; #(FAST_BIT * 0.25); fast_rx_drv = 1'b1;
        #(3 * FAST_BIT);
        fast_rx_drv = 1'b0; #(FAST_BIT * 0.40); fast_rx_drv = 1'b1;
        #(3 * FAST_BIT);
        fast_rx_drv = 1'b0; #(CLK_PERIOD);      fast_rx_drv = 1'b1;  // 1-cycle spike
        #(3 * FAST_BIT);
        check(f_valid_cnt == v0, "no rx_valid from glitches");
        fast_drive_chk(8'h42, 1'b0, 1'b1, FAST_BIT);   // still works after
        fast_drain;

        // ---------------- Test 7: +/-2 % bit time ----------------
        next_test("T7 +2% bit time");
        for (k = 0; k < 20; k = k + 1) begin
            parity_en  = (k >= 10);
            parity_odd = 1'b0;
            rnd = $random(seed);
            fast_drive_chk(rnd, 1'b0, 1'b1, FAST_BIT * 1.02);
        end
        fast_drain;
        next_test("T7 -2% bit time");
        for (k = 0; k < 20; k = k + 1) begin
            parity_en  = (k >= 10);
            parity_odd = 1'b1;
            rnd = $random(seed);
            fast_drive_chk(rnd, 1'b0, 1'b1, FAST_BIT * 0.98);
        end
        fast_drain;
        parity_en  = 1'b0;
        parity_odd = 1'b0;
        fast_loop  = 1'b1;

        // ---------------- Test 8: tx_start while busy ----------------
        next_test("T8 start while busy");
        d0 = f_done_cnt;
        fast_send(8'hA5, 1'b1);
        #(3 * FAST_BIT);
        check(fast_tx_busy === 1'b1, "busy during frame");
        @(negedge clk);
        fast_tx_data  = 8'h3C;          // must not disturb current frame
        fast_tx_start = 1'b1;
        @(negedge clk);
        fast_tx_start = 1'b0;
        check(fast_tx_busy === 1'b1, "still busy after extra tx_start");
        #(6.5 * FAST_BIT);              // now ~9.5 bits in: inside the stop bit
        @(negedge clk);
        fast_tx_data  = 8'hC3;
        fast_tx_start = 1'b1;
        @(negedge clk);
        fast_tx_start = 1'b0;
        check(fast_tx_busy === 1'b1 && fast_tx === 1'b1,
              "tx_start in stop bit ignored, still busy");
        fast_drain;
        #(12 * FAST_BIT);               // an extra frame would show up here
        check(f_done_cnt == d0 + 1, "exactly one tx_done");
        check(fast_tx === 1'b1 && fast_tx_busy === 1'b0, "idle after frame");

        // ---------------- Test 9: reset mid-frame ----------------
        next_test("T9 reset mid-frame");
        fast_send(8'h77, 1'b0);         // this frame will be aborted
        #(5 * FAST_BIT);
        @(negedge clk);
        rst_n = 1'b0;
        repeat (2) @(negedge clk);
        check(fast_tx === 1'b1 && fast_tx_busy === 1'b0 && fast_rx_valid === 1'b0,
              "outputs idle while in reset");
        repeat (8) @(negedge clk);
        rst_n = 1'b1;
        repeat (5) @(negedge clk);
        check(fast_tx === 1'b1 && fast_tx_busy === 1'b0, "idle after reset");
        v0 = f_valid_cnt;
        #(12 * FAST_BIT);
        check(f_valid_cnt == v0, "no frame from aborted transfer");
        f_done_cnt = 0;
        f_sent     = 0;
        fast_send(8'h81, 1'b1);
        fast_send(8'h18, 1'b1);
        fast_drain;
        check(f_done_cnt == f_sent, "T9 tx_done count after reset");

        // ---------------- Test 10: real 115200 baud ----------------
        next_test("T10 115200 loopback");
        @(negedge clk);
        real_clk_en = 1'b1;
        repeat (5) @(negedge clk);      // reset synchronizer releases
        real_send(8'h55);
        real_send(8'hA3);
        real_send(8'h0F);
        real_drain;
        check(r_done_cnt == r_sent, "T10 tx_done count");

        next_test("T10 115200 driver");
        real_loop = 1'b0;
        real_expect(8'hC9, 1'b0, 1'b0);
        drive_frame(1'b1, 8'hC9, 1'b0, 1'b1, REAL_BIT);
        parity_en = 1'b1;
        real_expect(8'h36, 1'b0, 1'b0);
        drive_frame(1'b1, 8'h36, 1'b0, 1'b1, REAL_BIT);
        real_drain;
        parity_en = 1'b0;
        real_loop = 1'b1;

        // ---------------- Summary ----------------
        next_test("end");
        check(f_rd == f_wr, "fast: all expected frames received");
        check(r_rd == r_wr, "real: all expected frames received");
        tb_pass = (n_fail == 0);
        tb_done = 1'b1;
        #(10 * CLK_PERIOD);      // let the flags show in the waveform
        if (n_fail == 0)
            $display("RESULT: PASS (%0d/%0d checks)", n_pass, n_pass);
        else
            $display("RESULT: FAIL (%0d/%0d checks passed, %0d failed - see FAIL lines above)",
                     n_pass, n_pass + n_fail, n_fail);
        $finish;
    end

endmodule
