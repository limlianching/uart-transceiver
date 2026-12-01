# UART Transceiver: RTL to GDSII on SkyWater sky130

**Lim Lian Ching** · solo project · Electrical Engineering, Universiti Malaya · 2026

A parameterized UART transceiver (8 data bits, 1 stop bit, runtime-selectable even/odd parity, 16x oversampling), written in Verilog-2001, verified with a self-checking testbench on ChipInventor (Icarus Verilog), and taken through RTL-to-GDSII with OpenLane v1.1.1 on the sky130A PDK.

| Item | Value |
|---|---|
| Clock | 50 MHz (20 ns), single clock domain |
| Baud | 115200 (divisor 27, actual 115,741 baud, +0.47 %) |
| Frame | start + 8 data (LSB first) + optional parity + 1 stop |
| Oversampling | 16x, mid-bit sampling |
| Tools | ChipInventor cloud EDA: Icarus Verilog (sim), OpenLane v1.1.1 + Yosys (implementation) |

## Files

| File | Content |
|---|---|
| `hdl.v` | All RTL in one file: `uart_baud_gen`, `uart_tx`, `uart_rx`, `uart_top` (top module) |
| `simulate.v` | Self-checking testbench (`module testbench`) |
| `config.json` | OpenLane configuration (`DESIGN_NAME = uart_top`) |
| `colab/uart_openlane.ipynb` | Google Colab notebook that installs OpenLane + sky130 and runs the full RTL-to-GDSII flow |
| `results/simulation.log` | Simulation output from ChipInventor (`RESULT: PASS (396/396 checks)`) |
| `results/waveform.png`, `results/simulation_log.png` | Waveform and log screenshots |

Each module in `hdl.v` is self-contained (no `include files and no shared defines).

## Architecture

```
            +-----------------------------------------------------------+
 rst_n ---->| reset sync (async assert, sync release) --> w_rst_n       |
            |                                                           |
   clk ---->| uart_baud_gen --- o_tick (1 cycle every 27 clk) ---+     |
            |                                                    |     |
 tx_data -->|                                                    v     |
 tx_start ->| uart_tx  FSM: IDLE > START > DATA x8 > [PARITY] > STOP --> tx
            |          tx_busy, tx_done                                 |
            |                                                    |     |
      rx -->| 2-FF sync -> uart_rx FSM: IDLE > START(check@8) > DATA x8 |
            |              > [PARITY] > STOP --> rx_data, rx_valid,     |
            |                                    framing/parity_error   |
 parity_en, parity_odd --> both TX and RX (latched at frame start)      |
            +-----------------------------------------------------------+
```

### Key design decisions

**Baud generator**
- The divisor is computed at elaboration as `round(CLK_FREQ / (BAUD_RATE*16))` using integer rounding `(a + b/2)/b`. Changing a parameter retargets the design with no hand-computed constants.
- The output is a one-cycle **clock enable**, not a divided clock. Every flop stays on `clk`, so there is a single clock domain, and CTS and STA stay simple.
- TX and RX share one tick to save area. The cost is up to one tick (1/16 bit) of RX phase uncertainty, well inside the ±8-tick sampling window.

**Transmitter**
- `tx` comes straight from a flop (`r_tx`), so the serial line cannot glitch.
- `tx_data` and the parity settings are latched when `tx_start` is accepted, so the user may change them mid-frame.
- Parity is `^data` (even) XOR `parity_odd`, which needs one XOR tree.

**Receiver**
- `rx` is asynchronous, so it passes through two flops before any logic uses it. The flops reset to 1 (the idle level). This guards against metastability and against a false start bit at reset release.
- Start-bit validation: after a 1→0 edge the receiver re-checks the line at tick 8, the middle of the start bit. Pulses shorter than about half a bit are rejected as glitches.
- The frame ends at the **middle** of the stop bit. The half-bit of slack lets the receiver catch back-to-back frames from a transmitter that is a few percent fast.
- Start detection triggers on an edge, not a level. After a framing error with the line held low (a break), no false frames are produced.

**Top level**
- A 2-flop **reset synchronizer** (asynchronous assert, synchronous release) makes every flop leave reset on the same clock edge, so STA can time recovery and removal.
- Every block drives a top-level output, so synthesis cannot remove logic.

## Verification

`simulate.v` instantiates two DUTs. The fast one (`BAUD_RATE = 781250`, divisor 4) runs the bulk tests. The second one runs at the real 115200 baud. Checking is fully automatic:

- **RX scoreboard**: every `rx_valid` is compared (data, framing_error, parity_error) against an expected queue. An unexpected `rx_valid` is a failure.
- **Independent TX monitor**: samples the `tx` pin at mid-bit with its own timing, so TX is not checked only against my own RX.
- **Independent RX driver**: `drive_frame()` drives `rx` from a bit-timing model at the nominal baud and can inject errors.
- **Other checks**: tx_done count against frames sent, error flags never pulsing without rx_valid, a global timeout, and `testbench.vcd`.

| # | Test | Result |
|---|---|---|
| 0 | Baud tick period (4 and 27 cycles) | PASS |
| 1 | Directed 00 FF 55 AA 01 80, loopback and driver | PASS |
| 2 | 50 random bytes back-to-back, no parity | PASS |
| 3 | 50 random with even parity, 50 random with odd parity | PASS |
| 4 | Wrong parity injected (even and odd) | PASS: parity_error pulses with rx_valid |
| 5 | Stop bit forced to 0 (with and without parity) | PASS: framing_error pulses, recovery frame OK |
| 6 | Glitches of 0.25 bit, 0.40 bit and 1 clock | PASS: no rx_valid |
| 7 | Driver at +2 % and −2 % bit time (with and without parity) | PASS |
| 8 | tx_start pulsed during data bits and during the stop bit | PASS: ignored, frame unharmed, one tx_done |
| 9 | Reset asserted mid-frame | PASS: idle, no ghost frame, next frames correct |
| 10 | 115200 baud: 3 loopback + 2 driver frames | PASS |

**Result on ChipInventor: `RESULT: PASS (396/396 checks)`**, about 3.4 ms of simulated time.

![Simulation waveform](results/waveform.png)

Notes on the testbench:
- The random count is 50 per mode to fit ChipInventor's simulation time limit. The corner cases (all-0, all-1, errors, glitches, ±2 %, reset) are covered by directed tests. A local run with 200 per mode also passed (1296/1296).
- The 115200 DUT's clock is gated off between T0 and T10 to save simulation time.
- The waveform dump is paused during T2/T3, so `testbench.vcd` stays about 3 MB.
- `tb_done` and `tb_pass` flags show the result directly in the waveform.

**Testbench self-test (mutation testing).** To show the testbench can actually fail, 11 bugs were injected into the RTL one at a time, and all 11 were caught: swapped parity polarity, missing framing check, missing glitch check, MSB-first receive, missing parity check, early sampling point, wrong baud divisor, broken synchronizer, TX resetting low, tx_start accepted in the stop bit, and tx_data re-latched mid-frame.

### Run locally

```bash
iverilog -g2005 -Wall -o sim.vvp hdl.v simulate.v
vvp -n sim.vvp              # prints progress lines, then RESULT: PASS (396/396 checks)
gtkwave testbench.vcd       # optional
```

## Physical design (OpenLane v1.1.1, sky130A)

Config: `DIE_AREA 0 0 300 300`, `CLOCK_PERIOD 20.0`, `PL_TARGET_DENSITY 0.5`, PDN pitch 90 µm.

**Status:** the flow is set up in `colab/uart_openlane.ipynb`; the table below is filled in after that run (_TBD_ = not run yet).

| Metric | Value |
|---|---|
| Flow status | _TBD_ |
| Flip-flops in netlist (RTL declares 66) | _TBD_ |
| synth_cell_count | _TBD_ |
| Die area | 300 µm × 300 µm = 0.09 mm² |
| Final utilization | _TBD_ |
| WNS / TNS (setup, 20 ns) | _TBD_ |
| Suggested clock frequency | _TBD_ |
| Magic DRC violations | _TBD_ |
| KLayout DRC violations | _TBD_ |
| LVS errors | _TBD_ |
| Antenna violations | _TBD_ |

_Layout screenshot: TBD_

### Flip-flop budget (to check that synthesis kept the logic)

| Block | Flops |
|---|---|
| Reset synchronizer | 2 |
| uart_baud_gen (5-bit counter + tick) | 6 |
| uart_tx (state 3, tick 4, bit 3, shift 8, parity 2, tx/busy/done 3) | 23 |
| uart_rx (sync 3, state 3, tick 4, bit 3, shift 8, parity 3, data 8, flags 3) | 35 |
| **Total** | **66** |

Pre-check with Yosys 0.50 (`synth -flatten -top uart_top; check -assert`): **66 flip-flops, 0 latches, 0 warnings, 312 generic cells**, which matches the RTL exactly. A count far below 66 in the OpenLane netlist would mean logic was removed.

## Assumptions

1. A **reset synchronizer** was added in `uart_top`. rst_n still asserts asynchronously, but the internal reset releases 2 cycles after rst_n rises.
2. `tx_busy` rises on the clock edge that accepts `tx_start`. `tx_done` rises in the same cycle that `tx_busy` falls.
3. The start bit can be up to 1/16 bit short, because the shared tick is not phase-aligned to `tx_start`. The receiver re-synchronizes on every start edge, so this has no effect.
4. Parity settings are latched at frame start in both TX and RX.
5. `rx_data` holds its value until the next frame (it is only meaningful while `rx_valid` is high).
6. `$clog2` is used for counter widths. It is IEEE 1364-2005, but both Icarus and Yosys support it.
