# 1-D Full Convolution Macro on the Basys 3 (Distributed Arithmetic, No DSP)

ELEC 4320 Final Project, Group 8 (Chow Yuet Hey, Li Sin Hang)

A 1-D full convolution macro for **128 unsigned 16-bit samples** and a **user-programmable 6-tap, 16-bit kernel**, implemented on the Digilent Basys 3 (Artix-7 `xc7a35tcpg236-1`). It uses **distributed arithmetic (DA)** with **no DSP slices**, produces **133 outputs of 35 bits**, and closes timing at a **333.33 MHz (3.000 ns)** core clock.

## Key results

| Item | Value |
|---|---|
| Core clock | 333.33 MHz (3.000 ns), MMCM VCO 1000 MHz / 3.000 |
| Worst setup slack | +0.004 ns (setup, hold and pulse width all met) |
| First-sample to first-valid-output latency | 10 cycles |
| Throughput | One 35-bit output per clock once the pipeline is full |
| DSP slices | 0 |
| Resources | 1133 LUTs (571 as LUT-RAM), 1517 registers, 450 slices, 1 BRAM tile |
| Verification | 133/133 outputs match the reference in all five core test modes; board-level testbench passes |
| Tools | Vivado 2024.1, Verilog |

## Convolution definition

```
C[n] = sum_{j=0..5} K[j] * x[n-5+j],   n = 0 .. 132
x[i] = 0 for i < 0 or i > 127
```

The kernel is not reversed: K0 multiplies the oldest sample in the window and K5 the newest. N = 128 inputs and M = 6 taps give N + M - 1 = 133 outputs. The worst case 6 x 65535^2 is below 2^35, so results fit in 35 bits.

## Arithmetic structure (distributed arithmetic)

A direct form needs six 16x16 multipliers and a six-input adder, which is large and slow. DA removes the multipliers:

1. Split each sample into bits: `x = sum_p 2^p * x[p]`, p = 0..15.
2. Swap the order of the sums: `C = sum_p 2^p * ( sum_j K[j] * x_j[p] )`.
3. The inner sum depends only on one bit from each of the six window samples, so it takes one of 2^6 = 64 values. Precompute these in a table: `T[a] = sum of K[j] for every j where a[j] = 1`.
4. For each bit plane p, form the 6-bit address `a_p = {x5[p], x4[p], x3[p], x2[p], x1[p], x0[p]}` and look up `T[a_p]`.
5. Combine the 16 look-ups with binary weights: `C = sum_p 2^p * T[a_p]`.

Implementation choices:

- 64 table entries, each 19 bits wide (at most 6 x 65535).
- 16 identical copies of the table in LUT-RAM, so all 16 bit planes are read in parallel.
- The table is filled from the six kernel registers, one entry per clock.
- A 5-stage registered adder tree combines the 16 weighted look-ups into one 35-bit result. The last 35-bit addition is split into two stages to keep the carry chain at 27 bits or fewer.

## Core data path and latency

```
input ROM (128x16 BRAM) -> window (6 x 16-bit) -> bit-plane address (96-bit)
   -> 16 LUT-RAM tables -> 5-stage adder tree -> result RAM (133 x 35)
```

| Cycle | Pipeline stage | Register |
|---|---|---|
| 1 | ROM read | `rom_q` |
| 2 | BRAM output register | `rom_q2` |
| 3 | Sample window | `w[5]` |
| 4 | Bit-plane address | `raddr` |
| 5 | DA table lookup | `e` |
| 6 to 10 | 5-level adder tree | `sum` |

A valid bit travels with the data (`vsh[6] = vld_out`), so the first valid output appears at cycle 10. "Latency" in this project means first issued sample to first valid output. A full run from `start` to `done` takes about 214 cycles, which includes the 64-entry table fill and the 133 issue cycles.

## Core module: `conv_top.v`

Core FSM, three states:

- **IDLE:** kernel registers `kr[0..5]` can be written (`k_we`); waits for `start`. A reset forces IDLE from any state.
- **FILL:** `da_table_fill` computes the 64 entries, one per clock, and writes them into all 16 tables. `fill_done` moves the FSM to RUN.
- **RUN:** `idx` issues sample indices 0 to 132. Indices 128 to 132 insert zeros so the window flushes and the partial-overlap outputs are produced. `wr_cnt` counts stored results. At 133 the FSM returns to IDLE and pulses `done` one clock late, so the last result is already stored.

Details:

- Input ROM: 128x16 block RAM, with a dedicated address register `rom_addr` and the BRAM output register.
- End tests `idx_last` and `wr_full` are single AND gates, because the counters stop at 132 and 133.
- Result store: `wr_cnt` addresses a 133x35 memory; data and address are registered once more before the write.

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk` | in | 1 | Fast clock |
| `rst` | in | 1 | Synchronous reset to IDLE |
| `k_we`, `k_idx`, `k_val` | in | 1 / 3 / 16 | Kernel write |
| `start` | in | 1 | Begin fill and run |
| `busy` | out | 1 | FILL or RUN |
| `done` | out | 1 | Last result stored |
| `res_addr` | in | 8 | Output index 0 to 132 |
| `res_data` | out | 35 | `C[res_addr]` |

## Board-level modules and clock domains

- **Fast domain (333.33 MHz):** convolution core and result copier.
- **UI domain (100 MHz):** switches, buttons, kernel entry, result viewer, 7-segment display, LEDs.
- **Crossings:** toggle events through 3-flop `ASYNC_REG` synchronizers; `busy` and `done` return through 2-flop synchronizers.
- **Result mirror:** a dual-clock RAM, so the display never reads the core memory.
- **Reset:** MMCM `locked` releases a reset synchronizer in the fast domain.

`basys3_top.v` contains three small FSMs:

- **(A) Kernel entry (100 MHz):** each store press saves the switch value as the next coefficient (0 to 5). Stores are ignored while the core is busy. After the 6th, the FSM waits 10 clocks so the last kernel write reaches the core, then toggles `start_tgl`.
- **(B) Result copier (333 MHz):** after the core's `done`, for each result it waits 3 clocks for the memory read, writes the word into the mirror and increments the address. After address 132 it raises a done flag.
- **(C) Result viewer (100 MHz):** shows the switch value until results are ready, then a 16-bit slice of the selected output. BTNR/BTNL step the index, BTND cycles the slice, BTNC returns to input mode, BTNU resets everything.

## File guide

| File | Layer | What it does |
|---|---|---|
| `da_table_fill.v` | Arithmetic | Computes the 64 table entries from the six kernel values, one 19-bit entry per clock |
| `da_tables.v` | Arithmetic | 16 copies of the 64-entry table in LUT-RAM, read in parallel (plane p uses `raddr[6p +: 6]`) |
| `da_adder_tree.v` | Arithmetic | Weighted sum of the 16 look-ups into one 35-bit result in 5 stages |
| `conv_top.v` | Core | FSM, kernel registers, input ROM, window, bit-plane address, result memory, valid pipeline |
| `clk_gen.v` | Board | MMCM: 100 MHz in, 333.33 MHz out, `locked` flag |
| `button_cond.v` | Board | Synchronize, debounce (10 ms), one-clock pulse |
| `kernel_ctrl.v` | Board | Stores the six switch values and triggers the run; toggle events cross to the fast domain |
| `res_mirror.v` | Board | Dual-clock RAM copy of the 133 results (fast write, 100 MHz read, 1-cycle latency) |
| `seg7_hex.v` | Board | Active-low 4-digit 7-segment hex driver |
| `basys3_top.v` | Board | Top level: clock crossings, result copier, result viewer, LED and display wiring |
| `tb_conv_top.v` | Verification | Core self-checking testbench, five test modes, prints latency |
| `tb_basys3_top.v` | Verification | Full-board self-checking testbench, user-like button sequence |
| `input.mem` | Data | 128 hex input samples (0x008B ... 0xFFFF) loaded into the ROM |
| `expected_outputs.csv` / `result.txt` | Verification | Reference outputs for the independent Python cross-check |
| Basys 3 master XDC | Constraints | Pins for clock, 16 switches, 5 buttons, 16 LEDs, 7-segment; 100 MHz `create_clock`; generated clock `clk_u` from the MMCM |

## Using the board

Inputs: SW15..SW0 set the 16-bit kernel value; BTNC stores it as K0..K5 (the 6th store starts the run); BTNU resets; BTNR/BTNL change output index n (0 to 132, wraps); BTND chooses the slice.

Display and LEDs:

- 7-segment shows the switch value, then after `done` one slice of `C[n]`.
- Slice 0 = bits 15:0, slice 1 = bits 31:16, slice 2 = bits 34:32 (shown as `000x`).
- LD7..LD0 = n, LD9..LD8 = slice, LD12..LD10 = kernels stored, LD13 / LD14 / LD15 = results shown / busy / done.

Demo kernel K0..K5 = `D505, 8DD1, 4D01, 7BF3, 787A, 3F82`, with the first outputs below.

| n | Full 35-bit value | Slice 0 | Slice 1 | Slice 2 |
|---|---|---|---|---|
| 0 | `0_3F81_C07E` | C07E | 3F81 | 0000 |
| 1 | `0_9C9F_CEF6` | CEF6 | 9C9F | 0000 |
| 2 | `0_F657_EEA1` | EEA1 | F657 | 0000 |
| 3 | `1_2C9A_A9BF` | A9BF | 2C9A | 0001 |

## Build and simulate

1. Create a Vivado 2024.1 project for `xc7a35tcpg236-1` and add all `.v` files, `input.mem` and the XDC.
2. Set `basys3_top` as the top module for synthesis and implementation.
3. Run `tb_conv_top` and `tb_basys3_top` as behavioural simulations; both self-check and report the error count (expected 0).
4. Generate the bitstream and program the board.

## Timing optimization summary

1. Dedicated BRAM address register; `idx` cleared outside RUN.
2. Single-bit end tests (`idx[7]&idx[2]`, `wr_cnt[7]&[2]&[0]`).
3. Second ROM register (BRAM output register), +1 cycle.
4. Registered bit-plane address and window clear, +1 cycle.
5. Final 35-bit addition split into two stages, +1 cycle.
6. Registered result write and delayed `done`.
7. MMCM 1000 MHz VCO / 3.000, BANDWIDTH HIGH.
8. Vivado directives (retiming, Explore, ExtraTimingOpt, AggressiveExplore physopt): WNS -0.120 ns to +0.004 ns.


