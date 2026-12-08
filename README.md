# CNN Feature-Extraction Accelerator (SystemVerilog)

A synthesizable hardware accelerator for one convolutional-neural-network
feature-extraction layer: **4×4 convolution → LeakyReLU → 2×2 average pooling →
saturate and bias to 8 bits**, for 8 kernels over a 32×32 image. The design
pulls its inputs from an external DRAM over an 8-bit burst interface, computes
one pooled output per clock cycle, and writes the results back to DRAM while
it is still computing.

Written in SystemVerilog and synthesized with Synopsys Design Compiler on the
NanGate 45 nm open cell library.

---

## Result

| Metric | Value |
|---|---|
| Clock period | 9.5 ns (about 105 MHz), slow corner |
| Setup slack | 0.00 ns (met) |
| Hold slack | 0.03 ns (met, fast corner) |
| Area | 199,991 µm² |
| Latency, full layer | 3,107 cycles (29.5 µs) |
| Output accuracy | 1,920 of 1,920 output bytes match the reference model |

**The design runs at the speed of its memory bus.** One layer has to move
144 words in and 240 words out, each 8 beats on the 8-bit DRAM bus, so no
design can finish in fewer than 384 × 8 = 3,072 cycles. This one finishes in
3,107, within 1.2 % of that bound. It gets there by keeping the bus busy on every cycle:
computation overlaps with output writes, and the datapath is wide enough
(64 multipliers) that compute is never the bottleneck.

The timing and simulation logs are in `synthesis/reports/`.

---

## What it computes

Inputs, all signed 8-bit:

- 8 kernels of 4×4 weights (128 bytes)
- a 32×32 image (1,024 bytes)

For each kernel, the layer produces a 15×15 output map:

1. **Convolution:** 4×4 window, stride 1, giving a 29×29 map of 20-bit sums.
2. **LeakyReLU:** negative values are divided by 4, rounding toward zero.
3. **Average pooling:** 2×2 windows, stride 2, rounding toward zero. Windows
   that run past the edge of the 29×29 map use zeros for the missing values.
4. **Clip and bias:** saturate to the signed 8-bit range, then add 128 to give
   an unsigned byte.

That is 8 × 15 × 15 = 1,800 output bytes. Each 15-byte row is written as two
64-bit words, 8 bytes plus 7 bytes and one zero pad byte, for 240 words in all.

---

## Interface

| Signal | Dir | Width | Description |
|---|---|---|---|
| `clk` | in | 1 | Clock |
| `reset_n` | in | 1 | Synchronous active-low reset |
| `start` | in | 1 | Begin one layer; accepted while `ready` is high |
| `ready` | out | 1 | High when idle; drops while the layer runs |
| `CMD` | out | 2 | DRAM command: `00` idle, `01` read, `10` write |
| `addr` | out | 32 | DRAM word address for the command |
| `dout` | in | 8 | Read data from DRAM, one byte per beat |
| `din` | out | 8 | Write data to DRAM, one byte per beat |
| `oe` | out | 1 | High while the design drives write data |

Every command moves one 64-bit word as a burst of 8 one-byte beats. Read data
returns 5 cycles after a read command, and write data must follow 4 cycles
after a write command.

DRAM memory map:

| Address | Contents |
|---|---|
| `0x000`–`0x07F` | Kernels, 16 words |
| `0x100`–`0x4FF` | Image, 128 words |
| `0x600`–`0xD7F` | Output, 240 words |

---

## Architecture

```
                       ┌──────────────────────────── control ────────────────────────────┐
                       │  main FSM: IDLE → READ_KERNELS → READ_IMAGE → PROCESS → DRAIN   │
                       │  sequencer: (kernel, row, col) one pooled output per cycle      │
                       └─────────────────────────────────────────────────────────────────┘
 DRAM ─dout─► byte_capture ─► storage ─► operand_feed ─► 4× convolution ─► 4× LeakyReLU
 (8-bit)                     kernels +    5×5 patch +      16 multipliers each │
                             image regs   kernel regs      (adder tree)        ▼
 DRAM ◄─din── bus_controller_data ◄── write_packer ◄── clip_and_bias ◄── average_pooling
                    ▲                   (stall)
 DRAM ◄─CMD/addr─ bus_controller_cmd
```

**Bus control.** `bus_controller_cmd` issues one command every 8 cycles, so
back-to-back bursts keep the data bus fully occupied. It reads the 16 kernel
words and 128 image words first, then issues a write whenever the write
packer has a finished output word. `bus_controller_data` delays each command
through a shift register to line up with the DRAM's read and write latency,
captures read bytes into 64-bit words (`byte_capture`), and shifts write
words out one byte per beat. A one-word write buffer lets the next output
word be assembled while the previous one is on the bus.

**Storage.** All 128 kernel bytes and 1,024 image bytes are held in registers,
so any 5×5 image patch can be read in a single cycle. Patch reads beyond the
image border return zero.

**Datapath.** Each pooled output needs four neighboring convolution results.
`operand_feed` registers a 5×5 image patch and a 4×4 kernel, then splits the
patch into four overlapping 4×4 windows for four parallel `convolution` units.
Each unit does 16 signed 8×8 multiplies, sums them in a 4-level adder tree,
and registers the 20-bit result. The four results then go through LeakyReLU,
are averaged, registered, and clipped to one output byte. The datapath has
three register stages and produces one byte per cycle.

**Sequencing and backpressure.** The `sequencer` walks the outputs kernel by
kernel, row by row, matching the order they are stored in DRAM, and tracks
which pipeline stages hold valid data. `write_packer` packs output bytes into
64-bit words (8 bytes, then 7 plus padding at the end of each row). When a
word is ready but the write buffer is still full, it raises `stall`, which
freezes the sequencer and every pipeline register until the bus catches up.
The datapath makes one byte per cycle, but each 15-byte row takes 16 bytes
of bus time because of its pad byte, so the bus falls slightly behind. The
stall keeps the two in step without losing data.

**Critical path.** The slowest path runs from the patch register through one
8×8 multiplier and the adder tree into the convolution register. Holding the
whole image in flip-flops dominates the area. A line buffer holding only the
rows in use, or an SRAM macro, would cut area substantially at the cost of
more complex addressing.

---

## Verification

The design was verified in Siemens Questa against a provided self-checking
testbench and reference model. The testbench loads test images and kernels
into a DRAM model, runs the design, and compares every output byte and word
with the expected result. It also checks that the design never touches an
address outside the memory map. The recorded run in
`synthesis/reports/sim_result_test0.log` matches all 1,920 output bytes and
240 output words with no out-of-range accesses.

The testbench, DRAM model and test vectors were course-provided (and partly
encrypted), so they are not included here. That means this repository has the
RTL and results but cannot be simulated on its own. An open testbench
(cocotb or SystemVerilog with Verilator or Icarus) would be the natural
next step.

---

## Repository layout

```
rtl/dut.sv                                 Complete design: top level and all submodules
synthesis/reports/timing_max_slow.rpt      Setup timing, slow corner
synthesis/reports/timing_max_slow_holdfixed_tut1.rpt   Setup timing after hold fixing
synthesis/reports/timing_min_fast_holdcheck_tut1.rpt   Hold timing, fast corner
synthesis/reports/sim_result_test0.log     Simulation result summary
```

---

## Notes

**AI assistance.** Parts of the RTL were written with help from Claude, an AI
assistant: the controller and datapath signal declarations and the main FSM
in the top-level `dut` module; the `sequencer`, `load_strobes`, `storage` and
`write_packer` modules; and the multiplier and adder tree inside
`convolution`. The bus controllers (`bus_controller_cmd`,
`bus_controller_data`, `byte_capture`), `operand_feed`, `LeakyReLU`,
`average_pooling`, `clip_and_bias`, the top-level wiring, verification and
synthesis are my own work.

Developed as coursework for ECE 564 (Fall 2026) at NC State University. If you
are currently enrolled in this course, submitting this work as your own is an
academic integrity violation.
