# nx68

A performance-optimized 68000 CPU core in Verilog.

nx68 runs the complete MC68000 instruction set and exception model. Its
pipeline executes register instructions in a single cycle, and compiled C
code averages 2.3 cycles per instruction, where a 68000 needs about 13. On
an Artix-7 it takes about 4,200 LUTs and runs at 65 MHz, about 25 DMIPS.

- **Complete 68000:** every instruction, every exception with its full
  frame, trace, interrupts with a non-maskable level 7, and the halt on a
  double bus fault.
- **Fast:** pipelined, with fetch, decode and execute overlapping. A
  single-cycle barrel shifter and a DSP multiplier keep shifts and
  multiplies short.
- **Small and portable:** plain Verilog-2005, vendor-free, no microcode,
  no block RAM.
- **Three ways to connect:** separate instruction and data ports, two
  Wishbone masters, or a 68000 bus with FX68K's port list, at full speed or
  at the speed of a real 68000.
- **Verified against the 68000:** it passes all tests of the
  SingleStepTests suite and runs random programs instruction by
  instruction in step with the Musashi emulator.

## Performance

| Instruction | Cycles |
|---|---:|
| Register MOVE, ADD, SUB, CMP, AND, OR; MOVEQ, ADDQ, NOP | 1 |
| Shift or rotate, immediate / register count | 1 / 2 |
| MOVE.W or MOVE.L to or from memory | 3 |
| Bcc not taken / BRA taken | 1 / 3 |
| JSR + RTS | 12 |
| MOVEM.L of four registers | 12 |
| MULU.W, MULS.W | 4 |
| DIVU.W | 12 |

Cycles with a single-cycle memory. Memory instructions were measured back to back,
their slowest case; in mixed code their accesses overlap with other work.

Eight C workloads compiled with `gcc -O2 -m68000` (CRC-32, memory copy,
sorting, strings, matrix multiplication, linked lists, function calls,
integer to text) average **2.32 cycles per instruction**.

Dhrystone 2.1 (gcc -O2, -fno-inline): 0.39 DMIPS/MHz, four to five times a
68000 per clock.

Vivado 2024.2, Artix-7 `xc7a35tcsg324-1`, after place and route:

| | LUT | Flip-flops | DSP | Fmax |
|---|---:|---:|---:|---:|
| `nx68_core` | 4,170 | 1,317 | 1 | 64.6 MHz |
| `nx68_core`, no DSP (`FAST_MUL = 0`) | 4,242 | 1,371 | 0 | 64.4 MHz |
| `nx68_legacy`, 68000 bus | 4,383 | 1,552 | 1 | 63.7 MHz |

## Using the core

The top module is `nx68_core`; its source files are listed in
`rtl/nx68_core.f`, with `rtl/` as include directory.

| Port | Signals |
|---|---|
| Instruction fetch | `fetch_req`, `fetch_addr[23:0]`, `fetch_data[15:0]`, `fetch_ack`, `fetch_err` |
| Data | `data_req`, `data_start`, `data_rw`, `data_addr[23:0]`, `data_wdata[15:0]`, `data_size[1:0]`, `data_ack`, `data_rdata[15:0]` |
| Function codes, lock | `fetch_fc[2:0]`, `data_fc[2:0]`, `data_lock` (TAS) |
| Interrupts, bus error | `ipl_n[2:0]`, `berr_n` |
| Reset output, halt | `reset_out`, `halted` |
| Status | `sr[15:0]` |
| Debug | `dbg_*`, for testbenches; leave them unconnected |

The system provides:

- One clock and a reset whose release is synchronous to it. Every input
  except `ipl_n` is synchronous to the clock.
- Memory that answers from a register, one cycle after a request at the
  earliest. A dual-port block RAM gives the cycle counts above.
- The reset vectors at addresses 0 and 4, read through the data port.
- An answer to every fetch: a fetch that is never acknowledged stalls the
  core.

How the ports work:

- Fetch requests are pipelined: one per cycle, up to two outstanding,
  answered in order.
- A data transaction starts when `data_req` rises or its address, direction
  or size changes, and ends with `data_ack`; `data_start` marks the first
  cycle. A long word is two word transactions.
- `berr_n` instead of `data_ack` is a bus error. `halted` rises when a
  double bus fault stops the core, until reset.

Parameters:

| Parameter | Default | Meaning |
|---|---:|---|
| `FAST_MUL` | 1 | 1: one DSP block, MULU/MULS in 4 cycles. 0: no DSP, 11 cycles |
| `ENABLE_BCD` | 1 | 0: no BCD logic; ABCD, SBCD and NBCD take the illegal-instruction exception |
| `RF_FF` | 0 | 1: registers in flip-flops instead of distributed RAM, for ASICs and FPGAs without it |
| `IACK` | 0 | 1: interrupts read their vector in an acknowledge cycle (`data_fc` = 7); 0: autovectors |
| `FETCH_MAXOUT` | 2 | 1: one fetch in flight, for a memory shared by fetches and data |
| `FETCH_DEPTH` | 4 | fetch queue size, 2 to 4 words |
| `FETCH_BERR` | 0 | 1: `fetch_err` is a bus error on the fetched word |

### Wishbone interface: `nx68_wb`

`nx68_wb` puts the core on two Wishbone masters: `ibus` for instruction
fetches and `dbus` for data. The buses are B4 pipelined by default, or
classic with `CLASSIC = 1` for B3.
Its files are those of `rtl/nx68_core.f` and `rtl/nx68_wb.f`.

| Bus | Signals |
|---|---|
| `ibus` | `ibus_cyc`, `ibus_stb`, `ibus_adr[23:1]`, `ibus_sel[1:0]`, `ibus_dat_r[15:0]`, `ibus_ack`, `ibus_err`, `ibus_stall`, `ibus_fault` |
| `dbus` | `dbus_cyc`, `dbus_stb`, `dbus_we`, `dbus_adr[23:1]`, `dbus_sel[1:0]`, `dbus_dat_w[15:0]`, `dbus_dat_r[15:0]`, `dbus_ack`, `dbus_err`, `dbus_stall` |

- Both buses are 16 bits wide, big-endian, with byte selects; every access
  is a single transfer.
- `dbus_err` is the 68000 bus error. `ibus_err` completes the fetch and sets
  `ibus_fault` until reset.
- `rst` is synchronous and active high. The other ports and the parameters
  are those of `nx68_core`.
- Slaves that answer in the next cycle give the cycle counts above. Classic
  slaves need `CLASSIC = 1`: a `stall = !ack` adapter in front of the
  pipelined buses does not work.
- There is no `LOCK`, so TAS is not indivisible against other bus masters.

### 68000 bus: `nx68_legacy`

`nx68_legacy` takes a 68000's place in a system. It has FX68K's ports,
with the same names and the same clock enables `enPhi1` and `enPhi2`, so
a design built around FX68K only changes the module name. `clk` must be at
least twice the 68000 clock. Its files are those of `rtl/nx68_core.f` and
`rtl/nx68_legacy.f`.

- **`PACE = 1`** runs at the speed of a real 68000: 86 % of instructions take
  exactly the 68000's clock count, the rest take its average, and C code
  runs within 1 % of a 68000. Software that times itself by the processor
  keeps working.
- **`PACE = 0`** runs as fast as the 68000 bus allows, about one and a half
  times a 68000.

Everything a 68000 bus has works: wait states, VPA and the 6800 cycle,
interrupt acknowledge with autovectors, bus arbitration, HALT, RESET and an
indivisible TAS.

## Differences from the 68000

nx68 is compatible instruction by instruction, not cycle by cycle:

- Instructions take fewer cycles. With `PACE = 1` they take about the
  68000's time, but bus cycles fall at different points.
- It fetches further ahead than a 68000 and does not see writes to the
  words it already holds. Code that rewrites the instructions right in
  front of it and runs into them without a branch runs the old ones.
- The PC stacked by a bus or address error is an approximation.
- CLR and MOVE from SR do not read their destination before writing it.
- TAS is indivisible on the 68000 bus, or where a system uses `data_lock`.
- An odd handler address in the vector table raises no address error.
- 68010 and later architectures are not supported.

## Verification

- **SingleStepTests:** 317,500 tests, one instruction each, generated with
  MAME's microcoded 68000. Registers, memory, exception frames, function
  codes and TAS's bus cycle are compared, and all tests pass. Three words
  of an address-error frame depend on the 68000's microcode timing and are
  left out.
- **Co-simulation:** random programs run on the core and on the Musashi
  emulator and are compared instruction by instruction, with interrupts,
  trace and random memory wait states. The core also runs every construct
  alone against the 68000's rules for trace, bus errors and double bus
  faults.
- **Unit and directed tests:** the decoder on all 65,536 opcodes, the
  shifter, multiplier and divider against exact arithmetic, interrupt
  timing and odd stack pointers.
- **The wrappers:** `nx68_wb` and `nx68_legacy` run the same suites with
  random bus stalls, wait states and other bus masters, under checkers of
  the Wishbone and 68000 bus rules.
- **Benchmarks:** the C workloads above, checked against a native build.
- **A real system:** an FPGA design booted Linux, with VGA, keyboard and
  sound.

The required tools are Icarus Verilog, Verilator, Python 3, GNU make, gcc and the
`m68k-linux-gnu` binutils and gcc; tested with Icarus Verilog 13,
Verilator 5.044, Python 3.12 and gcc 13 on Linux.

```sh
make check     # lint, unit and directed tests, part of the single-step suite, benchmarks
make regress   # everything
make help      # targets
```

`NX68_DEFS=-DNX68_WB` or `NX68_DEFS=-DNX68_LEGACY` runs the same tests on
a wrapper.

## Repository

| Directory | Contents |
|---|---|
| `rtl/` | The core and its wrappers |
| `tb/unit/`, `tb/directed/` | Unit and directed tests |
| `tb/step/` | The single-step suite and its vectors |
| `tb/cosim/` | Co-simulation, with Musashi |
| `tb/bench/` | Benchmarks |
| `tb/timing/` | A model of the 68000's instruction timing, for `PACE = 1` |
| `tb/common/` | What the testbenches share |

## License

Core design: [CERN-OHL-W-2.0](CERN-OHL-W-2.0.txt) or [GPL-2.0-or-later](COPYING), at your choice.

Testbenches, the Makefile and the scripts: [GPL-2.0-or-later](COPYING).

Third-party: the [SingleStepTests](https://github.com/SingleStepTests/m68000) and
[Musashi](https://github.com/kstenerud/Musashi), both MIT.
