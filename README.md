# UART Controller for BMC (`uart_fb`)

A fully synthesizable Universal Asynchronous Receiver-Transmitter (UART) controller designed for server Baseboard Management Controller (BMC) applications (such as serial debug consoles and Serial-Over-LAN).

**Current release: [v0.2.0](https://github.com/irsyadinexus/uart_fb/releases/tag/v0.2.0)** — exact programmed baud rate, 16-byte TX/RX FIFOs, frame-coherent configuration, per-bit error clear.

## Features

- **Runtime configurable frame format** (via control signals):
  - Baud rate: 1200 to 3.125M at 50 MHz (divisor = `CLK_FREQ / BAUD_RATE`; maximum rate is `CLK_FREQ / 16`)
  - Data bits: 5, 6, 7, 8
  - Parity: None, Even, Odd
  - Stop bits: 1, 1.5, 2
- **Full-duplex operation** with independent TX and RX paths
- **16-byte TX and RX FIFOs** (first-word-fall-through) with programmable watermark
  interrupts and live fill counts; TX writes do not wait unless the FIFO is full
- **16x oversampling receiver** with center-aligned bit sampling
- **4-cycle glitch filter** on start bit detection (noise immunity)
- **2-stage metastability synchronizer** on RXD input
- **Error detection & status**:
  - Framing error (stop bit sampled low)
  - Parity error (even/odd parity mismatch)
  - Overrun error (new byte received before previous byte acknowledged)
  - Break condition detection (line low $\ge 200$ oversample ticks / $\approx 12.5$ bit periods)
  - Sticky per-bit Write-1-to-Clear (W1C) error flags (`clr_errors[3:0]`: framing, parity, overrun, break)
- **Interrupt Controller**:
  - Maskable interrupt output (`irq`)
  - Configurable enables: `int_en_rx` (RX FIFO watermark), `int_en_tx` (TX FIFO watermark), `int_en_err` (any error flag)
- **APB4 slave wrapper** (`uart_apb.sv`):
  - 32-bit APB4 data bus, 12-bit address, `PSTRB`, `PPROT`, `PREADY`, `PSLVERR`
  - Byte-strobe writes, FIFO-buffered TX (no wait state until full), RX read side effect
  - 10-register map for data, status, interrupts, baud, format, error clear, and FIFO control
- **AXI4-Lite slave wrapper** (`uart_axi.sv`):
  - 32-bit AXI4-Lite, 12-bit address, `WSTRB`, `AWPROT`/`ARPROT`, `BRESP`/`RRESP`
  - Independent AW/W channels, FIFO-buffered TX (no wait state until full), RX read side effect
  - Same 10-register map as the APB4 wrapper
- **Simple host handshake** (`valid`/`ready`) underneath both wrappers

---

## Architecture

```
uart_apb (APB4) / uart_axi (AXI4-Lite)
└── uart_top
    ├── uart_baud_gen — Baud rate generation (Bresenham accumulator, 1x + 16x ticks)
    ├── uart_fifo     — First-word-fall-through byte queue (one TX, one RX, 16 deep)
    ├── uart_tx       — Transmitter FSM (tick-aligned, exactly 16 ticks per bit)
    ├── uart_rx       — Receiver FSM (glitch filter + 16x oversampling + per-bit W1C)
    ├── Config Shadows — Format/divisor latched at frame boundaries
    └── Interrupt Logic — Maskable combinatorial IRQ generator
```

### Baud Rate Generator (`uart_baud_gen.sv`)

Generates two synchronous tick signals from the system clock:
- `baud_tick`: One-cycle pulse at the configured baud rate
- `baud_x16_tick`: One-cycle pulse at 16x the baud rate (timebase for RX oversampling and TX bit timing)

Divisor formula: `cfg_baud_div = CLK_FREQ / BAUD_RATE`

The x16 tick is produced by a Bresenham phase accumulator: each clock adds
`OVERSAMPLE_RATIO` (16) to an accumulator, and a tick fires whenever the
accumulator reaches the effective modulus `max(cfg_baud_div, 16)`, keeping the
remainder. Sixteen consecutive tick intervals therefore span exactly
`max(cfg_baud_div, 16)` clocks, so one bit period is exactly the programmed
divisor and the realised rate carries no systematic offset from the divider
itself. Consecutive tick intervals alternate between `floor(div/16)` and
`ceil(div/16)` clocks, i.e. at most one clock of jitter.

Examples for 50 MHz (`actual = 50_000_000 / divisor`):

| Baud Rate | Divisor | Hex     | Actual Baud | Error (%) |
|-----------|---------|---------|-------------|-----------|
| 9600      | 5208    | 0x1458  | 9600.6      | +0.006%   |
| 19200     | 2604    | 0x0A2C  | 19201.2     | +0.006%   |
| 38400     | 1302    | 0x0516  | 38402.5     | +0.006%   |
| 57600     | 868     | 0x0364  | 57603.7     | +0.006%   |
| 115200    | 434     | 0x01B2  | 115207.4    | +0.006%   |
| 230400    | 217     | 0x00D9  | 230414.7    | +0.006%   |
| 460800    | 108     | 0x006C  | 462963.0    | +0.47%    |
| 921600    | 54      | 0x0036  | 925925.9    | +0.47%    |
| 3M        | 16      | 0x0010  | 3125000.0   | +4.17%    |

Integer-divisor resolution limits the 921600 and 3M settings; the accumulator
adds no systematic offset of its own.

### Transmitter (`uart_tx.sv`)

- **FSM**: `TX_IDLE` → `TX_START` → `TX_DATA` → `TX_PARITY` → `TX_STOP` → `TX_STOP_HALF` → `TX_IDLE`
- **Timing**: All bit periods are clocked by `baud_x16_tick` using a deterministic 4-bit `bit_timer` (16 ticks per full bit period). The timer resets on every state transition. `TX_IDLE` only enters `TX_START` on an oversample tick, so every state begins and ends on the tick grid and each bit — the start bit included — spans exactly 16 tick intervals, i.e. exactly `cfg_baud_div` clocks.
- **LSB-first serialization** with configurable data width (5 to 8 bits).
- **Parity generation**: None, Even, Odd.
- **Stop bits**: 1, 1.5 (using `TX_STOP_HALF` 8-tick period), or 2 stop bits.
- **Single holding register**: Byte latching with a valid/ready handshake. The transmitter does not accept a second byte while busy.

### Receiver (`uart_rx.sv`)

- **Metastability Guard**: 2-stage synchronizer on `rxd`.
- **4-cycle glitch filter**: Validates start bit by checking that $\ge 3$ of 4 consecutive samples are low.
- **Center-of-bit sampling**: Initial half-bit wait (8 ticks) aligns sample strobe to bit center; subsequent data/parity/stop bits sampled every 16 ticks.
- **Right-aligned output**: Data bits 5-8 are right-aligned to `rx_data[N-1:0]`.
- **W1C Error registers**: `framing_error`, `parity_error`, `overrun_error`, and `break_detect` hold state until cleared via `clr_errors`.

---

## Configuration & Host Interface

### Configuration Registers

| Signal          | Width | Description                              |
|-----------------|-------|------------------------------------------|
| `cfg_baud_div`  | 16    | Baud rate divisor = CLK_FREQ / BAUD_RATE |
| `cfg_tx_wmark`  | 5     | TX FIFO watermark: IRQ while fill $\le$ this value |
| `cfg_rx_wmark`  | 5     | RX FIFO watermark: IRQ while fill $\ge$ this value |
| `cfg_data_bits` | 3     | 0=5 bits, 1=6 bits, 2=7 bits, 3=8 bits   |
| `cfg_parity`    | 2     | 00=None, 01=Even, 10=Odd                 |
| `cfg_stop_bits` | 2     | 00=1, 01=1.5, 10=2 stop bits             |

The four frame-format inputs are **shadowed**. A write is latched at the next frame boundary, defined as both engines idle with both FIFOs empty, so a configuration change can never corrupt a frame already on the wire. Hosts may write the configuration at any time; the new format takes effect from the next frame onward. Watermarks are not shadowed because they affect only interrupt and status logic.

### Host Interface Signals

| Signal          | Direction | Description                                |
|-----------------|-----------|--------------------------------------------|
| `tx_data`       | Input     | Transmit byte, pushed into the 16-byte TX FIFO |
| `tx_valid`      | Input     | Data valid strobe (accepted while `tx_ready`) |
| `tx_ready`      | Output    | TX FIFO has room for another byte          |
| `tx_busy`       | Output    | Transmitter active or bytes still queued   |
| `rx_data`       | Output    | Head of the RX FIFO (right-aligned byte)   |
| `rx_valid`      | Output    | RX FIFO not empty (held until `rx_ready`)  |
| `rx_ready`      | Input     | Host acknowledge: pops the RX FIFO head    |
| `rx_busy`       | Output    | Receiver actively deserializing frame      |
| `tx_fifo_count` | Output    | Bytes currently queued for transmission    |
| `rx_fifo_count` | Output    | Bytes currently queued in the RX FIFO      |
| `framing_error` | Output    | Sticky flag: stop bit sampled low          |
| `parity_error`  | Output    | Sticky flag: parity bit mismatch           |
| `overrun_error` | Output    | Sticky flag: unread byte overwritten       |
| `break_detect`  | Output    | Sticky flag: RX line held low $\ge 200$ ticks |
| `clr_errors`    | Input     | Per-bit W1C: `[0]` framing, `[1]` parity, `[2]` overrun, `[3]` break |
| `int_en_rx`     | Input     | Interrupt enable for RX watermark          |
| `int_en_tx`     | Input     | Interrupt enable for TX watermark          |
| `int_en_err`    | Input     | Interrupt enable for any active error flag |
| `irq`           | Output    | Interrupt request (OR of enabled sources)  |

---

## APB4 Wrapper (`uart_apb.sv`)

`uart_apb` is a 32-bit APB4 slave with a 12-bit byte address (4 KB window). It wraps `uart_top` and exposes the UART through a register map.

### APB4 Interface

| Signal | Direction | Description |
|:---|:---|:---|
| `PCLK` | Input | APB clock. This is also the UART clock. |
| `PRESETn` | Input | Active-low asynchronous reset. |
| `PSEL`, `PENABLE` | Input | APB select and enable. |
| `PWRITE` | Input | Write when high, read when low. |
| `PADDR[11:0]` | Input | Byte address. |
| `PWDATA[31:0]` | Input | Write data. |
| `PSTRB[3:0]` | Input | Byte write strobes. Honored for writable registers. |
| `PPROT[2:0]` | Input | Protection attributes. Accepted and ignored. |
| `PREADY` | Output | High when the access completes. Low only while the TX FIFO is full. |
| `PRDATA[31:0]` | Output | Read data. Valid in the access phase. |
| `PSLVERR` | Output | High for unmapped or misaligned accesses. |

### Register Map

| Offset | Name | Access | Description |
|:---|:---|:---|:---|
| `0x000` | `RXDATA` | RO | `[7:0]` received byte. A read consumes the byte by asserting `rx_ready`. |
| `0x004` | `TXDATA` | WO | `[7:0]` transmit byte, pushed into the 16-byte TX FIFO. `PSTRB[0]` must be set. |
| `0x008` | `STATUS` | RO | `[0]` tx_ready, `[1]` tx_busy, `[2]` rx_valid, `[3]` rx_busy, `[4]` framing, `[5]` parity, `[6]` overrun, `[7]` break, `[8]` irq, `[9]` tx_fifo_full, `[10]` tx_fifo_empty, `[11]` rx_fifo_full, `[12]` rx_fifo_empty, `[13]` tx_wmark_hit, `[14]` rx_wmark_hit. |
| `0x00C` | `INT_EN` | RW | `[0]` RX, `[1]` TX, `[2]` error interrupt enables. |
| `0x010` | `BAUD_DIV` | RW | `[15:0]` baud divisor. Reset value is 434 (115200 baud at 50 MHz). |
| `0x014` | `FORMAT` | RW | `[2:0]` data bits, `[4:3]` parity, `[6:5]` stop bits. Reset value is 8N1. |
| `0x018` | `ERROR_CLR` | W1C / RO | Read returns `[3:0]` error flags. Write with a 1 in `[0]` to clear framing, `[1]` parity, `[2]` overrun, or `[3]` break. A 0 bit has no effect, so one error can be acknowledged without losing the others. |
| `0x01C` | `ID` | RO | `0x55415254` ("UART"). |
| `0x020` | `FIFO_WMARK` | RW | `[4:0]` TX watermark: IRQ while the TX fill is at or below it. `[12:8]` RX watermark: IRQ while the RX fill is at or above it. Reset `0x0000_0100` (TX empty, RX not empty). |
| `0x024` | `FIFO_STATUS` | RO | `[4:0]` TX fill count, `[16:12]` RX fill count (0-16 bytes each). |

### APB4 Compliance

- `PREADY` is low outside the access phase and is stretched only when a `TXDATA` write arrives while the TX FIFO is full.
- `PRDATA` and `PSLVERR` are valid only in the completing access cycle.
- `PSLVERR` is asserted only with `PSEL`, `PENABLE`, and `PREADY` high. It flags unmapped and misaligned addresses.
- `PSTRB` controls byte writes to the writable registers. `PPROT` is accepted and ignored.
- `RXDATA` has a read side effect that consumes the received byte.
- `TXDATA` writes complete without a wait state while the 16-byte TX FIFO has room, so back-to-back bytes do not stall the bus. `PREADY` is held low only when the FIFO is full, so the master never drops a byte.
- Reserved `FORMAT` encodings are clamped in the register file.

`tb/tb_uart_apb.sv` checks the register map, byte strobes, FIFO burst behaviour with and without wait states, read side effect, interrupt status, per-bit error clear, `PSLVERR`, and APB4 response rules.

---

## AXI4-Lite Wrapper (`uart_axi.sv`)

`uart_axi` is a 32-bit AXI4-Lite slave with a 12-bit byte address (4 KB window). It exposes the same register map as the APB4 wrapper.

### AXI4-Lite Interface

| Signal | Direction | Description |
|:---|:---|:---|
| `ACLK`, `ARESETn` | Input | Clock and active-low asynchronous reset. |
| `AWADDR[11:0]`, `AWPROT[2:0]`, `AWVALID` | Input | Write address channel. |
| `AWREADY` | Output | Write address accepted. |
| `WDATA[31:0]`, `WSTRB[3:0]`, `WVALID` | Input | Write data channel. Byte strobes are honored. |
| `WREADY` | Output | Write data accepted. |
| `BRESP[1:0]`, `BVALID` | Output | Write response. `OKAY` or `SLVERR`. |
| `BREADY` | Input | Write response accepted. |
| `ARADDR[11:0]`, `ARPROT[2:0]`, `ARVALID` | Input | Read address channel. |
| `ARREADY` | Output | Read address accepted. |
| `RDATA[31:0]`, `RRESP[1:0]`, `RVALID` | Output | Read data and response. |
| `RREADY` | Input | Read data accepted. |
| `txd`, `rxd` | Output/Input | UART serial interface. |

### AXI4-Lite Compliance

- One outstanding write and one outstanding read.
- AW and W are accepted independently and in any order.
- `AWREADY`, `WREADY`, and `ARREADY` do not depend combinationally on the VALID inputs.
- `BVALID` and `RVALID` do not depend combinationally on `BREADY` and `RREADY`.
- `BVALID` is asserted only after both AW and W complete. `RVALID` is asserted only after AR completes.
- `BRESP` and `RRESP` use `OKAY` for mapped accesses and `SLVERR` for unmapped or misaligned accesses.
- `WSTRB` controls byte writes. `AWPROT` and `ARPROT` are accepted and ignored.
- `TXDATA` writes complete without a wait state while the 16-byte TX FIFO has room, so back-to-back bytes do not stall the bus. The write response waits only when the FIFO is full. `RXDATA` reads consume the received byte.
- Read data and response are held stable while `RVALID` waits for `RREADY`, and `BVALID`/`BRESP` are held stable while `BVALID` waits for `BREADY`.
- A read and a write may be outstanding at the same time and complete independently, in either order.

`tb/tb_uart_axi.sv` checks the register map, `WSTRB`, FIFO burst behaviour, read side effect, interrupt status, per-bit error clear, `SLVERR`, AW/W ordering, response backpressure, concurrent read and write, and AXI4-Lite response rules.

---

## Comprehensive Project & Architecture Analysis

### 1. Verification Coverage & Testbench Matrix

The test suite achieves **100% pass rate** across all modules with **zero lint warnings** under Verilator `-Wall`.

| Testbench | Simulator | Scope & Scenarios | Results |
|:---|:---|:---|:---|
| [`tb_uart.sv`](tb/tb_uart.sv) | Icarus Verilog | Full 108 configurations (3 baud $\times$ 4 data $\times$ 3 parity $\times$ 3 stop) $\times$ 3 data patterns (All-0s, All-1s, LFSR random) = 2,592 bytes | **2,592 / 2,592 PASS** |
| [`tb_uart_fast.sv`](tb/tb_uart_fast.sv) | Icarus Verilog | Fast regression at 115200 baud covering all 36 frame format combinations | **360 / 360 PASS** |
| [`tb_uart_rates.sv`](tb/tb_uart_rates.sv) | Icarus Verilog | All nine documented divisors $\times$ 4 data widths $\times$ 3 parity $\times$ 3 stop $\times$ 3 byte values, with functional coverage | **972 / 972 PASS** |
| [`tb_uart_protocol.sv`](tb/tb_uart_protocol.sv) | Icarus Verilog | Absolute TX bit period for all nine divisors, stop-bit duration, false-start rejection, true-rate RX injection at divisors 54 and 16 | **21 / 21 PASS** |
| [`tb_uart_parity.sv`](tb/tb_uart_parity.sv) | Icarus Verilog | Direct RX injection of valid and corrupted parity bits across modes | **12 / 12 PASS** |
| [`tb_uart_parity_loopback.sv`](tb/tb_uart_parity_loopback.sv) | Icarus Verilog | Full-loopback serial error injection testing end-to-end detection | **12 / 12 PASS** |
| [`tb_uart_break.sv`](tb/tb_uart_break.sv) | Icarus Verilog | Break condition timing (150t vs 250t), W1C clear, back-to-back breaks, and 0x00 frame margin | **10 / 10 PASS** |
| [`tb_uart_intr.sv`](tb/tb_uart_intr.sv) | Icarus Verilog | Interrupt generation for RX ready, TX ready, error triggers, de-assertion, and mask toggles | **9 / 9 PASS** |
| [`tb_uart_apb.sv`](tb/tb_uart_apb.sv) | Icarus Verilog | APB4 register map, `PSTRB`, FIFO burst, RX read side effect, interrupt status, per-bit error W1C, `PSLVERR`, and protocol monitor | **63 / 63 PASS** |
| [`tb_uart_axi.sv`](tb/tb_uart_axi.sv) | Icarus Verilog | AXI4-Lite register map, `WSTRB`, FIFO burst, RX read side effect, interrupt status, per-bit error W1C, `SLVERR`, AW/W ordering, response backpressure, concurrent read and write, and protocol monitor | **72 / 72 PASS** |
| [`verilator/testbench.cpp`](verilator/testbench.cpp) | Verilator C++ | High-speed C++ cycle-accurate simulation across 42 configurations | **42 / 42 configs, 2,016 TX+RX byte checks** |
| `make lint` | Verilator 5.x | Static code linting across all four RTL tops (`uart_top`, `uart_apb`, `uart_axi`, `uart_top_verilator`) with strict flags | **0 warnings (CLEAN)** |

### 2. Functional Coverage Monitor (`uart_fcov.sv`)

A dedicated functional coverage monitor instrumented in simulation tracks:
- **Data $\times$ Parity $\times$ Stop Cross Coverage**: 36/36 bins covered (**100%**).
- **Baud $\times$ Data Cross Coverage**: 36/36 bins covered. `tb_uart_rates.sv` sweeps all nine divisors across all four data widths; `tb_uart.sv` on its own still reports 12/36 because it exercises only 9600, 57600 and 115200.
- **Protocol State Coverage**: All FSM states in TX and RX exercised without hang or deadlock.

### 3. Engineering Analysis & Technical Observations

1. **Baud Rate Quantization**:
   - The original `uart_baud_gen.sv` divided the system clock by `ceil(cfg_baud_div / 16)`, which rounded every x16 tick up and therefore rounded the baud rate down. At 115,200 baud that produced 111,607 baud (-3.12%), and at 921,600 baud it produced 781,250 baud.
   - The ceil divider has been replaced by a Bresenham phase accumulator whose modulus is `max(cfg_baud_div, 16)`. Sixteen tick intervals now span exactly the programmed divisor, so the 111,607 baud and 781,250 baud results no longer occur. The residual error is integer-divisor rounding only: +0.006% at 9600 through 230400, +0.47% at 460800 and 921600, and +4.17% at 3M because a divisor of 16 cannot resolve 3,000,000 baud exactly.
   - `tb/tb_uart_protocol.sv` measures absolute TX timing in nanoseconds for all nine divisors: the start bit of a `0xFF` frame has no other low bit, so its width is one bit period and must equal `divisor * 20 ns`.
2. **Deterministic Start Bit**:
   - The first version reset `bit_timer` only on `baud_x16_tick`. An IDLE-to-START transition on a non-tick cycle kept the old count and produced a short start bit. At 460800 and 921600 this caused 21 loopback failures each.
   - The timer now resets on every state transition, and `TX_IDLE` enters `TX_START` only on an oversample tick, so every bit including the start bit spans exactly 16 tick intervals. `tb_uart_rates.sv` covers all nine documented divisors across four data widths and passes 972 of 972 transfers; `tb_uart_protocol.sv` measures the resulting start-bit width in nanoseconds.
3. **Synthesis & Portability**:
   - Synchronous design with asynchronous active-low reset (`rst_n`).
   - Clean combinational logic with `always_comb` avoiding latch inference.
   - Fully compatible with ASIC (Synopsys DC, Cadence Genus) and FPGA (Vivado, Quartus) synthesis flows.

---

## Simulation & Build Instructions

### Requirements
- Icarus Verilog (`iverilog`, `vvp`)
- Verilator 5+ (for C++ simulation & linting)
- GTKWave (optional, for viewing waveforms)

### Make Targets

```bash
# Run full simulation matrix (108 configs, no waveform)
make sim

# Run full simulation and write tb_uart.vcd (about 3+ GB)
make sim-vcd

# Run fast simulation (115200 baud only)
make fast-sim

# Run all nine baud-rate divisors through loopback (four data widths, 972 transfers)
make rate-sim

# Run the absolute-timing / protocol test (measured TX bit periods)
make protocol-sim

# Run the APB4 wrapper test
make apb-sim

# Run the AXI4-Lite wrapper test
make axi-sim

# Run specialized error and interrupt testbenches
make parity-sim
make loopback-parity-sim
make break-sim
make intr-sim

# Run Verilator C++ simulation
make veri-sim

# Run static lint check
make lint

# Run quick checks (fast, rate, protocol, APB, AXI, parity, loopback, break, interrupt, lint)
make quick-check

# View waveforms (requires GTKWave)
make waves               # tb_uart.vcd (from make sim-vcd)
make protocol-waves      # tb_uart_protocol.vcd
make apb-waves           # tb_uart_apb.vcd
make axi-waves           # tb_uart_axi.vcd
make parity-waves        # tb_uart_parity.vcd
make loopback-parity-waves  # tb_uart_parity_loopback.vcd
make veri-waves          # tb_uart_verilator.vcd

# Clean build artifacts
make clean
```

---

## Release History

| Release | Summary | Verification at release |
|:---|:---|:---|
| [v0.2.0](https://github.com/irsyadinexus/uart_fb/releases/tag/v0.2.0) | Bresenham baud accumulator with tick-aligned TX state entry, so a bit period is exactly `cfg_baud_div` clocks; 16-byte TX/RX FIFOs with watermark IRQ, `FIFO_WMARK`/`FIFO_STATUS` and six new `STATUS` bits; format/divisor shadowed and latched at frame boundaries; false-start rejection at the start-bit centre; per-bit W1C error clearing; register map shared through `uart_pkg`; lint across all four RTL tops | lint 0 warnings (4 tops); 2,592/2,592 full sim; 972/972 rate sweep with baud $\times$ data coverage 36/36; 21/21 protocol timing; APB 63/63; AXI 72/72; parity 12/12; loopback 12/12; break 10/10; interrupt 9/9; Verilator 42/42 configurations (2,016 bytes) |
| [v0.1.0](https://github.com/irsyadinexus/uart_fb/releases/tag/v0.1.0) | Initial release: 5–8 data bits, parity, 1/1.5/2 stop bits, APB4 and AXI4-Lite wrappers, interrupt controller, sticky error flags with a single global clear | initial verification suite |

---

## File Structure

```
uart_fb/
├── Makefile                      # Build and simulation targets
├── README.md                     # Documentation and technical analysis
├── .gitignore                    # Ignore build artifacts (*.vcd, build/, obj_dir/)
├── rtl/
│   ├── uart_pkg.sv               # Package with types, enums, and constants
│   ├── uart_baud_gen.sv          # Baud rate generator (1x and 16x ticks)
│   ├── uart_fifo.sv              # First-word-fall-through TX/RX byte queue
│   ├── uart_tx.sv                # UART transmitter FSM
│   ├── uart_rx.sv                # UART receiver with 16x oversampling
│   ├── uart_top.sv               # Top-level integration & interrupt controller
│   ├── uart_apb.sv               # APB4 slave wrapper and register map
│   ├── uart_axi.sv               # AXI4-Lite slave wrapper and register map
│   └── uart_top_verilator.sv     # Verilator loopback wrapper
├── tb/
│   ├── tb_uart.sv                # Full 108-configuration testbench
│   ├── tb_uart_fast.sv           # Fast 115200 baud regression testbench
│   ├── tb_uart_rates.sv          # Nine-divisor baud-rate regression testbench
│   ├── tb_uart_parity.sv         # Direct RX parity error testbench
│   ├── tb_uart_parity_loopback.sv# Loopback parity error injection testbench
│   ├── tb_uart_break.sv          # Break condition testbench
│   ├── tb_uart_intr.sv           # Interrupt testbench
│   ├── tb_uart_apb.sv            # APB4 wrapper testbench
│   ├── tb_uart_axi.sv            # AXI4-Lite wrapper testbench
│   ├── tb_uart_protocol.sv       # Absolute timing and protocol testbench
│   └── uart_fcov.sv              # Functional coverage monitor
└── verilator/
    └── testbench.cpp             # Verilator C++ testbench
```

---

## Roadmap & BMC Deployment Recommendations

1. **Deeper FIFOs**: The 16-byte TX/RX FIFOs with programmable watermark interrupts are implemented (`FIFO_DEPTH` in `uart_pkg.sv` sets the depth). A larger depth, or a shared buffer, remains an option for higher bus-latency tolerance.
2. **Full AXI4 Wrapper**: The APB4 and AXI4-Lite wrappers are complete. Add an AXI4 wrapper with IDs and burst support if a wider interconnect is needed.
3. **Fractional Baud Rate Generator**: Implemented as a 16-bit phase accumulator; the residual error is integer-divisor rounding only.
4. **Hardware Flow Control**: Add RTS/CTS and DTR/DSR handshake pins.
