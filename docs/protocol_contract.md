# Protocol Emulator ASIC — Interface & ISA Contract (v0.1)

## 1. Target & Architectural Scope
- **Process / Shuttle:** Tiny Tapeout IHP 130nm CMOS5L (`ttihp-verilog-template`, `main` branch), `8x4` tile allocation.
- **Core Model:** Unpipelined, single-clock, cycle-deterministic hybrid micro-sequencer (`protocol_sm`) with hardware side-set, inline delay, autonomous OSR/ISR shift registers, per-pin direction (`uio_oe`) control, and synchronized edge/level waits.
- **v0.1 Scope:** Single `protocol_sm` core, 32×16-bit register-backed IMEM, small register TX/RX FIFOs (4×8-bit each). Designed as a clean instantiable module so v0.2+ can scale to 2–4 concurrent cores and/or IHP SRAM macro FIFOs without breaking the ISA.
- **Protocol Bring-Up Order:** SPI (Master) → UART (TX/RX) → I2C (Master, open-drain with external 4.7–5.6 kΩ Pmod pull-ups).
- **Clocking Target:** Single synchronous clock domain (`clk`). Initial bring-up target: 10–25 MHz; RP2350 demo board supports up to ~60 MHz (pad + mux round-trip ~10 ns, max output ~66 MHz; final Fmax set by post-route STA).

---

## 2. Top-Level Pin Contract (`tt_um_*`)

### 2.1 System Pins
| Signal | Dir | Role | Contract |
| :--- | :--- | :--- | :--- |
| `clk` | In | System clock | All architectural state, host framing, and synchronizers clock on `posedge clk`. No secondary clocks. |
| `rst_n` | In | Active-low reset | Explicitly resets all architectural flops (no `initial` reliance). Forces `uo_out=8'h00`, `uio_out=8'h00`, `uio_oe=8'h00`. |
| `ena` | In | Tile enable | Internal state is volatile across deselection; host must execute full reload sequence after re-enable. |

### 2.2 Host Control & Load Bus (`ui_in[7:0]`)
All host inputs are sampled synchronously on `posedge clk`. `host_stb` uses a 2-flop synchronizer + `0 -> 1` rising-edge detector so both fast `cocotb` simulations and slow RP2350 MicroPython scripts latch exactly one nibble per pulse.

| Pin | Name | Role |
| :--- | :--- | :--- |
| `ui_in[3:0]` | `host_d[3:0]` | 4-bit host write payload (MSB nibble first). |
| `ui_in[5:4]` | `host_op[1:0]` | Host command select (`00`=LOAD_IMEM, `01`=PUSH_TX, `10`=POP_RX, `11`=WRITE_CSR). |
| `ui_in[6]` | `host_stb` | Rising-edge command strobe (latches one nibble/action per `0 -> 1` edge). |
| `ui_in[7]` | `run_en` | `0` = Halted / Load mode (`pc` held at `0`); `1` = Sequencer running. |

### 2.3 Status, RX Readout & Debug Tap (`uo_out[7:0]`)
Every bit of `uo_out` is always explicitly driven `0` or `1` (never `z`).

| Pin | Name | Role |
| :--- | :--- | :--- |
| `uo_out[3:0]` | `out_win[3:0]` | 4-bit readout window selected by `PIN_CFG.out_mux` (default `00`: top RX FIFO byte nibble). |
| `uo_out[4]` | `tx_full` | `1` when TX FIFO is full (`PUSH_TX` writes ignored while full). |
| `uo_out[5]` | `rx_valid` | `1` when RX FIFO contains at least one unread byte. |
| `uo_out[6]` | `stalled` | `1` when core is stalled on `WAIT` or blocking `PUSH`/`PULL` (or halted). |
| `uo_out[7]` | `running` | `1` when `run_en == 1` and core is actively executing. |

### 2.4 Bidirectional Protocol Bus (`uio[7:0]`)
Pins are software-assigned via ISA instructions (`SET_OUT`, `SET_DIR`, `SHIFT_OUT`, `SHIFT_IN`, `WAIT`, side-set). Default firmware mappings follow Tiny Tapeout Pmod conventions:

| Pin | SPI (Default v0.1) | UART | I2C (Open-Drain) | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `uio[0]` | `CS` | `(CTS)` | `(INT)` | Top Pmod row |
| `uio[1]` | `MOSI` | `TXD` | `(RESET)` | Top Pmod row |
| `uio[2]` | `MISO` | `RXD` | `SCL` | Top Pmod row; external pull-up for I2C |
| `uio[3]` | `SCK` | `(RTS)` | `SDA` | Top Pmod row; external pull-up for I2C |
| `uio[7:4]` | Aux / Ch 1 | Aux / Ch 1 | Aux / Ch 1 | Bottom Pmod row (mirrors `uio[3:0]` layout) |

- **Open-Drain Convention:** `uio_oe[i] = 1` drives `uio_out[i]`; `uio_oe[i] = 0` releases the pad to Hi-Z. For I2C, firmware holds `uio_out[2:3] = 2'b00` and toggles `uio_oe[2:3]` (`1` = pull LOW, `0` = release HIGH via external pull-up).
- **Input Synchronization:** All `uio_in[7:0]` lines pass through a 2-flop synchronizer before reaching `WAIT`, `SHIFT_IN`, or `JMP PIN` (2-cycle input latency).

---

## 3. Host Framing & Reload Sequence

Changing `host_op[1:0]` or asserting `!rst_n` resets the internal nibble counter (`nib_cnt = 0`) to prevent framing desynchronization.

| `host_op` | Command | Allowed When | Framing on Rising Edges of `host_stb` |
| :--- | :--- | :--- | :--- |
| `2'b00` | `LOAD_IMEM` | `run_en == 0` | 4 nibbles MSB-first (`[15:12]`, `[11:8]`, `[7:4]`, `[3:0]`). Writes `IMEM[wr_ptr]` and increments `wr_ptr` on nibble 3. |
| `2'b01` | `PUSH_TX` | Anytime | 2 nibbles MSB-first (`[7:4]`, `[3:0]`). Pushes byte to TX FIFO on nibble 1 (ignored if `tx_full`). |
| `2'b10` | `POP_RX` | Anytime | With `out_mux=00` and `rx_valid=1`: `out_win` shows `rx_top[7:4]`. Strobe 0 switches `out_win` to `rx_top[3:0]`; Strobe 1 pops the byte and returns to `[7:4]` of next byte. |
| `2'b11` | `WRITE_CSR` | `run_en == 0` | 3 nibbles: nibble 0 = `csr_addr[3:0]`, nibble 1 = `csr_data[7:4]`, nibble 2 = `csr_data[3:0]`. Commits on nibble 2. |

**Standard Bring-Up / Reload Sequence:**
1. Assert `rst_n = 0` (≥2 `clk` cycles) with `run_en = 0`, then release `rst_n = 1`.
2. Stream instructions with `host_op = 00` (`LOAD_IMEM`).
3. Configure CSRs (`CTRL`, `PIN_CFG`, `CLK_DIV`) with `host_op = 11` (`WRITE_CSR`).
4. Optionally pre-load TX bytes with `host_op = 01` (`PUSH_TX`).
5. Set `run_en = 1` to start execution from `pc = 0`.

---

## 4. Instruction Set Architecture (v0.1 — 16-bit Fixed Width)

Every instruction executes in **1 sequencer tick + `DELAY` extra ticks** (unless stalled by `WAIT` or blocking `FIFO_OP`). Side-set updates occur on the instruction's issue tick before any `DELAY` cycles.

### 4.1 Common Bit Layout
```text
 15   12 11  10  9   7  6             0
+-------+------+-------+---------------+
| OPCODE| SIDE | DELAY |      ARG      |
+-------+------+-------+---------------+
  4 bit   2 bit  3 bit       7 bit
```

- `OPCODE[3:0]`: Operation selector (`0x0–0x7` active in v0.1; `0x8–0xF` reserved).
- `SIDE[1:0]`: Optional side-set value applied to `PIN_CFG.side_base` (1 or 2 pins per `CTRL.side_width`) when `CTRL.side_en == 1`. Drives `uio_out` if `CTRL.side_od == 0`, or `uio_oe` (inverted: `0` pulls low, `1` releases Hi-Z) if `CTRL.side_od == 1`.
- `DELAY[2:0]`: `0..7` additional stall ticks after instruction execution.

### 4.2 v0.1 Opcode Table
| Opcode | Mnemonic | `ARG[6:0]` Encoding | Semantics |
| :--- | :--- | :--- | :--- |
| `0x0` | `WAIT` | `[6:4] mode, [3] rsv, [2:0] pin` | Stall until synced `uio_in[pin]` matches mode: `000`=LOW, `001`=HIGH, `010`=RISE, `011`=FALL, `100`=ANY_EDGE. (`111` = unconditional 0-cycle NOP). |
| `0x1` | `SET_OUT` | `[6] bank, [5:4] op, [3:0] val/mask` | Update `uio_out[3:0]` (`bank=0`) or `uio_out[7:4]` (`bank=1`). `op`: `00`=WRITE, `01`=SET, `10`=CLEAR, `11`=TOGGLE. |
| `0x2` | `SET_DIR` | `[6] bank, [5:4] op, [3:0] val/mask` | Same as `SET_OUT`, targeting `uio_oe[3:0]` or `uio_oe[7:4]`. |
| `0x3` | `SHIFT_OUT` | `[6:5] width, [4] od, [3] rsv, [2:0] base` | Shift 1/2/4 bits (`00`/`01`/`10`) from OSR onto `uio[base +: w]`. If `od=0`, drives `uio_out`; if `od=1`, drives `uio_oe = ~bits` (open-drain). |
| `0x4` | `SHIFT_IN` | `[6:5] width, [4:3] rsv, [2:0] base` | Sample 1/2/4 bits (`00`/`01`/`10`) from synced `uio_in[base +: w]` into ISR (direction per `CTRL.shift_dir_in`). |
| `0x5` | `FIFO_OP` | `[6] dir, [5] blk, [4] clr, [3:0] rsv` | `dir=0`: PULL TX FIFO → OSR; `dir=1`: PUSH ISR → RX FIFO. If `blk=1`, stall while empty/full; if `blk=0`, load `8'h00` / drop. `clr=1` zeroes shift register. |
| `0x6` | `LOAD_CNT` | `[6] reg, [5:0] imm6` | Load 6-bit immediate (`0..63`) into loop counter `X` (`reg=0`) or `Y` (`reg=1`). |
| `0x7` | `JMP` | `[6:5] cond, [4:0] target` | Jump to `target[4:0]`. `cond`: `00`=ALWAYS, `01`=X != 0 (post-dec X), `10`=Y != 0 (post-dec Y), `11`=synced `uio_in[PIN_CFG.jmp_pin] == 1`. |
| `0x8–0xF` | `RESERVED` | — | Reserved for v0.2+ (`0x8` IRQ/multi-core sync, `0x9` CRC/LFSR stream helper, `0xA` DPLL phase reset). Execute as NOP in v0.1. |

---

## 5. CSR Register Map (v0.1)
| Addr | Name | Reset | Bit Fields |
| :--- | :--- | :--- | :--- |
| `0x0` | `CTRL` | `8'h00` | `[0]` `shift_dir_out` (0=MSB, 1=LSB), `[1]` `shift_dir_in` (0=MSB, 1=LSB), `[2]` `side_en`, `[3]` `side_width` (0=1b, 1=2b), `[4]` `side_od` (0=push-pull, 1=open-drain), `[7:5]` rsv |
| `0x1` | `PIN_CFG` | `8'h00` | `[2:0]` `side_base` (0..7), `[5:3]` `jmp_pin` (0..7), `[7:6]` `out_mux` (`00`=RX nibble, `01`=PC[3:0], `10`=sync `uio_in[3:0]`, `11`=FIFO count/flags) |
| `0x2` | `CLK_DIV` | `8'h00` | `[7:0]` Clock-enable divider (0 = 1 tick per clk, N = 1 tick per N+1 clk cycles) |
| `0x3` | `IMEM_PTR` | `8'h00` | `[4:0]` Explicit IMEM write pointer (0..31), `[7:5]` rsv |
| `0x4–0xF` | `RESERVED` | `8'h00` | Ignored on write in v0.1 (reserved for CRC poly, DPLL, multi-core control) |
