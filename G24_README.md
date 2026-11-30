# G24 -- T24 Core/SoC integration and FPGA bring-up
Members: <name, roll no.> x 3-4          Module owner for integration questions: <name>

## 1. Files
| Path | What it is |
|---|---|
| `rtl/rv16_core.v` | structural top of the 5-stage core: instances of the other groups' modules and the glue table, no logic of its own |
| `rtl/rv16_soc.v` | core + boot loader + imem + bus + data cache + data RAM + GPIO/UART/timer/INTC; LED and display overrides |
| `fpga/fpga_top.v` | Basys 3 top level: 100 -> 50 MHz MMCM, reset synchroniser, SoC instance |
| `fpga/basys3.xdc` | pin and clock constraints |
| `tb/tb_soc.v` | system testbench: `rtl.trace` writer, TOHOST end of test, UART monitor, bus checkers, pipe monitor, statistics |
| `Makefile` | `test`, `lint`, `lint-top`, `sim_soc`, `run`, `compare`, `regress`, `irq-tests`, `clean` |
| `sw/demos/*.s` | board demos: `led_counter`, `uart_hello`, `timer_irq`, `button_irq` |
| `sw/tests_irq/*.s` | self-checking interrupt tests (T24-4): `irq_timer`, `irq_button`, `irq_uart_rx` |
| `doc/G24_integration_log.md`, `doc/G24_bug_log.md`, `doc/G24_final_report.md` | integration log, issue list, final report |
| `doc/G24_wave.png` | waveform screenshot (section 4) |

## 2. Ports
### rv16_core
| Port | Dir | Width | Description |
|---|---|---|---|
| clk, rst | in | 1 | clock, synchronous active-high reset |
| imem_addr / imem_en / imem_rdata | out / out / in | 12 / 1 / 32 | instruction memory word address, read enable, data |
| m_req, m_we | out | 1 | data bus request, write |
| m_addr, m_wdata | out | 16 | physical byte address, write data |
| m_be | out | 2 | byte enables |
| m_rdata | in | 16 | read data |
| m_ready, m_err | in | 1 | transfer done, unmapped-address error |
| mmu_s_req, mmu_s_we, mmu_s_addr, mmu_s_wdata, mmu_s_be | in | 1/1/16/16/2 | MMU register slave port (bus slave 5) |
| mmu_s_rdata, mmu_s_ready | out | 16 / 1 | MMU register slave reply |
| irq_timer, irq_ext | in | 1 | interrupt lines |
| dbg_addr / dbg_data | in / out | 4 / 16 | register-file debug read port |
| priv | out | 2 | current privilege |
| mmu_en | out | 1 | MMU enabled |
| stall_cause | out | 3 | 0 none, 1 load-use, 2 M-unit, 3 bus, 4 redirect, 5 trap, 6 MRET |
| rt_valid, rt_pc, rt_wdata, rt_inst, rt_rf_wen, rt_rd | out | 1/16/16/32/1/4 | retirement trace |
| tr_take, tr_epc, tr_cause, tr_tval | out | 1/16/16/16 | trap trace |
| parameters | | | `PRED_EN` (1), `RF_IMPL` ("FF") |

### rv16_soc (board level)
`clk, rst, boot_sw, uart_rx, uart_tx, sw[15:0], btn[4:0], led[15:0], seg[6:0], dp, an[3:0]`.
Parameters: `IMEM_HEX, DMEM_HEX, PRED_EN, CACHE_EN, RF_IMPL, DEBOUNCE_CYCLES, REFRESH_CYCLES`.

### fpga_top
`clk100, btnC, btnU, btnL, btnR, btnD, sw[15:0], led[15:0], seg[6:0], dp, an[3:0], RsRx, RsTx` (pins in `basys3.xdc`).

## 3. Design
```
 board pins -> fpga_top (MMCM 50 MHz, reset sync) -> rv16_soc -> rv16_core
 rv16_soc = boot_loader + imem + bus (slave 0 dcache->dmem, 1 gpio, 2 uart, 3 timer, 4 intc, 5 MMU regs in core)
 rv16_core = IF (pc_unit, bht, if_stage) | ID (decoder, control, immgen, regfile) | EX (ex_stage) | MEM (lsu, mmu, csr_file, trap_ctrl, wb_mux) | WB
            + 4 pipeline registers + hazard_unit (only owner of enables and flushes)
```
Decisions:
1. **Core = glue only.** Forwarding, ALU, branch unit and M-unit live inside `ex_stage`; `bus_checker` and `pipe_monitor` are simulation-only and are instantiated in `tb_soc`.
2. **Reset.** `sys_rst = rst | core_hold` for the core and data-side blocks; boot loader and imem use plain `rst` because the loader generates `core_hold`.
3. **Board behaviour in `rv16_soc`.** While `core_hold=1` the LEDs show `{hold, 12'b0, error, done, busy}`. With SW14=1 the display shows register x[SW3:0] through the debug port (own digit scanner, switches synchronised). All board outputs come from flip-flops.
4. **Clock and reset in `fpga_top`.** VCO = 100 MHz x 10 / 1 = 1000 MHz, CLKOUT0 = 1000 / 20 = 50 MHz. Reset = `btnC | ~locked`, asserted asynchronously, released through two flip-flops.
5. **Trace in `tb_soc`.** R/S/T lines as in Section 11, order R, S, T within a cycle; the run ends when the TOHOST store has retired.
6. **Assumptions to confirm:** port names of `pipe_if_id`/`pipe_id_ex`/`pipe_ex_mem` (rule 7.3) and `pipe_monitor` parameters `LOGFILE`/`VERBOSE` with G11; two-digit decimal register field `x01` in the trace and the command lines used in the Makefile with G23; board = Basys 3 (the handbook cover mentions the ZCU104, Task 24 is Basys 3).

## 4. Verification
`make test` -> PASS  (= `make lint` + `make regress` + `make irq-tests`; `tb_soc` ends with exactly one `PASS` or `FAIL: <n> errors` line)

| Test ID | What it checks | Result |
|---|---|---|
| T24-1 | core and SoC compile lint-clean with all 23 stubs | not run |
| T24-2 | integration steps (a)-(f): G23 tests pass, `trace_cmp.py` shows no difference | not run |
| T24-3 | 12 hazard programs, trap programs, `mmu_user.s` | not run |
| T24-4 | timer, UART RX and button interrupt programs (`make irq-tests`) | not run |
| T24-5 | `bus_checker` `error_count` = 0 over the whole regression (printed by `tb_soc`) | not run |
| T24-6 | 50 MHz implementation: WNS >= 0, ten worst paths explained | not run |
| T24-7 | board demos: LED counter, UART hello/echo, timer IRQ, button IRQ, user-mode under the MMU, program load, register view | not run |

Not run at submission time: every row above needs the other groups' modules (or Vivado for T24-6/T24-7). The testbench, Makefile and test programs that run them are included.

Waveform: `doc/G24_wave.png` was not produced at submission time (it needs a run of the integrated design). Produce it with `make run PROG=sw/demos/led_counter`, which writes `tb_soc.vcd` (first `DUMP_CYCLES` clocks; `+VCDFULL` for the whole run).

## 5. Synthesis (Basys 3, 50 MHz)
Fill from Vivado (out-of-context synthesis of `rv16_core`, and the full-design implementation):

| Scope | LUT | FF | LUTRAM | BRAM | DSP | worst path (ns) | path description |
|---|---|---|---|---|---|---|---|
| rv16_core (OOC) | not run | not run | not run | not run | not run | not run | needs the real modules |
| full design (`fpga_top`) | not run | not run | not run | not run | not run | not run | needs the real modules |

Vivado must report 0 latches (not yet checked).

## 6. Task-specific items
* Integration log: `doc/G24_integration_log.md` (date, module versions, test results).
* Issue list: `doc/G24_bug_log.md` (bug, owning group, date reported, date fixed).
* Final report: `doc/G24_final_report.md` (utilisation, Fmax, CPI of the benchmark programs with and without predictor and cache, demo photos).
* Lint (`verilator --lint-only -Wall`): warnings that remain and why:

| Warning | File | Why it is acceptable |
|---|---|---|
| UNUSED (signals between `lint_off/lint_on UNUSED`) | rv16_core.v, rv16_soc.v | outputs that exist for the testbench or the report: `id_illegal`, `irq_taken`, `load_use`, `rt_*`, `tr_*`, cache statistics, timer tick |
| | | |

## 7. Known issues
* No simulation of the integrated design, no Vivado synthesis/implementation and no board run were possible before submission; sections 4 and 5 are marked "not run" accordingly.
* `rv16_core.v`, `rv16_soc.v`, `fpga_top.v` and `tb_soc.v` have been checked only by a script that compares every instance port and width against the handbook port tables; they have not been compiled with iverilog or Verilator.
* Port names of `pipe_if_id`, `pipe_id_ex`, `pipe_ex_mem`, the `pipe_monitor` parameters and the trace register format (section 3, item 6) are assumptions still to be confirmed with G11 and G23.
* Lint-justification table (section 6) is to be completed after the first `make lint` with the real modules.
