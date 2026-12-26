# MAC Protocol Simulation in an Autonomous Port Network

**Student ID:** `150240007`  
**Course:** BLG 337

This project implements a discrete-time C11 simulator comparing two required MAC protocols and one optional bonus protocol in a shared single-channel autonomous container port network:

1. **Slotted ALOHA** (fixed attempt probability `p = 0.5` per non-empty node per slot)
2. **Priority-Based TDMA** (14-slot repeating frame giving cranes two slots per frame and AGVs one)
3. **Bonus: Simplified Slotted CSMA with Binary Exponential Backoff (CSMA-BEB)**

## System Parameters

| Parameter | Value |
|---|---|
| AGV nodes | 10 (IDs `0–9`) |
| Crane nodes | 2 (IDs `10–11`) |
| Receiver | 1 central control tower |
| Channel capacity | 2 Mbps (`2,000,000 bits/s`) |
| Packet size | 128 bytes (`1,024 bits`, transmission time `0.512 ms`) |
| Slot duration | `1 ms` |
| Simulation duration | `10,000` slots (`10` virtual seconds) |
| FIFO queue capacity | `10` packets per node |
| Crane arrival probability | `0.01` per node per slot |
| Crane deadline | `15 ms` (delay `> 15 ms` is counted as late) |
| AGV arrival probabilities | Low: `0.01`, Medium: `0.05`, High: `0.10` |
| ALOHA attempt probability | `0.5` per non-empty node per slot |
| TDMA schedule (14 slots) | `{10, 11, 0, 1, 2, 3, 4, 10, 11, 5, 6, 7, 8, 9}` |

## Bonus Protocol Assumptions (CSMA-BEB)

- Each 128-byte packet occupies `0.512 ms` of a `1 ms` slot, leaving `0.488 ms` unused.
- `CSMA_MINI_SLOTS = 8` carrier-sensing mini-slots of `50 µs` each (`0.400 ms` total overhead) are modeled before packet transmission. Each mini-slot exceeds the `10 µs` propagation delay at `3 km`.
- Perfect carrier sensing is assumed at mini-slot boundaries (hidden terminals are relaxed for this bonus protocol so sensing can prevent non-tied collisions).
- Ready nodes (`count > 0`, `backoff_slots == 0`) pick a mini-slot uniformly in `[0, 7]`. Nodes choosing a later mini-slot sense the channel busy and defer without modifying their backoff state.
- If exactly one node picks the earliest mini-slot, it transmits successfully and resets its backoff stage/counter to `0`.
- If two or more nodes tie on the earliest mini-slot, they collide. Collided packets remain at the front of their FIFO queues, and each colliding node selects a uniform integer backoff in `[0, CW - 1]` with `CW = min(CSMA_CW_MAX, CSMA_CW_MIN << backoff_stage)` (`CSMA_CW_MIN = 2`, `CSMA_CW_MAX = 64`, `CSMA_MAX_STAGE = 5`), then increments `backoff_stage` up to `5`.
- If a newly arrived packet enters a previously empty queue, the node resets its backoff state to `0`.

## Reproducibility Seeds

| Purpose | Seed |
|---|---|
| Pre-generated arrival table (`arrivals[t][i]`) | `150240007` (`STUDENT_ID`) |
| Slotted ALOHA attempt RNG | `150240008` (`STUDENT_ID + 1u`) |
| Bonus CSMA-BEB contention/backoff RNG | `150240009` (`STUDENT_ID + 2u`) |

For each traffic level, `arrivals[t][i]` is generated once with seed `150240007` and reused identically across all three protocols so comparisons are fair.

## Compile & Run

### Windows (MinGW / PowerShell)

```powershell
gcc -std=c11 -Wall -Wextra -Wpedantic -Werror sim.c -o sim.exe
.\sim.exe
```

### Linux / WSL

```bash
gcc -std=c11 -Wall -Wextra -Wpedantic -Werror sim.c -o sim
./sim
```

Running the executable performs:
1. The deterministic 3-node, 6-slot Slotted ALOHA mini-test from Section 9 of the guide.
2. Edge-case verification tests (empty queues, full-queue overflow rejection, FIFO preservation, 1 ms slot-0 delay, 15 ms vs. 16 ms crane deadline boundary, and saturated TDMA/CSMA invariants).
3. All 9 full-size experiments (6 required + 3 bonus), printing summaries, checking both invariants on every run, and writing `results.csv`.

## Files

- `sim.c` — Complete C11 simulator source code.
- `results.csv` — Generated simulation results (16-column header + 9 experiment rows).
- `plot_results.py` — Optional Python/matplotlib script to generate PNG charts in `report/figures/`.
- `report/main.tex` — Completed LaTeX report source.
- `report/main.pdf` — Compiled PDF report.
- `report/figures/` — Generated PNG plots embedded in the report.
- `docs/MAC_Protocol_Simulation_Student_Guide.docx` — Assignment specification.

## Generating Plots (Optional)

If `matplotlib` is installed:

```bash
python3 plot_results.py
```

This writes `throughput.png`, `loss_rate.png`, `collisions.png`, `avg_delay.png`, and `crane_metrics.png` to `report/figures/`. You can also plot directly from `results.csv` in Excel or fill in the `pgfplots` templates inside `report/main.tex`.

## Submission Checklist

Archive the required files into `150240007_MAC_Project.zip`:
- `sim.c`
- `README.md`
- `results.csv`
- Compiled PDF report (3–4 pages) produced from `report/main.tex`
- (Optional) `plot_results.py` and generated figure images
