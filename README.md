# 🚦 Adaptive Traffic Light Controller — FPGA Edge AI

[![Platform](https://img.shields.io/badge/Platform-Xilinx%20Artix--7-red?style=flat-square&logo=xilinx)](https://www.xilinx.com/)
[![Board](https://img.shields.io/badge/Board-Basys3-blue?style=flat-square)](https://digilent.com/reference/programmable-logic/basys-3/start)
[![Tool](https://img.shields.io/badge/Tool-Vivado%202019.1-orange?style=flat-square)](https://www.xilinx.com/products/design-tools/vivado.html)
[![Language](https://img.shields.io/badge/Language-Verilog%20RTL-green?style=flat-square)](https://en.wikipedia.org/wiki/Verilog)
[![Status](https://img.shields.io/badge/Status-Bitstream%20Generated-brightgreen?style=flat-square)]()
[![Hackathon](https://img.shields.io/badge/FPGA%20Hackathon-Edge%20AI%20Challenge-purple?style=flat-square)]()

> A fully hardware-accelerated, density-aware traffic signal controller implemented in Verilog RTL on a Xilinx Artix-7 FPGA. Features adaptive green-time allocation, fairness aging, hardware watchdog with autonomous failsafe, and real-time 7-segment countdown display — running entirely on-chip at 100 MHz with no CPU or software dependency.

---

## 📋 Table of Contents

- [Overview](#overview)
- [Features](#features)
- [System Architecture](#system-architecture)
- [File Structure](#file-structure)
- [Hardware Requirements](#hardware-requirements)
- [Getting Started](#getting-started)
- [How It Works](#how-it-works)
  - [Adaptive Green Allocation](#adaptive-green-allocation)
  - [Fairness Aging Engine](#fairness-aging-engine)
  - [Watchdog & Failsafe](#watchdog--failsafe)
  - [7-Segment Display](#7-segment-display)
- [FSM State Encoding](#fsm-state-encoding)
- [IO Mapping — Basys3](#io-mapping--basys3)
- [Performance Results](#performance-results)
  - [Resource Utilization](#resource-utilization)
  - [Power Consumption](#power-consumption)
  - [Timing Analysis](#timing-analysis)
- [Demo Guide](#demo-guide)
- [Known Issues](#known-issues)
- [Future Work](#future-work)
- [Team](#team)

---

## Overview

Traditional traffic lights run on **fixed timers** — green for 30 seconds regardless of whether 50 cars or zero cars are waiting. This project replaces that blind fixed-cycle approach with a **real-time adaptive scheduler** that:

1. Reads live vehicle density from all four directions (North, East, South, West)
2. Allocates green time **proportional to traffic density**
3. Uses an **aging algorithm** to guarantee no road is ever starved
4. Monitors sensor/communication health and triggers an **autonomous failsafe** on fault
5. Displays a **live countdown** on the Basys3 7-segment display

Everything runs in synthesised hardware gates on a **Xilinx Artix-7 FPGA** — no processor, no OS, no firmware. Total on-chip power: **0.09 W**.

---

## Features

| Feature | Description |
|---|---|
| **Adaptive Allocation** | Green time ∝ vehicle density, clamped 10s – 60s |
| **Fairness Aging** | Waiting directions earn +1 priority/sec (max 15) — prevents starvation |
| **Hardware Watchdog** | Monitors `sensor_health` & `comm_health` independently |
| **Autonomous Failsafe** | Triggers after 5s fault → fixed N→E→S→W cycle (15s/5s) |
| **Self-Recovery** | Returns to adaptive mode automatically when health restored |
| **7-Seg Countdown** | Real-time phase timer display, ~1 kHz multiplex |
| **Live Demo Interface** | 16 switches for density, 2 buttons for fault injection |
| **Ultra Low Power** | 0.09 W total, 0.018 W dynamic — edge-deployable |

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                        top.v (Basys3)                       │
│                                                             │
│  SW[3:0]   ──► cars_N (8-bit) ──┐                          │
│  SW[7:4]   ──► cars_E (8-bit)   │                          │
│  SW[11:8]  ──► cars_S (8-bit)   ├──► traffic_light_fsm.v   │
│  SW[15:12] ──► cars_W (8-bit)   │         │                │
│  BTNU      ──► sensor_health ───┤    ┌────┴─────────────┐  │
│  BTND      ──► comm_health ─────┘    │   8-State FSM    │  │
│  BTNC      ──► rst                   │  ┌─────────────┐ │  │
│  CLK(W5)   ──► 100 MHz               │  │  Adaptive   │ │  │
│                                      │  │  Allocator  │ │  │
│                                      │  ├─────────────┤ │  │
│                                      │  │  Fairness   │ │  │
│  led[2:0]  ◄── led_N                 │  │  Aging Eng  │ │  │
│  led[5:3]  ◄── led_E                 │  ├─────────────┤ │  │
│  led[8:6]  ◄── led_S                 │  │  Watchdog   │ │  │
│  led[11:9] ◄── led_W                 │  │  & Failsafe │ │  │
│  led[12]   ◄── sensor_health         │  ├─────────────┤ │  │
│  led[13]   ◄── comm_health           │  │  7-Seg      │ │  │
│  led[15]   ◄── failsafe_mode         │  │  Driver     │ │  │
│  seg[6:0]  ◄── seg                   │  └─────────────┘ │  │
│  an[3:0]   ◄── an                    └──────────────────┘  │
└─────────────────────────────────────────────────────────────┘
```

---

## File Structure

```
real_traffic/
├── real_traffic.srcs/
│   ├── sources_1/new/
│   │   ├── traffic_light_fsm.v    # Core FSM — all intelligence here
│   │   └── top.v                  # Basys3 board wrapper
│   └── constrs_1/new/
│       └── basys3.xdc             # Pin constraints & clock definition
├── real_traffic.runs/
│   └── impl_1/                    # Vivado implementation outputs
│       └── top.bit                # Bitstream — ready to program
└── README.md
```

---

## Hardware Requirements

| Item | Specification |
|---|---|
| **FPGA Board** | Digilent Basys3 |
| **FPGA Device** | Xilinx Artix-7 — `xc7a35tcpg236-1` |
| **EDA Tool** | Xilinx Vivado 2019.1 or later |
| **Clock** | 100 MHz onboard oscillator (Pin W5) |
| **Power** | USB (500 mA) — total on-chip draw 0.09 W |

---

## Getting Started

### 1. Clone the Repository

```bash
git clone https://github.com/<your-username>/real_traffic.git
cd real_traffic
```

### 2. Open in Vivado

```tcl
# Launch Vivado and open project
open_project real_traffic/real_traffic.xpr
```

Or from the Vivado GUI: **File → Open Project** → select `real_traffic.xpr`

### 3. Program the Board (Bitstream Already Generated)

If you want to use the pre-built bitstream directly:

1. Connect Basys3 via USB
2. Open Vivado Hardware Manager: **Flow → Open Hardware Manager**
3. Click **Open Target → Auto Connect**
4. Click **Program Device** → select `real_traffic.runs/impl_1/top.bit`
5. Click **Program**

### 4. Re-Synthesize from Source (Optional)

```tcl
# In Vivado Tcl console
reset_run synth_1
launch_runs synth_1 -jobs 4
wait_on_run synth_1
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
```

---

## How It Works

### Adaptive Green Allocation

Every second, the controller computes proportional green time for each direction:

```
alloc_x = (cars_x × MAX_GREEN) / total_cars
```

- `MAX_GREEN` = 60 seconds, `MIN_GREEN` = 10 seconds
- Result is clamped: `MIN_GREEN ≤ alloc ≤ MAX_GREEN`
- If `total_cars = 0` → all directions get `MIN_GREEN` (equal sharing)
- **Effect:** a direction carrying 60% of traffic gets ~60% of the max green window

### Fairness Aging Engine

To prevent any road from being indefinitely ignored:

```
score_x = cars_x + age_x       // 9-bit addition
age_x  += 1  every second while direction x is not active
age_x   = 0  when direction x enters GREEN
age_x  capped at AGE_MAX = 15
```

The direction with `max(score_N, score_E, score_S, score_W)` is selected next. Even a zero-traffic road eventually wins via aging alone — **bounded wait time guaranteed**.

### Watchdog & Failsafe

```
system_healthy = sensor_health AND comm_health

Every sec_pulse:
  if (!system_healthy)  → fault_seconds++
  if (fault_seconds ≥ 5) → failsafe_mode = 1
  if (failsafe_mode AND system_healthy) → failsafe_mode = 0
```

**Failsafe mode:** ignores adaptive logic, cycles N→E→S→W with fixed 15s green / 5s yellow.  
**Self-recovery:** clears automatically the moment both health signals restore.

### 7-Segment Display

- Displays remaining seconds of the active phase as a 2-digit BCD countdown
- ~1 kHz digit multiplexing via 16-bit scan counter (`seg_scan_counter = 49,999`)
- Common-anode active-low encoding (Basys3 standard)
- Decimal point held off (`dp = 1`)

---

## FSM State Encoding

| State | Encoding | LED Output | Duration |
|---|---|---|---|
| `N_GREEN`  | `3'd0` | N=`100`, E/S/W=`001` | `alloc_N` (10–60s) |
| `N_YELLOW` | `3'd1` | N=`010`, E/S/W=`001` | 5s |
| `E_GREEN`  | `3'd2` | E=`100`, others=`001` | `alloc_E` (10–60s) |
| `E_YELLOW` | `3'd3` | E=`010`, others=`001` | 5s |
| `S_GREEN`  | `3'd4` | S=`100`, others=`001` | `alloc_S` (10–60s) |
| `S_YELLOW` | `3'd5` | S=`010`, others=`001` | 5s |
| `W_GREEN`  | `3'd6` | W=`100`, others=`001` | `alloc_W` (10–60s) |
| `W_YELLOW` | `3'd7` | W=`010`, others=`001` | 5s |

LED bit mapping: `[2]` = GREEN, `[1]` = YELLOW, `[0]` = RED

---

## IO Mapping — Basys3

### Inputs

| Signal | Pin | Description |
|---|---|---|
| `clk` | W5 | 100 MHz system clock |
| `btnC` | U18 | Synchronous reset → `N_GREEN` |
| `btnU` | T18 | Sensor fault inject (active HIGH = fault) |
| `btnD` | U17 | Comm fault inject (active HIGH = fault) |
| `sw[3:0]` | V17–W17 | North vehicle density (4-bit) |
| `sw[7:4]` | W15–W13 | East vehicle density (4-bit) |
| `sw[11:8]` | V2–R3 | South vehicle density (4-bit) |
| `sw[15:12]` | W2–R2 | West vehicle density (4-bit) |

### Outputs

| Signal | Pins | Description |
|---|---|---|
| `led[2:0]` | U16, E19, U19 | North: G / Y / R |
| `led[5:3]` | V19, W18, U15 | East: G / Y / R |
| `led[8:6]` | U14, V14, V13 | South: G / Y / R |
| `led[11:9]` | V3, W3, U3 | West: G / Y / R |
| `led[12]` | P3 | Sensor health status |
| `led[13]` | N3 | Comm health status |
| `led[15]` | L1 | Failsafe mode active |
| `seg[6:0]` | W7–U7 | 7-segment segments |
| `an[3:0]` | U2–W4 | 7-segment digit enables |
| `dp` | V7 | Decimal point (always OFF) |

---

## Performance Results

### Resource Utilization

> Source: Vivado post-implementation report — `xc7a35tcpg236-1`

| Resource | Used | Available | Utilization |
|---|---|---|---|
| Slice LUTs | 714 (FSM: 680) | 20,800 | **3%** |
| Slice Registers | 95 | 41,600 | **<1%** |
| Slices | 251 | 8,150 | **3%** |
| Block RAM | 0 | 50 | **0%** |
| Bonded IOBs | 48 | 106 | 45% |
| BUFIO | 1 | 20 | 5% |

✅ **97% of FPGA fabric remains free** — headroom for multi-intersection expansion, UART telemetry, or camera pre-processing.

### Power Consumption

> Source: Vivado post-route power analysis (vectorless estimation)

| Component | Power | Share |
|---|---|---|
| **Total On-Chip** | **0.09 W** | 100% |
| Dynamic | 0.018 W | 20% |
| — Clocks | 0.002 W | 10% of dynamic |
| — Signals | 0.007 W | 38% of dynamic |
| — Logic | 0.008 W | 43% of dynamic |
| — I/O | 0.002 W | 9% of dynamic |
| Device Static | 0.072 W | 80% |
| Junction Temp | 25.4°C | Margin: 59.6°C |

✅ Suitable for solar-powered or battery-backed edge deployments.

### Timing Analysis

> Source: Vivado post-route Design Timing Summary — 100 MHz constraint

| Metric | Result | Status |
|---|---|---|
| Worst Negative Slack (WNS) | -0.723 ns | ⚠️ 6 failing endpoints |
| Total Negative Slack (TNS) | -3.270 ns | ⚠️ Setup violations |
| Worst Hold Slack (WHS) | +0.181 ns | ✅ All hold paths met |
| Total Hold Slack (THS) | 0.000 ns | ✅ |
| Worst Pulse Width Slack | +4.500 ns | ✅ |

> **Note on timing violations:** 6 setup endpoints fail at 100 MHz due to the combinational integer division (`cars_x * MAX_GREEN / total_cars`) being synthesised without pipelining. All hold paths pass. The design functions correctly on hardware. Planned fix: pipeline the division across two clock cycles, or reduce the clock constraint to ~95 MHz to recover setup margin. See [Known Issues](#known-issues).

---

## Demo Guide

### Normal Adaptive Operation

1. Program the board and ensure all switches are **OFF** (zero density)
2. Observe equal cycling: N → E → S → W, each with minimum green time (10s)
3. Flip `SW[3:0]` all **ON** → North density maximised
4. Observe North green phase extend — East/South/West shorten proportionally
5. Watch the 7-segment display count down the active phase in real time

### Failsafe Injection

1. Press and **hold** `BTNU` — `LED[12]` goes OFF (sensor fault injected)
2. Count 5 seconds — `LED[15]` illuminates (**failsafe mode active**)
3. Observe the fixed N→E→S→W cycle (15s green, 5s yellow) — adaptive logic suspended
4. **Release** `BTNU` — health restores, `LED[15]` goes OFF (**self-recovery**)
5. Adaptive operation resumes automatically

### Reset

Press `BTNC` at any time → FSM returns to `N_GREEN`, all counters cleared.

---

## Known Issues

| Issue | Severity | Description | Fix |
|---|---|---|---|
| Setup timing violation | Medium | WNS = -0.723 ns at 100 MHz (6 endpoints) | Pipeline division or reduce clock to 95 MHz |
| Division in RTL | Medium | `(cars_x * MAX_GREEN) / total_cars` is combinational — long critical path | Replace with registered multi-cycle division |
| Vectorless power estimate | Low | Power confidence = Low (no switching activity file) | Run post-sim power analysis with VCD file |

---

## Future Work

- [ ] **Fix timing violations** — pipeline the adaptive allocation division across 2 clock cycles
- [ ] **Multi-intersection coordination** — instantiate 2nd FSM, synchronise phase cycles (97% LUT headroom available)
- [ ] **UART telemetry** — stream real-time state, phase timer, and density data to a host PC
- [ ] **AXI-Lite interface** — connect to Zynq SoC for hybrid hardware/software city-scale management
- [ ] **Real sensor interface** — replace switch inputs with UART/SPI receiver for loop detector or camera analytics data
- [ ] **Emergency vehicle preemption** — dedicated interrupt input to immediately force green on a priority direction

---

## Team

| Name | Role |
|---|---|
| Naren | RTL Design, FSM Architecture, Vivado Implementation |
| teammate | (add name and role) |

**Institution:** B.E./B.Tech — ECE/EEE, Final Year  
**Submission:** FPGA Hackathon — Edge AI Challenge

---

## License

This project is submitted as part of an academic hackathon. All RTL source files are original work by the team.

---

<p align="center">
  <b>Built with Verilog RTL · Xilinx Vivado 2019.1 · Digilent Basys3</b><br>
  <i>Hardware-accelerated Edge AI for Smart Traffic Management</i>
</p>
