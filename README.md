# High-Speed Front-to-Rear Line-Scan Camera Synchronization & 63-Channel Ejector Control System

## Overview
This repository contains the complete hardware schematic, system design report, Bill of Materials (BOM), and synthesizable Verilog RTL verification suite for synchronizing two 4096-pixel line-scan cameras (Front Master and Rear Slave) over a 5-meter differential link in a high-throughput optical rice sorting system (1 ton/hour/chute, ~220M grains/hour, 4–5 m/s free-fall velocity).

### Key Specifications & Achievements
* **1-Pixel (25 ns) Synchronization Accuracy:** A single `100 ns` (`4`-clock) `LINE_SYNC` Start-of-Line pulse locks the Rear Slave's `40 MHz` domain with 0 clocks (0 ns) steady-state skew across symmetric link delays (`0–5` clocks) and a verified ±1 clock (±25 ns) inter-pair skew margin.
* **Zero-Skew 63-Channel Ejector Actuation:** Serial packets transmitted at `10 Mbit/s` (`9.725 µs` total latency, preserving >82% margin inside the `56 µs` line budget) are buffered, CRC-8 verified, and latched simultaneously onto all 63 ejector outputs (`ejector_out[62:0]`) on a single rising edge of `clk_40m`.
* **Glitch-Free Pneumatic Valve Hold:** Per-channel re-triggerable `1.1 ms` (`44,000`-clock) hold timers prevent valve chatter during consecutive `56 µs` defect detections.
* **Industrial Hardware Signal Integrity:** Uses TI `SN75C1168` differential transceivers over off-the-shelf shielded Cat5e/Cat6 RJ45 cabling (`100 Ω`), `120 Ω` differential receiver termination (`R1`–`R4`), and `1 kΩ / 2 kΩ` resistive dividers (`R5`–`R10`) protecting the `3.3V` Xilinx Zynq-70xx SOM I/O banks.

## Repository Structure

├── 01_CynLr_Camera_Communication_Design.pdf   # KiCad 10 Schematic PDF (0 ERC errors)
├── 02_System_Design_and_BOM_Report.pdf        # Complete Architecture, Timing Analysis & BOM with Datasheets
├── 03_Kicad_Project_Files/                    # Native KiCad schematic (.kicad_sch) & project (.kicad_pro)
└── 04_CynLr_Verilog_Simulation/               # Synthesizable Verilog RTL, Self-Checking Testbench & Waveforms
    ├── front_master_tx.v                      # Front Camera Master TX (56 µs timer, 96-bit framer, CRC-8)
    ├── rear_slave_rx.v                      # Rear Camera Slave RX (LINE_SYNC edge lock, zero-skew 63-ch latch)
    ├── sync_system_top.v                      # Top-level differential link & cable delay model
    ├── sync_system_tb.v                       # Automated self-checking testbench (5 test suites + skew sweeps)
    ├── simulation_results.txt                 # Icarus Verilog (iverilog / vvp) PASS log
    └── *.png                                  # GTKWave verification waveforms

## RJ45 Differential Link Pinout (TIA-568B)

| RJ45 Pins | Differential Pair | Signal Name | Direction | Function |
| :---      | :---              | :---        | :---      | :---     |
| **Pins 1 & 2** | Pair 1 (`TX1+` / `TX1-`) | `LINE_SYNC` | Master → Slave | Single `100 ns` (`4`-clock) Start-of-Line pulse simultaneous with Bit 0 on `LINK_DATA` |
| **Pins 3 & 6** | Pair 2 (`TX2+` / `TX2-`) | `LINK_DATA` | Master → Slave | `10 Mbit/s` (`100 ns` bit cell) serial packet (Sync Preamble, Cmd, 63-bit Mask, Expansion, CRC-8) |
| **Pins 4 & 5** | Pair 3 (`RX1+` / `RX1-`) | `STATUS_FROM_REAR` | Slave → Master | Slave readiness, sync lock confirmation, and CRC-8 frame ACK |
| **Pins 7 & 8** | Pair 4 (`RX2+` / `RX2-`) | `AUX_RSVD` | Bidirectional | Reserved for future telemetry, valve pressure PWM duration, or fault flags |

## Simulation & Waveform Verification
### 1. 56 µs Line Cycle & `LINE_SYNC` Pulse Timing
![56 us Line Cycle Overview](04_CynLr_Verilog_Simulation/01_56us_line_cycle_overview.png)

### 2. Zero-Skew 63-Channel Ejector Latch (`25 ns` Resolution)
![Zero-Skew 63-Channel Latch](04_CynLr_Verilog_Simulation/02_zero_skew_63ch_ejector_latch.png)

### 3. Full 3.89 ms Simulation (CRC-8 Error Rejection & 1.1 ms Valve Hold)
![Full Simulation Waveform](04_CynLr_Verilog_Simulation/03_full_simulation_all_tests_waveform.png)

### Running the Simulation Locally (Icarus Verilog)
```bash
cd 04_CynLr_Verilog_Simulation
iverilog -g2001 -Wall -o sim.vvp front_master_tx.v rear_slave_rx.v sync_system_top.v sync_system_tb.v
vvp sim.vvp
```
