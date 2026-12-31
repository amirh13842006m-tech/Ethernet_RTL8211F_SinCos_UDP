# FPGA Real-Time UDP Sine/Cosine DDS & Live Oscilloscope (RTL8211F + PyQtGraph)

[![VHDL](https://img.shields.io/badge/HDL-VHDL--93%2F2008-blue.svg)](#repository-structure)
[![Target FPGA](https://img.shields.io/badge/FPGA-Xilinx%20Zynq--7020%20(xc7z020clg400--1)-red.svg)](#hardware-verification--implementation-results)
[![PHY](https://img.shields.io/badge/PHY-Realtek%20RTL8211F(I)%20RGMII-green.svg)](#system-architecture)
[![GUI](https://img.shields.io/badge/GUI-Python%20PyQt5%20%7C%20PyQtGraph-3776AB.svg)](#live-hardware-oscilloscope-capture)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A **hardware-verified, pure-VHDL real-time Q1.15 Sine/Cosine Direct Digital Synthesizer (DDS) controlled and monitored over Gigabit Ethernet UDP/IPv4**, paired with a multi-threaded **Python (PyQt5 / PyQtGraph) real-time desktop oscilloscope**.

Built directly on top of the verified, zero-license pure-VHDL Ethernet core from [**`amirh13842006m-tech/Ethernet_RTL8211F`**](https://github.com/amirh13842006m-tech/Ethernet_RTL8211F) (`rtl8211f_udp_core`), this project demonstrates a complete end-to-end closed-loop FPGA ↔ PC networking workflow on a **Xilinx Zynq-7020 (`xc7z020clg400-1`)**:

1. The desktop GUI sends **5-byte Little-Endian control frames** (`START` / `STOP` + signed 16-bit frequency step) over UDP to the FPGA.
2. The FPGA strictly validates each incoming command, latches the host's `MAC / IP / UDP Port` automatically, and updates the hardware DDS phase increment live without dropping packets.
3. The FPGA generates **phase-continuous Q1.15 Sine & Cosine blocks**, packs them into **strictly framed `(8 + 6*K)`-byte Little-Endian UDP payloads**, and streams them back to the GUI for real-time visualization and packet integrity telemetry.

---

## Key Features

- **100% Pure-RTL Hardware Stack (Zero Paid IP Licenses, 0 DSP Slices)**:
  - Powered by [`rtl8211f_udp_core`](https://github.com/amirh13842006m-tech/Ethernet_RTL8211F) (1000/100/10 Mbps RGMII + IEEE 802.3 MAC + BRAM Async CDC FIFO + Hardware ARP & ICMP Ping + Decoupled UDP/IPv4 RX & TX).
  - Xilinx UG949 / UG901 compliant RTL throughout: clock-only sensitivity lists, active-high synchronous resets, zero variables, zero custom functions, zero booleans, and 100% integer/positive generics.
- **High-Accuracy Zero-DSP Q1.15 Sin/Cos DDS (`dds_sincos_q15`)**:
  - 257-entry Quarter-Wave ROM (`16-bit y0` + `8-bit dy`) with **6-bit rounded linear interpolation**.
  - **< 1.03 LSB maximum error** across all 65,536 phase angles (**> 90 dB SFDR**), fixed 4-clock latency, 1 sample/clock throughput, **0 DSP48 slices**.
  - Supports **signed 16-bit frequency steps (`-32767` to `+32767`)** — enabling positive, zero, and negative phase progression with phase continuity across consecutive UDP packets.
- **Strict Framed Binary UDP Protocol**:
  - **PC → FPGA (`udp_cmd_parser`)**: Validates exact 5-byte length, header (`0xAA`), command (`0xAB` START / `0xCD` STOP), and footer (`0xBB`). Malformed or wrong-length frames are cleanly rejected with zero side effects.
  - **FPGA → PC (`udp_sincos_tx_engine`)**: Zero-bubble AXI4-Stream packetizer supporting configurable `K = 1..244` samples/packet (up to full `1472 B` Ethernet MTU), per-sample separators (`0xCC` / `0xDD`), mid/end sync markers (`0xABCD` / `0xCDEF` LE), and automatic reply routing to the host's UDP port.
- **Real-Time Desktop Oscilloscope (`python/fpga_sincos_monitor.py`)**:
  - Dedicated `QThread` UDP receiver with strict offset-based NumPy decoding (no blind byte scanning) and a thread-safe circular ring buffer (`~33 FPS` PyQtGraph rendering).
  - Live hex command preview, Start/Stop mode toggle, configurable rolling window (`50` to `100,000` samples), Pause/Resume/Clear plot, live valid/invalid packet counters, receive rate (`pkt/s`), and timestamped event/error log.
- **Hardware-Verified Timing & Power**:
  - Clean timing closure on `xc7z020clg400-1` (**WNS `+0.373 ns`**, **WHS `+0.037 ns`**, **0 failed routes**), total on-chip power **`0.332 W`** (`28.8 °C` junction temp), and **0 invalid packets** across 7,423+ live hardware frames.

---

## System Architecture

```mermaid
flowchart LR
    subgraph PC["Host PC — Python GUI (PyQt5 + PyQtGraph)"]
        GUI_TX["Command Builder\n5B LE Frame (START/STOP + int16 step)"]
        GUI_RX["QThread UDP Receiver\nStrict Offset Parser + Ring Buffer"]
        GUI_PLOT["Real-Time Oscilloscope\nSine (0xCC) & Cosine (0xDD) Q1.15"]
        GUI_RX --> GUI_PLOT
    end

    subgraph ETH["rtl8211f_udp_core (125 MHz — from Ethernet_RTL8211F)"]
        PHY["RTL8211F RGMII + MDIO\nODDR / IDDR / IDELAYE2"]
        MAC["IEEE 802.3 TX/RX MAC\n+ 8 KB BRAM Async CDC FIFO"]
        ARP["Hardware ARP & ICMP Ping\nResponder"]
        UDP_RX["eth_udp_rx\nPort 5000 Filter + Pad Strip"]
        UDP_TX["eth_udp_tx + TX Arbiter\nPipelined IPv4 Checksum"]
        PHY <--> MAC
        MAC --> ARP
        MAC --> UDP_RX
        ARP --> UDP_TX
        UDP_TX --> MAC
    end

    subgraph APP["eth_sincos_udp_app (125 MHz User Domain)"]
        CMD["udp_cmd_parser\nValidates 5B Frame & Latches\nrun_en, freq_step, PC MAC/IP/Port"]
        DDS["dds_sincos_q15\n4-Stage Quarter-Wave LUT\n+ Linear Interpolation (0 DSP)"]
        TXE["udp_sincos_tx_engine\nBlock RAM Buffer + Zero-Bubble\n(8 + 6*K) Framed Packetizer"]
        CMD -- "run_en, freq_step,\ndst MAC/IP/Port" --> TXE
        TXE <--> DDS
    end

    GUI_TX -- "UDP -> 192.168.1.50:5000" --> PHY
    UDP_RX -- "m_udp_rx_*" --> CMD
    TXE -- "s_udp_tx_*" --> UDP_TX
    PHY -- "UDP -> PC:5001 (608B @ 50 pkt/s)" --> GUI_RX
```

---

## Bidirectional Binary UDP Protocol

All multi-byte fields use **Little-Endian** byte ordering.

### 1. Control Command Frame (`PC → FPGA`, Exact 5 Bytes)

Sent to FPGA UDP port **`5000`** (`G_UDP_PORT`). Any packet whose length is not strictly 5 bytes or that fails header, command, or footer checks is silently ignored (`o_cmd_err` pulsed).

| Byte Offset | Field | Type / Value | Description |
| :---: | :--- | :--- | :--- |
| `0` | `HEADER` | `uint8` (`0xAA`) | Start-of-frame delimiter |
| `1` | `COMMAND` | `uint8` (`0xAB` / `0xCD`) | `0xAB` = **START** streaming, `0xCD` = **STOP** streaming & reset phase to `0` |
| `2..3` | `FREQ_STEP` | `int16` (Little-Endian) | Signed phase step $\Delta\phi \in [-32767, +32767]$ (`[LSB, MSB]`) |
| `4` | `FOOTER` | `uint8` (`0xBB`) | End-of-frame delimiter (`tlast = '1'`) |

**Example**: `START` with `freq_step = 100` (`0x0064`):
```text
[AA AB 64 00 BB]
```

On every valid command, `udp_cmd_parser` automatically latches the sender's **source MAC, source IPv4 address, and source UDP port** (e.g., `5001`), so the FPGA streams waveforms directly back to the active GUI socket without hardcoding host IP/MAC addresses.

### 2. Waveform Stream Frame (`FPGA → PC`, Exact `8 + 6*K` Bytes)

With the default `G_SAMPLES_PER_PKT = 100`, each UDP payload is **`608 bytes`** (`8 + 6 × 100`), transmitted every `20 ms` (**`50 pkt/s`** = **`5,000 samples/s`**). Maximum supported `K` is `244` (`1,472 bytes`, fitting inside a standard 1500-byte Ethernet MTU without IP fragmentation).

| Byte Offset | Size (B) | Field | Encoding / Value | Description |
| :---: | :---: | :--- | :--- | :--- |
| `0` | `1` | `HEADER` | `0xAA` | Start-of-frame byte |
| `1..2` | `2` | `K` | `uint16` LE (`[K_LSB, K_MSB]`) | Number of samples per channel (`1..244`, default `100`) |
| `3 .. 3+3K-1` | `3*K` | `SINE_BLOCK` | `K × [0xCC, sin_LSB, sin_MSB]` | `K` tagged Q1.15 signed `int16` LE Sine samples |
| `3+3K .. 4+3K` | `2` | `MID_MARKER` | `0xCD 0xAB` (`0xABCD` LE) | Mid-frame sync marker (configurable via generics) |
| `5+3K .. 5+6K-1` | `3*K` | `COSINE_BLOCK` | `K × [0xDD, cos_LSB, cos_MSB]` | `K` tagged Q1.15 signed `int16` LE Cosine samples |
| `5+6K .. 6+6K` | `2` | `END_MARKER` | `0xEF 0xCD` (`0xCDEF` LE) | End-of-samples sync marker (configurable via generics) |
| `7+6K` | `1` | `FOOTER` | `0xBB` | End-of-frame byte (`tlast = '1'`) |

### Q1.15 Scaling & Frequency Relationship

Each 16-bit signed sample $x \in [-32767, +32767]$ represents a normalized floating-point amplitude:

$$x_{\text{float}} = \frac{x_{\text{int16}}}{32768.0} \in [-1.0, +1.0)$$

Given the packet cadence $f_{\text{pkt}} = \frac{125\,\text{MHz}}{\text{G\_PKT\_PERIOD\_CLKS}}$ and effective sample rate $f_s = K \cdot f_{\text{pkt}}$, the synthesized waveform frequency for a signed step $\Delta\phi$ is:

$$f_{\text{out}} = \frac{|\Delta\phi|}{65536} \cdot f_s \qquad \left(\text{samples per cycle} = \frac{65536}{|\Delta\phi|}\right)$$

- **Default Hardware Example** (`K = 100`, `G_PKT_PERIOD_CLKS = 2,500,000` → `50 pkt/s`, $f_s = 5{,}000\text{ Sa/s}$):
  - `step = 100` → $f_{\text{out}} \approx 7.63\text{ Hz}$ (`655.36` samples/cycle)
  - `step = 200` → $f_{\text{out}} \approx 15.26\text{ Hz}$ (`327.68` samples/cycle)
  - Negative `step` (e.g., `-100`) reverses the phase direction ($\sin(-\theta) = -\sin(\theta)$, $\cos(-\theta) = +\cos(\theta)$) smoothly.

---

## DDS Pipeline Architecture (`dds_sincos_q15.vhd`)

Rather than consuming DSP48 multipliers or large full-wave ROMs, `dds_sincos_q15` implements a **4-stage pipelined quarter-wave interpolating DDS**:

| Pipeline Stage | Operation | Detail |
| :---: | :--- | :--- |
| **Stage 1** | Quadrant Folding | Maps 16-bit unsigned phase (`0..65535`) to quarter-wave angle `u ∈ [0..16384]` + sign bit for both `sin(θ)` and `cos(θ) = sin(θ + π/2)` simultaneously |
| **Stage 2** | Quarter-Wave LUT Lookup | Reads packed 24-bit entry (`16-bit y0` + `8-bit dy`) from a 257-entry ROM (`[0, π/2]`) using upper 9 bits `u[14:6]` |
| **Stage 3** | Rounded Linear Interpolation | Computes `(dy × u[5:0]) + 32` (6-bit fractional interpolation with `+0.5 LSB` rounding) |
| **Stage 4** | Magnitude Add & Sign | Forms `mag = y0 + (prod >> 6)` and applies quadrant sign to output exact Q1.15 `o_sin` and `o_cos` (`[-32767, +32767]`) |

- **Precision**: `< 1.03 LSB` worst-case error across all 65,536 phase angles (`> 90 dB` SFDR)
- **Latency / Throughput**: Fixed 4 clock cycles / 1 `(sin, cos)` pair per clock cycle
- **DSP Utilization**: **0 DSP48 slices**

---

## Hardware Verification & Implementation Results

### Test Platform
- **FPGA**: Xilinx Zynq-7020 (`xc7z020clg400-1`)
- **PHY**: Realtek RTL8211F(I) Gigabit RGMII PHY (`G_RX_IDELAY_EN = 1`, `G_RX_IDELAY_TAPS = 18`)
- **Toolchain**: AMD/Xilinx Vivado 2025
- **Top-Level Design**: `eth_sincos_udp_top`
- **Host Application**: [`python/fpga_sincos_monitor.py`](python/fpga_sincos_monitor.py) (Host `192.168.1.10:5001` ↔ FPGA `192.168.1.50:5000`)

### Live Hardware Oscilloscope Capture

![Real-Time FPGA UDP Sine/Cosine Monitor Running on Live Zynq-7020 Hardware](image/gui_realtime_monitor.png)

- **Captured Live Telemetry**: **`7,423` valid packets**, **`0` invalid packets**, **`50.0 pkt/s`** steady streaming rate, **`Last K Received: 100`**, **`Last Error: None`**.
- **Dynamic Live Control Verified**: The event log demonstrates real-time frequency stepping (`step = 200 → 100 → 50 → 25 → 12 → 6 → 3 → 1 → 100`), listener stop/restart, and crisp 90°-quadrature Sine (`0xCC`) & Cosine (`0xDD`) waveforms across a 3,800-sample rolling window.

### Vivado Timing Closure & Resource Utilization (`xc7z020clg400-1`)

![Vivado 2025 Synthesis and Implementation Timing and Utilization Summary](image/vivado_timing_utilization.png)

| Stage (Vivado 2025) | WNS (ns) | TNS (ns) | WHS (ns) | THS (ns) | WBSS (ns) | TPWS (ns) | Failed Routes | Total Power (W) | LUT | BRAM | URAM | DSP |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Synthesis (Core + DDS App)** | — | — | — | — | — | — | — | — | **1,660** | **5.0** | **0** | **0** |
| **Implementation (with `ila_mdio_ctrl` Debug Hub)** | **+0.373** | **0.000** | **+0.037** | **0.000** | **9.002** | **0.000** | **0** | **0.332** | 6,240 | 8.0 | 0 | 0 |

> **Notes**:
> - The implementation row includes the on-chip `ila_mdio_ctrl` + Vivado Debug Hub instantiated inside `phy_mdio_ctrl.vhd` (inherited directly from [`Ethernet_RTL8211F`](https://github.com/amirh13842006m-tech/Ethernet_RTL8211F)). Removing `ila_mdio_ctrl` for production builds reduces implemented utilization to the compact ~`1.66k LUT / 5 BRAM / 0 DSP` footprint shown in the Synthesis row (FF column in the screenshot is clipped after the first 3 digits: `182x` synth / `952x` impl).
> - Zero DSP slices are required for the entire Gigabit Ethernet + UDP + Q1.15 DDS pipeline.

### On-Chip Power Analysis (`xc7z020clg400-1`)

![Vivado 2025 Post-Implementation On-Chip Power Report](image/vivado_power_report.png)

- **Total On-Chip Power**: **`0.332 W`**
  - **Dynamic Power**: **`0.222 W` (67%)** — MMCM `0.107 W` (48%), Clocks `0.048 W` (22%), I/O `0.023 W` (10%), BRAM `0.016 W` (7%), Signals `0.015 W` (7%), Logic `0.013 W` (6%)
  - **Device Static Power**: **`0.110 W` (33%)**
- **Thermal Margin**: Junction temperature **`28.8 °C`** (`56.2 °C` / `4.7 W` thermal margin at `25.0 °C` ambient, effective $\theta_{JA} = 11.5\text{ °C/W}$).

### Device Floorplan (`xc7z020clg400-1`)

![Vivado 2025 Implemented Device Floorplan on Zynq-7020](image/vivado_device_floorplan.png)

---

## Self-Checking End-to-End Simulation Testbench

[`vivado/sim/tb_eth_sincos_udp.vhd`](vivado/sim/tb_eth_sincos_udp.vhd) verifies the entire Ethernet MAC + Async CDC (`125.00 MHz` TX vs `123.46 MHz` RX) + ARP/Ping + UDP RX/TX + TX Arbiter + `eth_sincos_udp_app` stack using the **exact same offset-based parsing rules** as the Python GUI, checking IEEE 802.3 CRC-32, IPv4 header checksum (`0xFFFF`), UDP header ports/lengths, framing markers, and mathematical Q1.15 Sine/Cosine accuracy (`<= 2 LSB` tolerance):

| Test | Scenario Verified | Pass Criteria |
| :---: | :--- | :--- |
| **1** | Idle Silence Before Start | Zero packets transmitted while stopped |
| **2** | Malformed Command Rejection | Rejects bad header (`0x55`), bad command (`0xEE`), bad footer (`0xFF`), short (4B), and long (6B) packets |
| **3** | Positive Step (`+16384 = fs/4`) & Continuity | Exact `8 + 6*K` framing, valid CRC-32 & IPv4 checksum, exact Q1.15 Sin/Cos, seamless phase continuity across Packet #1 → #2 |
| **4** | Negative Frequency Step (`-1234`) | Exact reverse phase progression & Q1.15 accuracy across consecutive packets |
| **5** | Boundary Extreme Step (`-32767`) | Exact signed 16-bit boundary handling |
| **6** | Stop Command (`0xCD`) | Clean termination with zero TX MAC underrun and complete silence afterwards |
| **7** | ARP Coexistence & Clean Restart (`+1000`) | Responds to 42B ARP Request with valid 60B ARP Reply, then restarts cleanly at phase `0` |
| **8** | 100 Mbps Backpressure Stress (`tready` 1-in-10) | Zero-bubble TX under 10× MAC backpressure with exact framing and zero underrun |

---

## Repository Structure

```text
Ethernet_RTL8211F_SinCos_UDP/
├── README.md                                       # Complete documentation & setup guide
├── LICENSE                                         # MIT License
├── .gitignore                                      # Vivado / Python / IDE ignore rules
├── image/
│   ├── gui_realtime_monitor.png                    # Live PyQtGraph oscilloscope hardware capture
│   ├── vivado_timing_utilization.png               # Vivado 2025 timing closure & utilization summary
│   ├── vivado_power_report.png                     # Vivado 2025 post-implementation power report (0.332 W)
│   └── vivado_device_floorplan.png                 # Zynq-7020 (xc7z020clg400-1) implemented floorplan
├── python/
│   ├── fpga_sincos_monitor.py                      # Real-time UDP Sine/Cosine GUI (PyQt5 / PySide6 + PyQtGraph)
│   └── requirements.txt                            # Python dependencies (numpy, PyQt5, pyqtgraph)
└── vivado/
    ├── src/
    │   ├── eth_sincos_udp_top.vhd                  # ★ Hardware top-level (clk_wiz_0 + UDP Core + Sin/Cos App)
    │   ├── eth_sincos_udp_app.vhd                  # User application wrapper (Parser + TX Engine)
    │   ├── dds_sincos_q15.vhd                      # 4-stage Quarter-Wave Q1.15 Sin/Cos DDS (0 DSP)
    │   ├── udp_cmd_parser.vhd                      # Strict 5-byte LE UDP command parser
    │   ├── udp_sincos_tx_engine.vhd                # Phase-continuous block generator & framed UDP packetizer
    │   ├── rtl8211f_udp_core.vhd                   # Reusable Gigabit Ethernet + UDP core (from Ethernet_RTL8211F)
    │   ├── rst_sync.vhd                            # Block 1: Sync reset synchronizer
    │   ├── phy_reset_ctrl.vhd                      # Block 1: RTL8211F reset sequencer
    │   ├── rgmii_tx_clk_gen.vhd                    # Block 1: Multi-speed TX clock enable & DDR gen
    │   ├── phy_clk_rst_top.vhd                     # Block 1: Clock & reset top-level
    │   ├── mdio_master.vhd                         # Block 2: IEEE 802.3 Clause 22 MDIO master
    │   ├── phy_mdio_ctrl.vhd                       # Block 2: PHYID check & auto link/speed poller
    │   ├── rgmii_tx.vhd                            # Block 3: RGMII v2.0 TX (Xilinx ODDR)
    │   ├── rgmii_rx.vhd                            # Block 3: RGMII v2.0 RX (IDDR + IDELAYE2/IDELAYCTRL)
    │   ├── rgmii_if_top.vhd                        # Block 3: RGMII PHY interface top-level
    │   ├── eth_crc32.vhd                           # Block 4: Parallel 8-bit IEEE 802.3 CRC-32
    │   ├── eth_mac_tx.vhd                          # Block 4: IEEE 802.3 TX MAC
    │   ├── eth_mac_rx.vhd                          # Block 4: IEEE 802.3 RX MAC
    │   ├── eth_mac_top.vhd                         # Block 4: Ethernet MAC top-level
    │   ├── eth_axis_async_fifo.vhd                 # Block 5A: Packet-mode 8 KB BRAM Async CDC FIFO
    │   ├── eth_arp_ping_responder.vhd              # Block 5B: Hardware ARP & ICMP Ping responder
    │   ├── eth_udp_rx.vhd                          # Block 6A: IPv4/UDP RX parser & padding stripper
    │   ├── eth_udp_tx.vhd                          # Block 6B: IPv4/UDP TX packetizer
    │   └── eth_axis_tx_arbiter.vhd                 # Block 6C: 2-to-1 packet-atomic TX arbiter
    ├── sim/
    │   └── tb_eth_sincos_udp.vhd                   # Self-checking 8-test end-to-end simulation testbench
    ├── constrs/
    │   └── xc7z020_rtl8211f_sincos.xdc             # Verified Zynq-7020 pinout & RGMII/CDC constraints
    ├── ip/
    │   ├── clk_wiz_0.xci                           # Vivado Clocking Wizard (50M -> 100M / 125M / 125M+90° / 200M)
    │   └── ila_mdio_ctrl.xci                       # Vivado ILA IP used by phy_mdio_ctrl.vhd
    └── scripts/
        └── add_sincos_project_sources.tcl          # One-command Vivado Tcl project source import script
```

---

## Quick-Start Guide

### 1. Build & Program FPGA (Vivado)

1. Create a new RTL Vivado project targeting **`xc7z020clg400-1`** (or your Zynq-7000 / 7-Series board).
2. In the **Vivado Tcl Console**, import all 24 VHDL sources, IP cores (`clk_wiz_0.xci`, `ila_mdio_ctrl.xci`), XDC constraints, and the testbench in one command:
   ```tcl
   source <path-to-repo>/vivado/scripts/add_sincos_project_sources.tcl
   ```
3. *(Optional)* Run Behavioral Simulation to verify all 8 automated tests in `tb_eth_sincos_udp`.
4. Run **Generate Bitstream** and program the FPGA via Vivado Hardware Manager.

> **Clocking Wizard (`clk_wiz_0`) Reference** (50 MHz input on pin `U18`):
> - `sys_clk` = `100 MHz` (`0°`) — MDIO & PHY reset sequencer
> - `tx_clk_125m` = `125 MHz` (`0°`) — RGMII TX, MAC, UDP Core & Sin/Cos DDS application clock
> - `tx_clk_125m_90` = `125 MHz` (`+90°`) — RGMII TXC clock (for `TXDLY = 0` PHY strap)
> - `ref_clk_200m` = `200 MHz` (`0°`) — `IDELAYCTRL` reference clock

### 2. Configure Host Ethernet Adapter

Connect the FPGA board directly to your PC Ethernet port and configure a static IPv4 address on the `192.168.1.0/24` subnet:

- **Host IP**: `192.168.1.10`
- **Subnet Mask**: `255.255.255.0`

Verify physical link, ARP, and ICMP Ping before launching the GUI:

```powershell
ping 192.168.1.50
arp -a
```

You should see sub-millisecond ping replies and MAC address `02-00-00-11-22-33` resolved in the ARP table.

### 3. Install Python Dependencies & Launch the Oscilloscope GUI

```powershell
pip install -r python/requirements.txt
python python/fpga_sincos_monitor.py
```

### 4. Operating the GUI

1. Verify **Target / FPGA IP** = `192.168.1.50`, **Target / FPGA Port** = `5000`, and **Local Bind Port** = `5001` (pre-configured by default).
2. Click **Start Listening** to open the background UDP receiver thread on `0.0.0.0:5001`.
3. Set **Frequency Step (int16)** (e.g., `100`), select **START (`0xAB`)**, and click **Send**.
4. Observe the live Q1.15 Sine & Cosine waveforms, adjust **Frequency Step** on the fly (including negative values) and click **Send** to update frequency seamlessly, or switch to **STOP (`0xCD`)** and click **Send** to halt streaming.
5. On-board diagnostic LEDs confirm live traffic: `o_led_udp_rx` (pin `R19`) toggles on every valid 5-byte command received, and `o_led_udp_tx` (pin `V13`) toggles on every Sin/Cos UDP packet transmitted.

---

## Top-Level Generics (`eth_sincos_udp_top.vhd`)

| Generic | Default | Description |
| :--- | :---: | :--- |
| `G_FPGA_MAC_B0..B5` | `02:00:00:11:22:33` | FPGA Ethernet MAC address |
| `G_FPGA_IP_B0..B3` | `192.168.1.50` | FPGA static IPv4 address |
| `G_UDP_PORT` | `5000` | FPGA listening & source UDP port |
| `G_USE_FIXED_PORT` | `0` | `0` = auto-reply to sender's UDP port (recommended); `1` = send to `G_FIXED_DST_PORT` |
| `G_FIXED_DST_PORT` | `5001` | Fixed destination UDP port (only when `G_USE_FIXED_PORT = 1`) |
| `G_SAMPLES_PER_PKT` | `100` | Samples per channel per UDP packet `K` (`1..244`, payload = `8 + 6*K` bytes) |
| `G_PKT_PERIOD_CLKS` | `2_500_000` | Packet interval in `125 MHz` clock cycles (`2,500,000` = `20 ms` = `50 pkt/s`) |
| `G_RX_IDELAY_EN` / `G_RX_IDELAY_TAPS` | `1` / `18` | RGMII RX `IDELAYE2` enable & tap count (see [`Ethernet_RTL8211F`](https://github.com/amirh13842006m-tech/Ethernet_RTL8211F#rgmii-delay-tuning-txdly--rxdly) for board tuning) |
| `G_MID_MARKER_B0..B1` | `0xCD`, `0xAB` | 2-byte mid-frame marker (`0xABCD` Little-Endian) |
| `G_END_MARKER_B0..B1` | `0xEF`, `0xCD` | 2-byte end-of-samples marker (`0xCDEF` Little-Endian) |

---

## Related Repository

- [**Ethernet_RTL8211F**](https://github.com/amirh13842006m-tech/Ethernet_RTL8211F) — The standalone, hardware-verified pure-VHDL 1000/100/10 Mbps Gigabit Ethernet + ARP + ICMP Ping + UDP/IPv4 IP core (`1.91 Gbps` full-duplex, `0%` packet loss) used as the networking foundation of this project.

---

## License

Released under the [MIT License](LICENSE). Copyright (c) 2026 Amirh_M.
