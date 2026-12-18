# Volvo OBD Professional (`v2.28.01-BETA`)

<div align="center">

![Volvo OBD Professional Dashboard](docs/screenshots/dashboard.png)

### Native Windows SAE J2534 Diagnostic, Telemetry, Differential Flash & P1 Architecture Suite
**Lead Systems Engineer:** [Ayem Kaan Yildirim — Automotive Systems & Energy Storage Engineer](https://kaanyildirim.com/)  
**Zero Enterprise Runtime Overhead (`127.0.0.1:8090`) · Dual-Bus HS-CAN + MS-CAN · Volvo D2-on-CAN & ISO-TP (UDS / OBD-II)**

[![Release](https://img.shields.io/badge/Release-v2.28.01--BETA-blue.svg)](#-quick-start)
[![Platform](https://img.shields.io/badge/Platform-Windows%2010%20%7C%2011%20(32%2F64--bit)-lightgrey.svg)](#-platform--hardware-compatibility-matrix)
[![Recommended VCI](https://img.shields.io/badge/Recommended%20VCI-Teensy%204.0%20Dual--CAN%20J2534-0284c7.svg)](https://github.com/AyemKaan/teensy4-dual-can-j2534)
[![Live Verified](https://img.shields.io/badge/Live%20Verified-2010%20Volvo%20V50%201.6D%20(P1)-10b981.svg)](#-engineering-breakdown-8-live-verified-permanent-p1-features)
[![License](https://img.shields.io/badge/License-Proprietary-red.svg)](LICENSE.md)

</div>

---

## 1. Executive Overview & System Architecture

**Volvo OBD Professional** is a standalone native C++ automotive engineering suite paired with a local 7-tab browser dashboard (`http://127.0.0.1:8090`). Rather than relying on heavy database or virtualized enterprise stacks (SQL Server, IIS, or Java), a single compiled local server (`volvo_diag_server.exe`) directly arbitrates Windows **32-bit SAE J2534 PassThru** drivers, manages simultaneous **High-Speed CAN** and **Medium-Speed CAN** channels, enforces hardware write interlocks, and serves the external web interface (`index.html`).

### End-to-End Hardware & Software Data Flow

```mermaid
flowchart LR
    UI["7-Tab Web Dashboard<br/>(index.html · TR / EN)"] <-->|"Localhost HTTP / JSON<br/>127.0.0.1:8090"| SRV["Native C++ Engine<br/>(volvo_diag_server.exe)"]
    SRV <-->|"Windows Registry Discovery<br/>32-bit SAE J2534 API"| VCI["J2534 PassThru Interface<br/>(MongoosePro JLR / Teensy 4.0 Dual-CAN)"]
    VCI <-->|"Pins 6 & 14 · 500 kbps<br/>29-bit & 11-bit CAN"| HS["HS-CAN Bus<br/>(Powertrain & Chassis)"]
    VCI <-->|"Pins 3 & 11 · 125 kbps<br/>29-bit & 11-bit CAN"| MS["MS-CAN Bus<br/>(Body, Cluster & Cabin)"]
    HS <-->|"CEM Primary MCU<br/>Master Gateway"| CEM["CEM & HS Nodes<br/>(ECM, BCM, EPS, SWM, ADM)"]
    MS <-->|"Internal PCB Bridge<br/>& Multi-LIN"| CEML["CEML & MS Nodes<br/>(DIM, CCM, DDM, PDM, SRS, PAM, ICM, IAM, AUD)"]
```

### Core Architectural Design Principles
- **Strict Loopback Binding & Deterministic State:** The HTTP server binds exclusively to `INADDR_LOOPBACK` (`127.0.0.1:8090`), never exposes network services externally, and **fails closed** on hardware errors—negative ECU responses (`NRC`) or bus timeouts are surfaced directly rather than falling back to simulated responses.
- **Zero External Database Runtime:** Factory fault lookup tables (`10,839` DTC groups / `30,236` module-disambiguated variants, `4,147` legacy fallback records, and `80` TR/EN service reference guides across `44` models) are compiled deterministically into the executable at build time, eliminating installation friction and runtime drift.
- **Multi-Layer Write Safety Interlocks:** Any non-read-only ECU operation enforces hardware battery voltage gating (`>= 12.2V` or explicit unmeasured confirmation), live engine-stopped verification (`RPM == 0`), dry-run diff verification, full pre-write snapshot backup, protected bootloader boundary locks, and post-program readback verification.

---

## 2. Communication & Protocol Engineering

### Dual-Bus Vehicle Network Topology (`HS-CAN` + `MS-CAN`)
Volvo P1/P2/P3 vehicles partition vehicle domains across two physically separate CAN buses terminated at the OBD-II diagnostic connector:

| Bus | OBD-II Pins | Nominal Bitrate | Primary Vehicle Domain | Physical Gateway & Modules |
| :--- | :---: | :---: | :--- | :--- |
| **HS-CAN** | **Pin 6 (`CAN-H`) / Pin 14 (`CAN-L`)** | **500 kbps** | Engine torque control, braking stability, steering assist, additive dosing | `ECM`, `CEM` (High-Speed MCU), `BCM`, `TCM`, `EPS`, `SWM`, `ADM` |
| **MS-CAN** | **Pin 3 (`CAN-H`) / Pin 11 (`CAN-L`)** | **125 kbps** | Instrument cluster, cabin lighting, climate control, doors, SRS, audio, park assist | `CEML` (Low-Speed MCU), `DIM`, `CCM`, `DDM`, `PDM`, `SRS`, `ICM`, `IAM`, `AUD`, `PAM` |

- **Dual-Bus Simultaneous Opening:** Adapters supporting **J2534-2 `CAN_PS` pin-switching** (such as **[Teensy 4.0 Dual-CAN J2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)**) or vendor dual-channel extensions open **HS-CAN (500k)** and **MS-CAN (125k)** concurrently within a single diagnostic session. Single-bus interfaces (such as standard HS-CAN PassThru adapters) run HS-CAN seamlessly while transparently flagging `MS-CAN` as unavailable so modules do not misreport bus errors.
- **Voltage & Bus-State Telemetry:** Hardware `READ_VBATT` and OBD-II control-module voltage polls continuously monitor electrical stability prior to initiating configuration reads or SBL transfers.

> [!TIP]
> ### 🔧 Recommended Hardware — Built & 100% Live-Tested With [`teensy4-dual-can-j2534`](https://github.com/AyemKaan/teensy4-dual-can-j2534)
> Every live test and ECU operation in this suite—including simultaneous **HS-CAN (500k)** + **MS-CAN (125k)** scanning, **16-module** identification, **15/15** DTC clearing, live telemetry, P1 `CarConfig` reads, and full **`CEM` / `CEML` / `DIM` backups & differential Flash writes**—was engineered and **100% physically verified on a live vehicle** using my custom open hardware J2534 interface:  
> 👉 **[https://github.com/AyemKaan/teensy4-dual-can-j2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)** *(Designed & built by Ayem Kaan Yildirim)*  
>  
> Many generic OBD cables either lack MS-CAN (Pins 3/11) or fail `CAN_PS` bus switching during `CEML`/`DIM` SBL transfers. Building or using **`teensy4-dual-can-j2534`** ensures **100% full dual-bus compatibility** across every supported Volvo feature in this application.

### Native Protocol Stacks
1. **Volvo D2-on-CAN Transport (`0x000FFFFE` Broadcast / Physical Addressing):**
   - Implements full 29-bit extended single-frame and multi-frame segmentation TX & odd-ID RX reassembly with sequence counter checks.
   - Maintains active multi-module diagnostic states via periodic session keep-alive frames (`PassThruStartPeriodicMsg`), deterministic busy-wait handling, and `ResponsePending` extension logic.
2. **Software ISO 15765-2 (`ISO-TP`) & OBD-II (`SAE J1979`) / UDS (`ISO 14229`):**
   - Full software flow-control and multi-frame ISO-TP segmentation across both HS-CAN and MS-CAN for live OBD-II sensor polling (`Modes 01 / 02 / 03 / 04 / 07 / 09`) and P3 UDS diagnostics (`0x19 02 AF`, `0x22`, `0x2E`, `0x31`, `0x2F`).
3. **Hardware-Agnostic J2534 Registry Discovery:**
   - Enumerates installed 32-bit SAE J2534-1/2 DLL providers under Windows `HKLM` (`WOW6432Node`) and `HKCU` Registry keys, supporting standard PassThru interfaces (MongoosePro JLR/Volvo, Teensy 4.0 Dual-CAN J2534, Volvo DiCE, Scanmatik 2 Pro, Tactrix OpenPort 2.0, VCX SE, etc.).

---

## 3. Subsystem Architecture & How It Works

### A. Multi-ECU Diagnostics & Disambiguated DTC Engine *(Tab 1)*
- **Cross-Bus Scanning (`HS + MS`):** Queries ECM powertrain codes (`OBD Mode 03/07`), P1/P2 native D2 module fault tables (`0xAE 0x01 / 0x02 / 0x03`, including bitfield state decoding), and P3 UDS status masks in a single pass. Unreachable modules stay explicitly marked `NO_RESPONSE` rather than being masked.
- **Module-Aware Fault Disambiguation:** Volvo DTC identifiers frequently change meaning depending on the reporting controller. Queries pair `(DTC Code, Module)` against **`10,839` DTC groups / `30,236` module variants** so a CEM fault never displays an unrelated ECM text, falling back transparently to the **`4,147`-entry** catalog only when needed.
- **Confirmed Multi-Module DTC Clear (`15/15` Verified):** Dispatches clear commands across responding buses and marks individual ECUs as cleared **only** upon receiving positive acknowledgment frames.

### B. High-Speed Live Sensor Telemetry & CSV Road Logger *(Tab 2)*
- **Deterministic Polling Loop:** Streams **10 verified ECM OBD-II PIDs** (`RPM`, Vehicle Speed, Fuel Rail Pressure, Intake Manifold Absolute Pressure / Turbo Boost, Engine Coolant Temperature, Intake Air Temperature, Ambient Air Temperature, ECU Voltage, Calculated Engine Load, and Throttle Position) with direct engineering-unit scaling.
- **Zero Synthetic Interpolation:** Extended catalog DIDs not verified on the connected hardware return `null` (`--`) instead of fabricated estimates. Timestamped session snapshots export cleanly to `.csv`.

### C. Service Documentation Browser vs Executable Routines *(Tab 3)*
- **Strict Reference Isolation:** Provides **80 searchable TR/EN offline service & calibration reference procedures** spanning **44 Volvo model profiles**. To prevent unsafe execution, documentation entries carry **no** CAN command bindings and remain explicitly separated from live actuator/routine triggers (`BETA` / hardware-untested on P2/P3).

### D. P1 Vehicle Configuration Architecture (`CarConfig`) *(Tab 5)*
- **PIN-Free Live Inspection:** Reads the P1 central configuration (`142 bytes`) and vehicle identity (`247 bytes`) directly over D2-on-CAN without requiring a security PIN, or inspects local backups offline.
- **Structural Integrity & Safety Locks:**
  - Automatically computes and verifies the 8-bit configuration checksum on every load and preview.
  - Classifies **15 critical powertrain/chassis hardware parameters** (vehicle body type, gearbox variant, tire rolling circumference, brake spec, steering hand, fuel type, engine variant, RF frequency, tank volume, EPS type, DPF configuration) under a mandatory **Critical HW Lock** so accidental edits cannot trigger cluster mismatch warnings.
  - Maps **21 bidirectional UI presets** directly to configuration states for comfort and lighting parameters.

### E. RAM-Resident Secondary Bootloader (`SBL`) & Differential Flash Engine *(Tab 6)*
Updating live ECU Flash on Volvo P1 vehicles without removing modules from the car requires uploading a verified RAM-resident Secondary Bootloader (`SBL`) into microcontroller SRAM and executing strict differential sector programming:

```mermaid
flowchart TD
    S1["1. Pre-Checks: Battery Voltage >= 12.2V & Engine Stopped (RPM == 0)"] --> S2["2. Dry-Run Validation: Target Size, Security State & Bootloader Boundaries"]
    S2 --> S3["3. Bus Arbitration: Dual-CAN ProgMode + Secondary Bootloader Authentication"]
    S3 --> S4["4. RAM SBL Upload: Cryptographically Verified Payload Loaded into ECU SRAM"]
    S4 --> S5["5. Mandatory Snapshot: Full Live Pre-Write Backup Saved to Disk"]
    S5 --> S6["6. Differential Write: Only Modified Sectors Erased & Reprogrammed"]
    S6 --> S7["7. Verification & Recovery: Full Readback Hash Check + Auto-Rollback on Mismatch"]
    S7 --> S8["8. ECU Reset & Mandatory Key-Off / Key-Remove (5s) Re-Sync Cycle"]
```

- **Why Differential Programming Matters:** Flashing full `256 KB` images unnecessarily wears EEPROM/Flash cells and increases bus exposure time. Comparing the target buffer against the live ECU snapshot restricts erase/program operations strictly to modified `1 KB` sectors (`2–6` sectors in typical updates).
- **Hardware Boundary Protection:**
  - **Primary `CEM`:** Requires its 6-byte security PIN for bootloader access; automatically locks the final bootloader/vector area against modification and preserves factory vehicle identity/configuration isolation.
  - **Secondary `CEML`:** Operates over `MS-CAN 125k`; enforces strict placement outside the internal **Steering Column Lock (`SCL`)** integrity zones so anti-theft/immo logic remains 100% untouched.
  - **Instrument Cluster `DIM`:** Respects dual-block Flash architecture (`Block 0` updatable while isolating hardware-locked `Block 1`) and leaves CAN receive lookup tables completely intact so no false SRS or chassis warnings occur.
  - **Restricted `DIM` Replacement Odometer Service Calibration:** Available exclusively for restoring documented true mileage after cluster replacement/repair (`4 km` resolution, `51`-record validation, buffer-only dry-run workflow).
  - **Engine `ECM` Read-Only Lock:** External Powertrain Flash/calibration files can be inspected and compared safely; direct OBD writing to `ECM` remains intentionally locked (`READ_ONLY_ECU`) inside the application.

### F. Universal Signature-Based P1 Dynamic Patcher *(Tab 7)*
Rather than copying fixed binary files from one car onto another (which would overwrite VIN, immobilizer keys, and factory `CarConfig`), Tab 7 analyzes **your own vehicle's read ECU dump**:
- Scans for unique microcontroller instruction patterns and verifies clean unused ROM space (`0xFF` caves) and unlocked Flash security state (`FSEC`).
- Automatically classifies every one of its **11 supported CEM / CEML / DIM modifications** (`6 CEM + 3 CEML + 2 DIM`) as **Compatible**, **Already Patched**, or **Unsupported** without touching VIN, immobilizer, `CarConfig`, or bootloader regions, and recalculates CEM ROM checksums before handing the buffer to Tab 6.

---

## 4. Engineering Breakdown: `8` Live-Verified Permanent P1 Features

All 8 permanent vehicle features below were engineered, flashed, and road-tested directly on a **`2010 Volvo V50 1.6D`** (`MTX75` manual, `D4164T`). Once flashed into non-volatile `CEM`, `CEML`, and `DIM` Flash memory, **no OBD cable or PC connection is required**—features run natively inside the factory ECUs.

| # | Feature | ECU Domain(s) | How It Works Under the Hood |
| :---: | :--- | :---: | :--- |
| **1** | **US Park Lights (`3×` Rear Fog Toggle)** | `CEM` | Monitors sequential presses on the Rear Fog switch to latch a persistent non-volatile toggle state (**default OFF**). When enabled alongside parking lamps, the front PWM turn-signal drivers illuminate continuously at `100%` duty cycle; activating left/right turn indicators or hazard flashers cleanly interrupts the steady park output so blink contrast remains sharp. |
| **2** | **Welcome Lights + Welcome-Only Mirror Puddle LEDs** | `CEM` + `CEML` | Unlocking via remote key fob drives parking lamps and approach signaling for `20–40 s` while holding low beams off. Because mirror puddle outputs flicker if tied to low-beam PWM on P1 door modules, the secondary `CEML` monitors **ignition-off status** and approach/yellow-button state to command `DDM`/`PDM` mirror puddle LEDs digitally over CAN—staying clean during unlock and automatically shutting off once ignition turns ON. |
| **3** | **Full LED Compatibility (Zero Resistors / Zero Faults)** | `CEM` | Retains the factory halogen `CarConfig` baseline (avoiding Xenon-ballast diagnostic DTCs) while converting low-beam MOSFET outputs from PWM dimming to `100%` pure DC output, masking `DIM` bulb-failure warnings on affected circuits, and normalizing turn-signal hyperflash cadence—all while preserving short-circuit overcurrent protection. |
| **4** | **Low-Beam Footwell LEDs (Dome Light Off)** | `CEM` + `CEML` | Bridges live low-beam status from the High-Speed `CEM` across the internal board/CAN boundary to the Low-Speed `CEML`, which energizes interior footwell LEDs whenever low beams are active while inhibiting the overhead roof dome light while doors remain closed. |
| **5** | **Reverse Flash-to-Pass + Front Fog Strobe (`3×` Toggle)** | `CEM` | Latches a persistent non-volatile toggle (**default OFF**) via `3` consecutive presses on the Front Fog switch. When armed and the driver pulls high-beam flash-to-pass, the CEM pulses both rear white reverse lamps and front fog lamps synchronously; activation occurs strictly at the lamp output stage without energizing the rear Park Assist Module (`PAM`) trigger, preventing false reverse-sensor beeps. |
| **6** | **F1-Style 4-Flash Synchronized Brake Strobe** | `CEML` | Intercepts the brake-pedal lamp routine cleanly outside the `SCL` steering-lock checksum boundary (`0` security faults). Upon pedal press, a fast edge-triggered timer pulses Left Stop, Right Stop, and the 3rd High-Mount Stop synchronously `4` times (`80 ms ON / 80 ms OFF`), then locks all three lamps solid until pedal release. |
| **7** | **Cluster Trip Computer: Live Coolant Temp + Speed** | `DIM` | Hooks the instrument cluster's `MS-CAN` left-stalk display manager inside writable Flash (`Block 0`) while keeping the `MS-CAN` receive table untouched (`0` cluster warnings). Selecting the **Average Speed** trip page renders real-time **`SU SICAK: YYY C`** (coolant temperature from CAN telemetry, suppressing uninitialized `-40 C` frames) alongside **`HIZ: ZZZ KMH`**. |
| **8** | **Cluster Manual Gear Indicator (`1–5 / R / N / -`)** | `DIM` + `CEM` | Enables the lower-right `PRND` LCD segment on a manual `MTX75` transmission. Real-time `CEM → DIM` CAN bridging mirrors the physical rear reverse lamp switch state for instant **`R`** display; during forward driving, the `DIM` computes live `speed / RPM` gear ratios across `MTX75` ratios (`1–5`), applies anti-jitter debounce when the clutch is depressed or coasting to show **`N`**, and displays **`-`** at standstill. |

> [!NOTE]
> On the same test vehicle, an externally calibrated `Bosch EDC16C34` (`ECM`) 3-mode multimap (`EcoPlus` / Stage 1+ Synchro Popcorn / Stage 1+ Hard Cut + Start-Stop DTC fix) also runs alongside these cluster/body features; inside **Volvo OBD Professional**, direct `ECM` OBD Flash writing remains intentionally locked (`READ_ONLY_ECU`).

---

## 5. Platform & Hardware Compatibility Matrix

### Vehicle Platform Support (`DecodeVolvoVinInfo`)
| Platform | Supported Models | CAN Buses & Protocols | Architecture | Live Verification Status |
| :--- | :--- | :---: | :--- | :--- |
| **Volvo P1 / Global C** | **V50 (`MW`), S40 II (`MS`), C30 (`MK`), C70 II (`MC`), V40 II (`MV`)** | `HS-CAN 500k` + `MS-CAN 125k` · **D2 + OBD-II + UDS** | Mechanical Handbrake | ✅ **Live Verified on `2010 V50 1.6D`** (`Dual-Bus`, `16` IDs, `15/15` DTC Clear, `10` PIDs, P1 `CarConfig`, `CEM`/`CEML`/`DIM` SBL Backups & Differential Flash Writes) |
| **Volvo P2** | S60 I (`RS`), V70 II (`SW`), XC70 II (`SZ`), S80 I (`TS`), XC90 I (`CM/CZ/CN/CT`) | `HS-CAN 500k` + `MS-CAN 125k` + K-Line · **D2 + OBD-II** | Drum-in-Hat Cable | ⚠️ Protocol engine implemented (untested on physical P2 vehicle) |
| **Volvo P3** | S60 II (`FS`), V60 (`FW`), XC60 (`DZ`), V70 III (`BW`), XC70 III (`BZ`), S80 II (`AS/AR`) | `HS-CAN 500k` + `MS-CAN 125k` · **UDS (ISO 14229) + OBD-II** | Electronic EPB | ⚠️ UDS diagnostics & safety write-halt guard implemented (untested on physical P3 vehicle) |

### Scope & BETA Boundaries
- **Verified Live Hardware Interfaces:** **[Teensy 4.0 Dual-CAN J2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)** *(author's custom hardware — 100% live-verified across simultaneous HS-CAN 500k + MS-CAN 125k Pins 3/11, all 16 modules, and `CEM`/`CEML`/`DIM` Flash & EEPROM operations)* and **DrewTech MongoosePro JLR** (HS-CAN 500k). Registry enumeration also supports MongoosePro Volvo, Volvo DiCE, Scanmatik 2 Pro, Tactrix OpenPort 2.0, CarDAQ-Plus, and VCX SE drivers.
- **Unverified / Safety-Locked BETA Scope:** Live `DIM` EEPROM odometer calibration writing, physical P2/P3 vehicles, UDS service routines/actuators/IMA/VIN writes, and live CFE CAN actions are unverified on hardware. Key/transponder programming, immobilizer sync, and `ECM` OBD writing are intentionally disabled/locked.

---

## 6. User Interface Walkthrough (`7` Tabs · `1920×1080`)

*All captures below show the live desktop UI offline without a connected vehicle (Tab 4 is the raw terminal & ECU ID view).*

<div align="center">

### Tab 1: System Scan, Multi-ECU DTCs & Module-Aware Factory Lookup
*Executes dual-bus HS/MS scans, clears verified fault codes across all responding modules, and disambiguates DTC variants per controller.*
![Tab 1: System Scan & DTCs](docs/screenshots/01_diagnostics_scan.png)

---

### Tab 2: Live Sensor Telemetry & Road-Test CSV Logger
*Real-time monitoring of 10 ECM engine parameters with timestamped `.csv` logging.*
![Tab 2: Live Data Telemetry](docs/screenshots/02_live_telemetry.png)

---

### Tab 3: Service & Calibration Reference Library
*Searchable TR/EN service & calibration guides covering 44 Volvo models, strictly isolated from executable vehicle commands.*
![Tab 3: Service & Calibrations](docs/screenshots/03_service_calibrations.png)

---

### Tab 5: Vehicle Configuration (`CarConfig`) Inspector
*Displays the 142-byte P1 configuration map, bidirectional feature presets, Critical HW locks, and dry-run diff preview.*
![Tab 5: Vehicle Configuration](docs/screenshots/04_car_configuration_cem.png)

---

### Tab 6: ECU Memory Backup, Differential Flasher & DIM Service Tools
*Full ECU Flash/EEPROM backups, pre-write sector diff inspection, Hex/ASCII viewer, and restricted DIM replacement odometer service calibration.*
![Tab 6: ECU Memory & DIM Tools](docs/screenshots/05_ram_sbl_dim_memory.png)

---

### Tab 7: Permanent P1 Feature Selector (`11` Options · `CEM / CEML / DIM`)
*Signature-scans your loaded ECU image to detect compatible vs already-active permanent features while preserving VIN, immobilizer, and factory configuration.*
![Tab 7: Permanent P1 Feature Selector](docs/screenshots/06_cfe_permanent_features.png)

</div>

---

## 7. Quick Start

1. Install your Windows **32-bit SAE J2534 PassThru** driver—for **100% guaranteed HS-CAN + MS-CAN compatibility**, use **[Teensy 4.0 Dual-CAN J2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)**—and connect the adapter between PC USB and the vehicle OBD-II port.
2. Switch ignition to **Position II** (engine OFF; maintain steady battery voltage `>= 12.2V` when performing ECU operations).
3. Double-click **`BASLAT.bat`** (or run `volvo_diag_server.exe`) and open **`http://127.0.0.1:8090`** in any modern browser.
4. Select your J2534 device in the top toolbar and click **Connect** → **Auto Detect**.

---

## 8. Engineering Credits & License

- **Systems Architecture & Engineering:** [Ayem Kaan Yildirim](https://kaanyildirim.com/) (*Automotive Systems & Energy Storage Engineer*)
- **Terms of Use:** Distributed strictly as proprietary closed-source BETA software. No redistribution, reverse engineering, or commercial extraction permitted. See [LICENSE.md](LICENSE.md).
