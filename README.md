# Volvo PassThru CEM (`v2.30.07`)

<div align="center">

![Volvo PassThru CEM Dashboard](docs/screenshots/dashboard.png)

### Full 6-Tab Open-Source (GPL-3.0) Windows SAE J2534 Diagnostic, Telemetry, Factory CEM CarConfig & Multi-ECU RAM-SBL Read/Write Suite
**Lead Systems Engineer:** [Ayem Kaan Yildirim — Automotive Systems & Energy Storage Engineer](https://kaanyildirim.com/)  
**Zero Enterprise Runtime Overhead (`127.0.0.1:8090`) · Dual-Bus HS-CAN + MS-CAN · Volvo D2-on-CAN, ISO-TP & RAM-SBL (`CEM` / `CEML` / `DIM` / `ECM`)**

[![Release](https://img.shields.io/badge/Release-v2.30.07-blue.svg)](#-quick-start)
[![Language](https://img.shields.io/badge/Languages-15%20(EN%20%7C%20TR%20%7C%20DE%20%7C%20NL%20%7C%20FR%20%7C%20ES%20%7C%20IT%20%7C%20SV%20%7C%20PL%20%7C%20PT%20%7C%20ZH%20%7C%20RU%20%7C%20JA%20%7C%20KO%20%7C%20AR)-blueviolet.svg)](#-quick-start)
[![Platform](https://img.shields.io/badge/Platform-Windows%2010%20%7C%2011%20(32%2F64--bit)-lightgrey.svg)](#-platform--hardware-compatibility-matrix)
[![Recommended VCI](https://img.shields.io/badge/Recommended%20VCI-Teensy%204.0%20Dual--CAN%20J2534-0284c7.svg)](https://github.com/AyemKaan/teensy4-dual-can-j2534)
[![Live Verified](https://img.shields.io/badge/Live%20Verified-2010%20Volvo%20V50%201.6D%20(P1)-10b981.svg)](#-3-subsystem-architecture--how-it-works)
[![License](https://img.shields.io/badge/License-GPL--3.0-green.svg)](LICENSE)

</div>

> [!NOTE]
> **Trademark & Non-Affiliation Disclaimer:** **Volvo PassThru CEM** is an independent, community-developed open-source project (`GNU GPL-3.0`). It is **not affiliated with, sponsored by, or endorsed by Volvo Car Corporation**. "Volvo" and all vehicle model names are trademarks of their respective owners, used solely for compatibility identification.

---

## 1. Executive Overview & System Architecture

**Volvo PassThru CEM** is a standalone native C++ diagnostic, telemetry, factory configuration, and ECU memory backup suite paired with a built-in **6-tab** browser dashboard (`http://127.0.0.1:8090`). Rather than relying on heavy database or virtualized enterprise stacks (SQL Server, IIS, or Java), a single self-contained Windows executable (`volvo_diag_server.exe`) directly arbitrates Windows **32-bit SAE J2534 PassThru** drivers, manages simultaneous **High-Speed CAN** and **Medium-Speed CAN** channels, enforces hardware write interlocks, and serves the built-in 6-tab web dashboard.

### End-to-End Hardware & Software Data Flow

```mermaid
flowchart LR
    UI["6-Tab Web Dashboard<br/>(Localhost UI · TR / EN)"] <-->|"Localhost HTTP / JSON<br/>127.0.0.1:8090"| SRV["Native C++ Engine<br/>(volvo_diag_server.exe)"]
    SRV <-->|"Windows Registry Discovery<br/>32-bit SAE J2534 API"| VCI["J2534 PassThru Interface<br/>(Teensy 4.0 Dual-CAN / MongoosePro JLR)"]
    VCI <-->|"Pins 6 & 14 · 500 kbps<br/>29-bit & 11-bit CAN"| HS["HS-CAN Bus<br/>(Powertrain & Chassis)"]
    VCI <-->|"Pins 3 & 11 · 125 kbps<br/>29-bit & 11-bit CAN"| MS["MS-CAN Bus<br/>(Body, Cluster & Cabin)"]
    HS <-->|"CEM Primary MCU<br/>Master Gateway"| CEM["CEM & HS Nodes<br/>(ECM, BCM, EPS, SWM, ADM)"]
    MS <-->|"Internal PCB Bridge<br/>& Multi-LIN"| CEML["CEML & MS Nodes<br/>(DIM, CCM, DDM, PDM, SRS, PAM, ICM, IAM, AUD)"]
```

### Core Architectural Design Principles
- **Strict Loopback Binding & Security Hardening (`v2.30.03`):** The HTTP server binds exclusively to `INADDR_LOOPBACK` (`127.0.0.1:8090`) with `SO_EXCLUSIVEADDRUSE`, enforces per-launch CSPRNG `X-Volvo-Token` CSRF protection, strict `Host`/`Origin`/`Sec-Fetch-Site`/`Content-Type`/`POST` checks, lexer-aware JSON parsing, canonical backup/DLL path guards, and **fails closed** on hardware errors—negative ECU responses (`NRC`) or bus timeouts are surfaced directly rather than falling back to simulated responses.
- **Anti-Brick & Read-Only Safety Interlocks (`v2.30.03`):** Mutating commands enforce live vehicle-state verification (`RPM == 0`, `Speed == 0`), hardware battery voltage gating (`>= 12.2V` pre-check and `>= 11.8V` pre-erase), `SblHwProfile.allowWrite` gating (`000031327215`, `MC9S12XDT384`, and wildcard `ecm_hs` locked read-only), `EDC16C34` unverified zone locks, `CROSS_HW_PBL_MISMATCH` and `HCS12` reset vector guards, `2×` repeatable Sector-0 reads, `FlushFileBuffers`-verified backups, and strict `READ_ONLY_SESSION_LOCK` transport allowlisting.
- **Zero External Database Runtime:** Community-authored factual fault lookup tables (`2,018` clean deduplicated DTC entries, `159` module-disambiguated core reference variants, and `24` original bilingual TR/EN technical service guides across `20` model groups) plus an **Offline ISO 3779 Volvo VIN Decoder (`1999–2015` models, engines & transmissions)** are compiled deterministically into the `/MD` Universal CRT executable at build time, eliminating installation friction and runtime drift.
- **Multi-Layer Write Safety Interlocks:** Any ECU memory or configuration write flow enforces hardware battery voltage gating (`>= 12.2V` or explicit unmeasured confirmation), live engine-stopped verification (`RPM == 0`), dry-run diff verification, full pre-write snapshot backup, protected bootloader boundary locks, and post-program readback verification.

---

## 2. Communication & Protocol Engineering

### Dual-Bus Vehicle Network Topology (`HS-CAN` + `MS-CAN`)
Volvo P1/P2/P3 vehicles partition vehicle domains across two physically separate CAN buses terminated at the OBD-II diagnostic connector:

| Bus | OBD-II Pins | Nominal Bitrate | Primary Vehicle Domain | Physical Gateway & Modules |
| :--- | :---: | :---: | :--- | :--- |
| **HS-CAN** | **Pin 6 (`CAN-H`) / Pin 14 (`CAN-L`)** | **500 kbps** | Engine torque control, braking stability, steering assist, additive dosing | `ECM`, `CEM` (High-Speed MCU), `BCM`, `TCM`, `EPS`, `SWM`, `ADM` |
| **MS-CAN** | **Pin 3 (`CAN-H`) / Pin 11 (`CAN-L`)** | **125 kbps** | Instrument cluster, cabin lighting, climate control, doors, SRS, audio, park assist | `CEML` (Low-Speed MCU), `DIM`, `CCM`, `DDM`, `PDM`, `SRS`, `ICM`, `IAM`, `AUD`, `PAM` |

- **Dual-Bus Simultaneous Opening & Pin-Switching:** Dual-controller **J2534-2 `CAN_PS`** interfaces (such as **[Teensy 4.0 Dual-CAN J2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)** and DiCE) open **HS-CAN (500k)** and **MS-CAN (125k)** concurrently within a single diagnostic session. Single-controller J2534-2 `CAN_PS` adapters (such as **DrewTech MongoosePro JLR**) automatically pin-switch (`msCanMuxed`, `J1962_PINS = 0x030B`) between HS-CAN and MS-CAN for normal-mode diagnostics, while HS-only interfaces run HS-CAN seamlessly and flag `MS-CAN` as unavailable.
- **Voltage & Bus-State Telemetry:** Hardware `READ_VBATT` and OBD-II control-module voltage polls continuously monitor electrical stability prior to initiating configuration reads or SBL transfers.

> [!TIP]
> ### 🔧 Recommended Hardware — Built & 100% Live-Tested With [`teensy4-dual-can-j2534`](https://github.com/AyemKaan/teensy4-dual-can-j2534)
> Every live vehicle test in this project—including simultaneous **HS-CAN (500k)** + **MS-CAN (125k)** scanning, **16-module** ECU identification, **15/15** DTC clearing, live ECM telemetry, PIN-free P1 `CarConfig` reads, and full **`CEM` / `CEML` / `DIM` / `ECM (EDC16C34)` RAM-SBL backups & guarded differential Flash writes**—was **100% physically tested and verified on a live `2010 Volvo V50 1.6D`** using my custom open hardware J2534 interface:  
> 👉 **[https://github.com/AyemKaan/teensy4-dual-can-j2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)** *(Designed & built by Ayem Kaan Yildirim)*  
>  
> Generic single-bus OBD cables cannot reach MS-CAN (Pins 3/11) or handle dual-bus `CAN_PS` arbitration during `CEML`/`DIM` operations. Building or using **`teensy4-dual-can-j2534`** ensures **100% full dual-bus compatibility** across every supported Volvo feature in this suite.

### Native Protocol Stacks
1. **Volvo D2-on-CAN Transport (`0x000FFFFE` Broadcast / Physical Addressing):**
   - Implements full 29-bit extended single-frame and multi-frame segmentation TX & odd-ID RX reassembly with sequence counter checks.
   - Maintains active multi-module diagnostic states via periodic session keep-alive frames (`PassThruStartPeriodicMsg`), deterministic busy-wait handling, and `ResponsePending` extension logic.
2. **Software ISO 15765-2 (`ISO-TP`) & OBD-II (`SAE J1979`) / UDS (`ISO 14229`):**
   - Full software flow-control and multi-frame ISO-TP segmentation across both HS-CAN and MS-CAN for live OBD-II sensor polling (`Modes 01 / 02 / 03 / 04 / 07 / 09`) and P3 UDS diagnostics (`0x19 02 AF`, `0x22`, `0x2E`, `0x31`, `0x2F`).
3. **Hardware-Agnostic J2534 Registry Discovery:**
   - Enumerates installed 32-bit SAE J2534-1/2 DLL providers under Windows `HKLM` (`WOW6432Node`) and `HKCU` Registry keys, supporting standard PassThru interfaces (Teensy 4.0 Dual-CAN J2534, MongoosePro JLR/Volvo, Volvo DiCE, Scanmatik 2 Pro, Tactrix OpenPort 2.0, VCX SE, etc.).

---

## 3. Subsystem Architecture & How It Works

### A. Multi-ECU Diagnostics & Disambiguated DTC Engine *(Tab 1)*
- **Cross-Bus Scanning (`HS + MS`):** Queries ECM powertrain codes (`OBD Mode 03/07`), P1/P2 native D2 module fault tables (`0xAE 0x01 / 0x02 / 0x03`, including bitfield state decoding), and P3 UDS status masks in a single pass. Unreachable modules stay explicitly marked `NO_RESPONSE` rather than being masked.
- **Module-Aware Fault Disambiguation:** Volvo DTC identifiers frequently change meaning depending on the reporting controller. Queries pair `(DTC Code, Module)` against **`10,839` DTC groups / `30,236` module variants** so a CEM fault never displays an unrelated ECM description, falling back transparently to the **`4,147`-entry** catalog only when needed.
- **Confirmed Multi-Module DTC Clear (`15/15` Verified Live):** Dispatches clear commands across responding buses and marks individual ECUs as cleared **only** upon receiving positive acknowledgment frames.

### B. High-Speed Live Sensor Telemetry & CSV Road Logger *(Tab 2)*
- **Multi-Protocol Discovery (`OBD-II` + `EDC16 UDS 0x22` + `Volvo D2 0xA6`):** Runs one-time OBD Mode `01` PID bitmask discovery (`0x00 / 0x20 / 0x40`) across 4 CAN addressing modes (`0x18DA10F1`, `0x18DB33F1`, `0x7E0`, `0x7DF`), then fills missing P1 diesel parameters via Bosch `EDC16C34` UDS `0x22` (`0x0010`, `0x1172`, `0x1442`, `0x0939`) and Volvo D2 `0xA6` on `ECM 0x11` (`0x002D`..`0x00F3`, with `!readOnlySession`-guarded `0xD8` retry).
- **23 Active Metrics & 25-Slot `Fast Tuning` Scheduler (`~50 ms`):** Streams `RPM`, Vehicle Speed, Fuel Rail Pressure, **MAP Actual**, **Target Boost (`0x007E`)**, **Relative Boost**, **Barometric Pressure**, **MAF (`g/s` & `mg/str`)**, **Accelerator Pedal Position (`APP`)**, Engine Coolant Temp, Intake Air Temp, **Ambient Air Temp**, **Diesel Fuel Temp (`0x0064`/`0x0062`)**, **EGR Command (`%`)**, **DPF Soot (`0x003F`)**, **DPF Diff Pressure (`0x00AE`)**, **DPF Inlet Temp (`0x00A7`)**, Engine Load, Throttle Position, ECU Voltage, and **Calculated Manual Gear (`1–5 / R / N`)** — polling core channels every cycle while time-slicing thermal/DPF/voltage slots and exporting clean `.csv` logs.
- **Zero Synthetic Interpolation:** Extended catalog DIDs not verified on the connected hardware return `null` (`--`) instead of fabricated estimates. Timestamped session snapshots export cleanly to `.csv`.

### C. Service Documentation Browser vs Executable Routines *(Tab 3)*
- **Strict Reference Isolation:** Provides **80 searchable TR/EN offline service & calibration reference procedures** spanning **44 Volvo model profiles**. To prevent unsafe execution, documentation entries carry **no** CAN command bindings and remain explicitly separated from experimental UDS/D2 service triggers (`BETA` / hardware-untested on P2/P3).

### D. Factory CEM Configuration & Hidden Features (`CarConfig`) *(Tab 5)*
Focuses strictly on **factory Volvo vehicle configuration (`CarConfig`)**—enabling, inspecting, or toggling native OEM comfort and vehicle options already engineered into the factory CEM firmware rather than third-party custom code patches:

- **PIN-Free Live P1 Inspection:** Reads the complete `142`-byte P1 `CarConfig` map and `247`-byte `VehicleInfo` identity directly over D2-on-CAN without requiring a security PIN, or inspects local backups offline.
- **68 Cataloged Vehicle Options & 21 Bidirectional Factory Presets:** Covers factory hidden/configurable options including all **6 documented OEM `JC` automatic headlight modes (`Byte 35`: `0x01 ZERO/DIP`, `0x02 STDLIGHT`, `0x03 ALL/DIP`, `0x04 DRL 0P`, `0x05 DRL A`, `0x06 DRL DA`)**, **Cruise Control**, **Speed Warning / Speed Limiter**, **Front Fog Lights**, **Puddle Lights**, **Auto Door Lock**, **Two-Step Unlock**, **Alarm**, **Rain Sensor**, **Rear Park Assist (`PAM`)**, **TPMS**, **Power Folding Mirrors**, **Seatbelt Chime**, **Trip Computer**, **Headlamp Type & Washers**, **Trailer Module**, **Subwoofer**, and **Global Sunroof Control**.
- **Structural Integrity & Safety Locks:**
  - Automatically computes and validates the configuration checksum (`Byte 1` additive checksum) on every load and preview.
  - Protects **15 critical powertrain/chassis hardware bytes** (car type, doors, gearbox, tyre circumference, brake spec, cluster calibration, LHD/RHD, fuel type, engine code, RF frequency, power management, tank volume, EPS type, DPF/ADM) behind an explicit **Critical HW Lock** to prevent accidental cluster mismatch warnings.
- **Full Open-Source P1 Sector-0 Writer & Dry-Run Guard:** Computes exact byte diffs, verifies `VehicleInfo`/padding isolation, saves a mandatory pre-erase snapshot of Sector 0 (`0x03C000..0x03C3FF`), unlocks `CEM 0x50` via PIN-authenticated RAM-SBL, programs Sector 0 with full readback verification (P3 `0x2E F1 A0` writes remain halted safely because P3 byte offsets are unverified).
- **Optional Teensy 4.x `CEM PIN Recovery (VC1)` Serial Bridge:** Hosts a separate `GPL-3.0` host-controlled serial bridge (`/api/cem_cracker_ports`, `/api/cem_cracker_start`, `/api/cem_cracker_status`, `/api/cem_cracker_stop`) paired with [`tools/cem_pin_cracker/`](tools/cem_pin_cracker/README.md) (`COM1..COM256`, `115200 8N1`). Only `@VC1_VERIFIED` 6-byte BCD PINs populate UI fields and completion requires `@VC1_EXITED` confirmation *(hardware PIN recovery itself is untested in this environment)*.

### E. RAM-Resident Secondary Bootloader (`SBL`) & Guarded ECU Backup / Diff Engine *(Tab 6)*
Safely reading and verifying internal Flash/EEPROM memory on Volvo P1 modules requires uploading a verified RAM-resident Secondary Bootloader (`SBL`) into microcontroller SRAM without disturbing existing vehicle identity:

```mermaid
flowchart TD
    S1["1. Pre-Checks: Battery Voltage >= 12.2V & Engine Stopped (RPM == 0)"] --> S2["2. Dry-Run Validation: Target Size, Security State & Bootloader Boundaries"]
    S2 --> S3["3. Bus Arbitration: Dual-CAN ProgMode + Secondary Bootloader Authentication"]
    S3 --> S4["4. RAM SBL Upload: Cryptographically Verified Payload Loaded into ECU SRAM"]
    S4 --> S5["5. Mandatory Snapshot: Full Live Pre-Write Backup Saved to Disk"]
    S5 --> S6["6. Guarded Differential Operation: Only Modified Sectors Touched"]
    S6 --> S7["7. Verification & Recovery: Full Readback Check + Auto-Rollback on Mismatch"]
    S7 --> S8["8. ECU Reset & Mandatory Key-Off / Key-Remove (5s) Re-Sync Cycle"]
```

- **Live-Verified Multi-ECU Backups & Differential Flash Writes (`CEM`, `CEML`, `DIM`, `ECM`):** Full readback backups and guarded `Diff-Only` sector writes are open-sourced and live-verified on a physical `2010 Volvo V50 1.6D (P1)` across all 4 ECUs (`CEM 0x50`, `CEML 0x40`, `DIM 0x51`, and Bosch `EDC16C34` `ECM 0x11 / 0x7A` — used live over OBD to flash **[AyemKaan/Volvo-V50-1.6D-DV6TED4-EDC16C34](https://github.com/AyemKaan/Volvo-V50-1.6D-DV6TED4-EDC16C34)** `v3` 3-Mode Switchable Multimap).
- **External Image Import, Backup Diff & Hex/ASCII Viewer:** Imports `.bin`, `.eep`, `.fls`, `.dat`, `.ori`, `.mod`, Intel `.hex`, and Motorola `.s19`/`.srec` files, compares any image against local backups byte-by-byte / sector-by-sector, normalizes `4,096 B` UPA-USB DIM dumps safely to `2,048 B`, and enforces `FSEC=0xFE`, bootloader/vector tail, `SCL`, and `BOOT+CBOOT` locks automatically.
- **Zero Bundled Vehicle Data:** This repository ships **no** personal VINs, CEM PINs, vehicle firmware dumps, or backup files—only clean source code, embedded RAM-SBL Intel HEX loaders, and synthetic self-tests.

---

## 4. Platform & Hardware Compatibility Matrix

> [!IMPORTANT]
> **Live-Verified Scope vs. Unverified Hardware (`MY2011–2012 PJB 0x4F / 31327215`):**
> - **Confirmed Live-Working Vehicle / Hardware:** Physically tested and verified **only** on **`2010 Volvo V50 1.6D (P1)`** equipped with:
>   - **CEM / CEML:** Delphi `PJB_A` **`31254749`** — dual **`MC9S12XDT256`** (`256 KB` Flash + `4 KB` EEPROM, `PartID 0xC001`) using **`CEM 0x50` (`HS-CAN 500k`)** and **`CEML 0x40` (`MS-CAN 125k`)**.
>   - **DIM:** **`31296236`** (`MC9S12HZ256`, `256 KB` Flash + `2 KB` EEPROM, `MS-CAN 125k`, `0x51`).
>   - **ECM:** Bosch `EDC16C34` (**`31211076`**, `MPC562`, `2.0 MB` Flash, `HS-CAN 500k`, `0x11 / 0x7A`).
> - **Experimental Read-Only Fallback / Strictly Write-Locked Hardware (`MY2011–2012 PJB 0x4F / 31327215`):**
>   - **Later MY2011–2012 P1 `PJB` / `CEM` variants (`31327215`, PJB variant `3420`, `MC9S12XDT384` `384 KB` Flash, `MS-CAN 125k` D2 address `0x4F` — e.g., `2012 V50 D3 / D2`):** An **experimental read-only `MS-CAN 0x4F` fallback** (`D2 B9 FC` `CarConfig`, `B9 F0`/`F5` identification, read-only DTC probe, and offline Dry-Run preview) is now included in the source tree for community testing, while **all live write, DTC clear, and RAM-SBL operations remain strictly locked (`READ_ONLY_VARIANT_LOCK`)**. On these units, `HS-CAN 0x50` queries can time out because `CarConfig` (`D2 B9 FC`) is exposed on `MS-CAN 0x4F`. Although `000031327215` (`MC9S12XDT384`, `PartID 0xC411`) appears in `LookupSblHwProfile` from hardware reference data, its PBL/SBL bootloader compatibility, PIN handshake, and `384 KB` Flash/CarConfig/checksum offsets are **unverified** — do **not** attempt live CarConfig or Flash writes on `31327215` / `0x4F` modules.
>   - **Other unverified units:** `31296881`, early MY2004–2007 P1 CEMs, and physical Volvo `P2` / `P3` vehicles remain untested on live hardware.

### Vehicle Platform Support (`DecodeVolvoVinInfo`)
| Platform | Supported Models | CAN Buses & Protocols | Architecture | Live Verification Status |
| :--- | :--- | :---: | :--- | :--- |
| **Volvo P1 / Global C** | **V50 (`MW`), S40 II (`MS`), C30 (`MK`), C70 II (`MC`), V40 II (`MV`)** | `HS-CAN 500k` + `MS-CAN 125k` · **D2 + OBD-II + UDS + RAM-SBL** | Mechanical Handbrake | ✅ **Live Verified on `2010 V50 1.6D`** (`Dual-Bus`, `16` IDs, `15/15` DTC Clear, `~50 ms` Live ECM Telemetry, PIN-free P1 `CarConfig`, and `CEM`/`CEML`/`DIM`/`ECM` RAM-SBL Backups & Differential Flash Writes) |
| **Volvo P2** | S60 I (`RS`), V70 II (`SW`), XC70 II (`SZ`), S80 I (`TS`), XC90 I (`CM/CZ/CN/CT`) | `HS-CAN 500k` + `MS-CAN 125k` + K-Line · **D2 + OBD-II** | Drum-in-Hat Cable | ⚠️ Protocol engine implemented (untested on physical P2 vehicle) |
| **Volvo P3** | S60 II (`FS`), V60 (`FW`), XC60 (`DZ`), V70 III (`BW`), XC70 III (`BZ`), S80 II (`AS/AR`) | `HS-CAN 500k` + `MS-CAN 125k` · **UDS (ISO 14229) + OBD-II** | Electronic EPB | ⚠️ UDS diagnostics & safety write-halt guard implemented (untested on physical P3 vehicle) |

### Live Physical Vehicle Verification Matrix (`2010 Volvo V50 1.6D · P1`)
*All tests below were executed physically on-car over **[Teensy 4.0 Dual-CAN J2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)** (no personal backups, VINs, or PINs are included in this repo):*

| Subsystem / ECU | MCU / Flash & Bus | SBL Base / Config | Live-Verified Operations & Safety Interlocks |
| :--- | :--- | :--- | :--- |
| **Dual-Bus Diagnostics & Telemetry** | `HS-CAN 500k` (Pins 6/14) + `MS-CAN 125k` (Pins 3/11) | `D2-on-CAN` + `OBD-II` | ✅ `16`-module ID scan · `15/15` module DTC scan & ACK-verified clearing (`0xAF 0x11`, **`0 DTC`**) · `~50 ms` live ECM telemetry & CSV road logger · PIN-free `142 B` `CarConfig` (`0xB9 0xFC`) & `247 B` `VehicleInfo` (`0xB9 0xFB`) reads |
| **`CEM 0x50`** (`HW 31254749`, `PartID 0xC001`) | `MC9S12XDT256` (`256 KB` Flash + `4 KB` EEPROM) · `HS-CAN 500k` | `0x1400` · `FCLKDIV=0x2B` · PIN (`0xBE -> 0xB9 0x00`) | ✅ Full Flash & EEPROM backups · Atomic Sector-0 (`$C100..$C18D`) `CarConfig` writer · `Diff-Only` `1 KB` Flash sector writes (`$F7FE` 16-bit ROM checksum + `$C101` 8-bit `CarConfig` checksum + `2 KB` PBL tail protection + mandatory pre-write snapshot + `100%` readback verify) |
| **`CEML 0x40`** (`HW 31254749`, `PartID 0xC001`) | `MC9S12XDT256` (`256 KB` Flash + `4 KB` EEPROM) · `MS-CAN 125k` | `0x1400` · `FCLKDIV=0x13` | ✅ Full Flash & EEPROM backups · `Diff-Only` `1 KB` Flash sector writes (`$73FE = 0x5ACF` Steering Column Lock `SCL` integrity zones & `2 KB` PBL tail strictly protected + `100%` readback verify) |
| **`DIM 0x51`** (`HW 31296236`, `PartID 0x1403`) | `MC9S12HZ256` (`256 KB` Flash + `2 KB` EEPROM) · `MS-CAN 125k` | `0x3000` · `FCLKDIV=0x27` | ✅ Full Flash & `2 KB` EEPROM backups (`95.21%` identical vs. bench UPA-USB dump) · `Diff-Only` Block-0 `1 KB` Flash sector writes with `100%` readback verify |
| **`ECM 0x11 / 0x7A`** (`Bosch EDC16C34`) | `MPC562` + `ST M58BW016DB` (`2.0 MB` Flash / `256 KB` Cal) · `HS-CAN 500k` | `0x007FC000` (custom `MPC562` SBL) | ✅ Full `2.0 MB` linear Flash backup · `Diff-Only` Flash & `256 KB` Calibration OBD writes (**live-flashed & road-verified:** **[Volvo-V50-1.6D-DV6TED4-EDC16C34](https://github.com/AyemKaan/Volvo-V50-1.6D-DV6TED4-EDC16C34)** `SW 1037503149P403850_` `v3` 3-Mode Multimap — EcoPlus / Stage 1+ Clean Popcorn / Stage 1+ Smoke Hardcut 4500 w/ Mod 3 no 1st/2nd gear limit, Launch 2500, EGR/DPF/ADM/SS Off, Vmax 260 km/h · `BOOT+CBOOT 0x000000..0x03FFFF` locked/protected, live `CFI` sector geometry check, 32-bit BE `0xFADECAFE -> 0xCAFEAFFE` block checksum verification + `100%` readback verify) |

### Scope & BETA Boundaries
- **Verified Live Hardware Interfaces:** **[Teensy 4.0 Dual-CAN J2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)** *(author's custom hardware — 100% live-verified across simultaneous HS-CAN 500k + MS-CAN 125k Pins 3/11, all 16 modules, and `CEM`/`CEML`/`DIM`/`ECM` read/write operations)* and **DrewTech MongoosePro JLR** (HS-CAN 500k). Registry enumeration also supports MongoosePro Volvo, Volvo DiCE, Scanmatik 2 Pro, Tactrix OpenPort 2.0, CarDAQ-Plus, and VCX SE drivers.
- **Unverified / Safety-Locked Scope:** Later **`MY2011–2012 P1 PJB 0x4F / 31327215 (MC9S12XDT384)`** units (experimental read-only `MS-CAN 0x4F` fallback only; **all live writes/clears/SBL locked with `READ_ONLY_VARIANT_LOCK`**), `31296881` and early `MY2004–2007` P1 CEMs, physical `P2`/`P3` vehicles, UDS service routines/actuators/IMA/VIN writes, and live `DIM` EEPROM odometer writes remain untested on hardware or safety-gated. Key/transponder programming and immobilizer synchronization are intentionally excluded.

---

## 5. User Interface Walkthrough (`6` Tabs · `1920×1080`)

*All captures below show the English **6-tab** desktop UI (`v2.30.03`) populated with simulated `2010 Volvo V50 1.6D` (`P1`) dual-bus telemetry, DTC scan, `CarConfig`, and `RAM-SBL` data over `Teensy 4.0 Dual-CAN J2534` (synthetic sample VIN; zero personal backups or PINs).*

<div align="center">

### Tab 1: System Scan, Multi-ECU DTCs & Module-Aware Factory Lookup
*Executes dual-bus HS/MS scans, clears verified fault codes across all responding modules, and disambiguates DTC variants per controller.*
![Tab 1: System Scan & DTCs](docs/screenshots/01_diagnostics_scan.png)

---

### Tab 2: Live Sensor Telemetry & Road-Test CSV Logger
*Real-time multi-protocol monitoring (`OBD-II` + `EDC16 UDS 0x22` + `Volvo D2 0xA6`) covering 23 active diesel/DPF/chassis parameters with a 25-slot `~50 ms` Fast Tuning scheduler and timestamped `.csv` logging.*
![Tab 2: Live Data Telemetry](docs/screenshots/02_live_telemetry.png)

---

### Tab 3: Service & Calibration Reference Library
*Searchable original bilingual TR/EN technical service & calibration guides across 20 Volvo model groups, strictly isolated from executable vehicle commands.*
![Tab 3: Service & Calibrations](docs/screenshots/03_service_calibrations.png)

---

### Tab 4: Multi-ECU Hardware/Software Identity & Raw Dual-CAN Terminal
*Reads part/HW/SW identities across 15 responding HS-CAN & MS-CAN modules and provides a raw D2/UDS hex terminal with live bus trace.*
![Tab 4: ECU ID & Raw Terminal](docs/screenshots/03b_ecu_ident_terminal.png)

---

### Tab 5: Factory CEM Configuration (`CarConfig` & Hidden Features)
*Displays the 142-byte P1 factory configuration map, 21 bidirectional OEM option toggles (incl. all 6 `JC` modes), 15 Critical HW locks, and dry-run diff preview.*
![Tab 5: Factory CEM Configuration](docs/screenshots/04_car_configuration_cem.png)

---

### Tab 6: RAM-SBL Multi-ECU Memory Backup, Diff & Guarded Flash Writer
*Supports `CEM 0x50`, `CEML 0x40`, `DIM 0x51`, and `ECM 0x11` (`EDC16C34`) full backups, external `.bin`/`.hex`/`.s19` import, checksum verification, Hex/ASCII inspection, sector-diff preview, and 100% readback-verified differential Flash writing.*
![Tab 6: RAM-SBL ECU Memory Workbench](docs/screenshots/05_ram_sbl_ecu_memory.png)

</div>

---

## 6. Full 6-Tab Open Source Release (`GNU GPL-3.0`)

Starting with **`v2.30.00`**, this repository is licensed under **GNU GPL v3.0** ([LICENSE](LICENSE)) and publishes the **complete, unencrypted source code for all 6 tabs**—including the live P1 `CarConfig` Sector-0 writer and the full multi-ECU `RAM-SBL` read/differential-write C++ engine with all 9 embedded SBL payloads:

| Component | Included in Git Source | Included in [GitHub Release ZIP](https://github.com/AyemKaan/volvo-passthru-cem/releases/tag/v2.30.07) |
| :--- | :---: | :---: |
| **Tabs 1–5 C++ Engine** (`volvo_diag_server.cpp`: J2534 Dual-Bus, D2/ISO-TP/UDS, DTC lookup, Live Telemetry & CSV, Service Reference, ECU ID/Terminal, Factory CEM `CarConfig` read, 6-mode `JC`, dry-run & live Sector-0 writer) | ✅ Open Source (GPL-3.0) | ✅ |
| **Unencrypted 6-Tab Web UI** (`index.html`, no obfuscation) | ✅ Open Source (GPL-3.0) | ✅ Embedded inside `.exe` (`RCDATA 201`) |
| **Tab 6 Offline Image Workbench** (Hex/ASCII viewer, backup diff, image import, P1/EDC16 checksum validator) | ✅ Open Source (GPL-3.0) | ✅ |
| **Tab 6 Live RAM-SBL ECU Read/Write Engine & 9 Embedded SBL Payloads** (`volvo_sbl_embedded.generated.h`: `8` HCS12/HCS12X + `1` MPC562 across `8` ECU targets: `DIM`, `CEM`, `CEML`, Early P1 `CEM`/`CEML`, `TRM`, `ECM EDC16C34`, P2 `ECM MPC562` Read-Only) | ✅ Open Source (GPL-3.0) | ✅ |
| **Tab 5 Optional Teensy 4.x `CEM PIN Recovery (VC1)` Serial Bridge & Firmware Generator** ([`tools/cem_pin_cracker/`](tools/cem_pin_cracker/README.md)) | ✅ Open Source (GPL-3.0) | Source repo only |
| **Tab 7 Universal P1 Dynamic Feature Patcher** (Individual & modular permanent mods for `CEM` / `CEML` / `DIM` / `ECM`) | 🚧 Coming Soon | 🚧 Coming Soon |
| **Personal Vehicle Backups, Firmware Dumps, VINs & PINs** | ❌ Never included | ❌ Never included |

### Build From Source (Complete 6-Tab Suite)
Requires **Visual Studio 2022 Build Tools** (or Community/Pro/Enterprise) with the C++ x86 desktop workload:
```bat
build_server.bat
volvo_diag_server.exe --selftest
```
Run `volvo_diag_server.exe` directly — `index.html` is embedded inside the executable (`RCDATA 201`), with an optional local `index.html` override for development.

---

## 7. Quick Start

1. Download **`Volvo_PassThru_CEM_v2.30.07.zip`** from **[Releases](https://github.com/AyemKaan/volvo-passthru-cem/releases)** (3-file portable ZIP: `volvo_diag_server.exe`, `README.md`, `LICENSE`) or build directly from source using `build_server.bat`.
2. Install your Windows **32-bit SAE J2534 PassThru** driver—for **100% guaranteed HS-CAN + MS-CAN compatibility**, use **[Teensy 4.0 Dual-CAN J2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)**—and connect the adapter between PC USB and the vehicle OBD-II port.
3. Switch ignition to **Position II** (engine OFF; maintain steady battery voltage `>= 12.2V` when performing ECU operations).
4. Launch **`volvo_diag_server.exe`** and open **`http://127.0.0.1:8090`** in any modern browser.
5. Select your J2534 device in the top toolbar and click **Connect** → **Auto Detect**.

> [!NOTE]
> ### SmartScreen, SHA-256, Build Provenance & VirusTotal Verification
> Because this is an independent open-source (`GNU GPL-3.0`) Windows release pending **SignPath Foundation** EV code signing, Chrome may show *"Uncommon download"* or Windows SmartScreen may show *"Windows protected your PC"*. After verifying integrity below, click **More info → Run anyway** (never disable antivirus software).
> - **Verify SHA-256 checksum (PowerShell):**
>   ```powershell
>   Get-FileHash .\Volvo_PassThru_CEM_v2.30.07.zip -Algorithm SHA256
>   Get-FileHash .\volvo_diag_server.exe -Algorithm SHA256
>   ```
>   Compare against the checksums in the [latest release notes](https://github.com/AyemKaan/volvo-passthru-cem/releases/latest) or `SHA256SUMS.txt`.
> - **Verify GitHub Build Provenance Attestation (upcoming CI releases):**
>   ```powershell
>   gh attestation verify .\Volvo_PassThru_CEM_<tag>.zip --owner AyemKaan
>   ```
> - **Check on VirusTotal:** Search any release SHA-256 at `https://www.virustotal.com/gui/search/<SHA256>` (direct links are published in every release description).

---

## 8. Engineering Credits, Related Projects & License

- **Systems Architecture & Engineering:** [Ayem Kaan Yildirim](https://kaanyildirim.com/) (*Automotive Systems & Energy Storage Engineer*)
- **Related Open-Source Ecosystem:**
  - **[teensy4-dual-can-j2534](https://github.com/AyemKaan/teensy4-dual-can-j2534)** — Custom open-hardware Dual-CAN SAE J2534 PassThru interface (`HS-CAN 500k` + `MS-CAN 125k` Pins 3/11).
  - **[volvo-passthru-mobile](https://github.com/AyemKaan/volvo-passthru-mobile)** — Android USB OTG companion app for Teensy 4.0 Dual-CAN Volvo diagnostics & fast tuning logs.
  - **[Volvo-V50-1.6D-DV6TED4-EDC16C34](https://github.com/AyemKaan/Volvo-V50-1.6D-DV6TED4-EDC16C34)** — `2010 Volvo V50 1.6D (DV6TED4)` Bosch `EDC16C34-2.30` (`SW 1037503149P403850_`) `v3` 3-Mode Switchable Multimap (live-flashed over OBD using this suite's `MPC562` RAM-SBL engine).
  - **[volvo-p1-ecu-communication-architecture](https://github.com/AyemKaan/volvo-p1-ecu-communication-architecture)** — Complete Volvo P1 (`C30 / S40 / V50 / C70`) multi-ECU working architecture reference (Dual-MCU `CEM 0x50` / `CEML 0x40`, `250 kbps` Inter-MCU CAN, `Volcano` 116-route gateway, `36` LIN frames, `BCM ↔ CEM ↔ ECM / DIM`, and `ICM / IAM / AUD MOST` fiber-optic ring — English & Turkish).
- **License:** Copyright (C) 2026 [Kaan Yıldırım](https://kaanyildirim.com/) — Licensed under the **GNU General Public License v3.0 (GPL-3.0)** (`SPDX-License-Identifier: GPL-3.0-or-later`). See [LICENSE](LICENSE).
- **Mandatory Attribution Notice (GNU GPL-3.0 Section 7(b)):** Any copy, fork, redistribution, or derivative work must visibly retain **`Kaan Yıldırım`**, **`https://kaanyildirim.com/`**, and **`https://github.com/AyemKaan/volvo-passthru-cem`** in source headers, documentation, exported reports, console banners, and interactive user interfaces (*Appropriate Legal Notices*). Removing attribution or closing the source terminates license rights. See [NOTICE](NOTICE).
- **Third-Party Open-Source RAM-SBL Attribution:** All 8 embedded HCS12/HCS12X RAM-resident SBL Intel HEX payloads (`SBL_HC12S*.hex`) are sourced from **[Alain94W/VolvoSBLUploaderTool](https://github.com/Alain94W/VolvoSBLUploaderTool)** (GNU GPL-3.0). `SBL_MPC562_EDC16_RW_7FC000.hex` is original open-source work by Kaan Yıldırım (GNU GPL-3.0).
- **Trademark & Non-Affiliation:** Independent open-source project; not affiliated with, sponsored by, or endorsed by Volvo Car Corporation. "Volvo" and vehicle model names are trademarks of their respective owners, used solely for compatibility identification.

---

### `v2.30.07` Embedded-First UI, Decoupled `PJB 0x4F` Detection, Full 245-Engine VIN Brain Profile & Tab 5 Single-Screen Fix
- **Embedded-First UI Loading (`--dev-ui` Opt-In):** `LoadHtmlFile()` now prefers the matching embedded `RCDATA 201` Web UI by default so leftover `index.html` files from earlier versions can never mask an upgrade (prints a one-time console notice; pass `--dev-ui` to load an external `index.html`).
- **Decoupled `PJB 0x4F` Hardware State & Fallback Probe (Thanks to `Geci79` / VCC):** Separated `g_vci.pjb0x4fDetected` from `readOnlyReason` (`USER_REQUESTED_READ_ONLY`) across `/api/connect`, `/api/set_readonly`, and `/api/auto_detect`, and added a strictly read-only MS-CAN `0x4F` (`B9 F0`) fallback probe in `/api/auto_detect` when HS-CAN `0x50`/`0x40` do not reply.
- **Full 245-Engine Volvo VIN Decoding (`RefineEngineInfoFromDecodedCodes`):** Removed hardcoded `V50` / `P1` / `1.6D D4164T` fallback defaults and cleaned overlapping 2-digit codes. Accurately classifies 5-cyl `D5204T5` (D3/D4), `D5244T` (D5), `2.0D`, `2.0i`/`2.0T`, `2.4i`, `2.5T`, `3.0T`/`3.2i`, `4.4 V8`, PHEV, and EV across `/api/auto_detect`, `/api/decode_vin`, and `/api/service_routine`.
- **Unified Vehicle Brain & All-6-Tabs Auto-Configuration (`ResolveVehicleBrainProfile`):** Automatically classifies `ecmFamily`, `cemFamily`, `hasTurbo`, `hasAutoTrans`, `hasManualOnly`, and `hasAdm`, and dynamically adapts Tabs 1–6 (modules, live telemetry sensors, service/5-cyl IMA/actuator locks, Tab 4 ECU selector & K-Line toggle, Tab 5 live write guard, and Tab 6 **🎯 Car Only** target filter).
- **Tab 5 Single-Screen `100vh` Layout Fix:** Converted the 142-byte raw map (`#p1RawCard`) and Teensy VC1 panel (`<details id="cemCrackerPanel">`) to collapsible panels with internal scrolling so Tab 5 fits cleanly on one screen with zero outer vertical scrolling.

---

### `v2.30.06` Multi-Platform RAM-SBL (9 SBLs / 8 Targets), Vehicle-Aware Auto-Filter & Live SBL Recovery
- **9 Embedded RAM-SBL Payloads & 8 Multi-Platform Targets:** Added all 8 GPL-3.0 HCS12/HCS12X SBL payloads (`Alain94W/VolvoSBLUploaderTool`) alongside `SBL_MPC562_EDC16_RW_7FC000.hex`, expanding Tab 6 to 8 targets (`dim`, `cem_hs`, `cem_ls`, `cem_hs_early`, `cem_ls_early`, `trm_ls`, `ecm_hs`, `ecm_p2_ro`) and 9 MCU chip profiles with Read-Only safety locks on unverified/early profiles.
- **Tab 6 Vehicle-Aware Target Auto-Filter:** Added the **🎯 Car Only** toggle (`#sblAutoFilterChk`) that dynamically removes incompatible ECU targets based on connected platform (`P1`/`P2`/`P3`), ISO 3779 model year (fixed `2001–2009` `'1'..'9'` decoding), engine code, live `CEM` HW number, `PJB 0x4F` read-only lock, `TRM 0x23` presence, and simultaneous dual-CAN capability (`msCanMuxed`).
- **Live RAM-SBL Anti-Brick Recovery & Silicon Diagnostics:** Automatically re-attaches to an already-running HCS12/HCS12X RAM-SBL session without resetting the ECU (`0xB4`/`0xCC`, `PARTID` @ `0x001A`, PBL tail BCD HW recovery), decodes exact SBL flash/EEPROM firmware error codes (`ODD_ADDR`, `NOT_BLANK`, `PVIOL`, `ACCERR`, `ALIGN_ERR`, `CBEIF_BUSY`, `INVALID_PPAGE`/`EPAGE`), reads live silicon registers (`INITRM`/`INITEE`, `FSEC`, `ResetVec`) during Probe, and adds verified P1/P2 CEM part-number & PIN shuffle metadata (`31296881`, `30728356`, `08690719..722`, `30728906`, `30765471`).
- **Tab 5 `.txt` CarConfig Report Export & 15-Language Parity:** Added `Export Report (.txt)` with SHA-256, checksums, diffs, hex dump, and decoded parameters, plus full 15-language parity (`198/198` keys across all 15 languages).

---

### `v2.30.05` Clean-Room Reference Rewrite, GPL-3.0 SBL Attribution & Tab 5 UI Fix
- **Original Bilingual Reference Guides & Sanitized DTC Tables:** Replaced legacy service reference text with **24 originally authored TR/EN technical guides** (`REF-SRV-001`..`REF-SRV-024`) and **159 clean module-disambiguated core DTC variants** (`REF-DTC-*`). Sanitized `volvo_dtc_full.generated.h` to **`2,018` clean factual entries** (removing 2,129 placeholders and OCR/language artifacts) and renumbered internal lookup keys in `volvo_vin_decoder.generated.h`.
- **GPL-3.0 Attribution & Trademark Disclaimers:** Added explicit attribution for `Alain94W/VolvoSBLUploaderTool` (GNU GPL-3.0) in `volvo_sbl_embedded.generated.h`, `NOTICE`, and `README.md`, plus clear independent non-affiliation disclaimers.
- **Tab 5 Laptop Viewport Scroll Fix:** Applied scrollable layout rules to `#coding` so the P1 142-byte raw map and configuration parameters remain accessible on smaller laptop displays (reported by `Geci79` / VCC).

---

### `v2.30.03` End-to-End Security & Anti-Brick Hardening
- **Loopback HTTP & CSRF Protection:** Per-launch CSPRNG `X-Volvo-Token` validation (constant-time comparison), `SO_EXCLUSIVEADDRUSE`, strict `Host` (`127.0.0.1` / `localhost`), `Origin`, `Sec-Fetch-Site`, `POST`-only `/api/*`, `Content-Type: application/json`, 16-client cap, 16 KB header cap, 20 s deadline, and `X-Content-Type-Options` / `X-Frame-Options` / `Cache-Control` response headers.
- **Input, Parser & Path Hardening:** Lexer-aware top-level JSON scanner (ignores string contents & nested keys), single-pass JSON escape decoder, bounds-checked BCD/VIN decoding, Registry `HKLM` + `HKCU` J2534 discovery validated via `IsSafeLocalJ2534DllPath` on local `DRIVE_FIXED` `.dll` paths (`LOAD_WITH_ALTERED_SEARCH_PATH`, blocking UNC/`..`/`backups/`/reparse points), and canonical `backups/` path checks blocking reserved DOS device names (`CON`/`COM1`/`NUL`) and symlinks.
- **ECU Anti-Brick Interlocks & Disk Integrity:** Win32 `CreateFileA` + `WriteFile` + `FlushFileBuffers` size-verified backups, live vehicle-state checks (`RPM == 0`, `Speed == 0`) on mutating endpoints and ProgMode entry, pre-erase `READ_VBATT` re-checks (`>= 11.8V`), `SblHwProfile.allowWrite` gating (`000031327215`, `MC9S12XDT384`, and wildcard `ecm_hs` locked read-only), `EDC16C34` unverified zone locks (`0x100000..0x1BFFFF`, `0x1FE000..0x1FFFFF`) plus directly flashable `CAL256K` pre-backups, `HCS12` reset-vector & `CROSS_HW_PBL_MISMATCH` guards, `2×` repeatable Sector-0 read verification, joinable SBL worker shutdown, and hardened UI XSS/CSV/external-file write locks.
- **Expanded Telemetry, Teensy `VC1` PIN Recovery & CI Self-Test Gate:** Added Tab 2 multi-protocol `OBD-II` bitmask + `EDC16 UDS 0x22` + `Volvo D2 0xA6` diesel/DPF telemetry (`23` active metrics & derived readouts, 25-slot `~50 ms` Fast Tuning scheduler), Tab 5 optional Teensy 4.x `CEM PIN Recovery (VC1)` serial bridge (`tools/cem_pin_cracker/`), and automated `--selftest` execution in `.github/workflows/build.yml`.
- **`MongoosePro JLR` & Strict J2534-1/2 Transport Compatibility:** Preserves partial-batch `PassThruReadMsgs` frames when strict SAE J2534-1 drivers (`monpj432.dll`) return `ERR_TIMEOUT (0x09)` or `ERR_BUFFER_OVERFLOW (0x11)` with `numRx > 0`, filters `TX_MSG_TYPE` echoes, adds automatic single-controller `CAN_PS` (`0x030B`) HS↔MS pin-switching (`msCanMuxed`) while refusing live MS-CAN SBL flashing without simultaneous dual-bus hardware, permits one-shot normal-mode `0xD8` D2 wake broadcasts in `Read-Only` mode (periodic `0xD8` stays disabled), and hardens single-target `<meta>` CSRF token injection.

### `v2.30.02` Read-Only Safety Hardening (Thanks to `Geci79` / VCC Static Review)
- **VIN Probe Hygiene:** Removed service `0xB8` (*Write Data Block By Offset* in PJB variant 3420) from the `PJB 0x4F` MS-CAN VIN probe and disabled `0xB8` across the entire session in Read-Only mode. Only read-only `0xB9 0xFB` / `0xB9 0xF0` are used on `PJB 0x4F`.
- **Transport-Layer `READ_ONLY_SESSION_LOCK`:** Once `Read-Only` is checked in the top bar (or `PJB 0x4F` responds on MS-CAN), a deny-by-default allowlist is enforced directly inside `SendReceiveD2_Locked` and `SendReceiveIsoTpOnBus_Locked` (`0xB9`, `0xAE`, `0xA6`, `0xA7`, OBD `01–0A`, UDS `19/22/3E` only) — blocking all writes, clears, actuations, raw terminal frames, security access, and SBL ops before anything reaches the J2534 adapter.
- **Strict 142-Byte Double-Read Integrity:** `PJB 0x4F` `B9 FC` reads require **exact 142 bytes**, header `0x8C`, valid `$C101` checksum, and **two identical consecutive reads** before accepting a baseline (fails closed otherwise).
- **Offline Self-Test Expansion:** `--selftest` now tests both allowlist rejection and truncated/oversized/bad-header/bad-checksum/mismatched CarConfig acquisitions.

---

## 9. 🚧 Coming Soon — Tab 7: Universal Volvo P1 Dynamic Permanent Feature Patcher (`21` Modular Features)

> [!NOTE]
> **Coming Soon (Preview Only — Software Not Yet Published in `v2.30.03`):**
> **Tab 7** introduces a signature-verified, algorithmic dynamic patcher for Volvo P1 (`C30 / S40 / V50 / C70`) controllers (`CEM 0x50`, `CEML 0x40`, `DIM 0x51`, and `ECM 0x11 EDC16C34`). Every permanent feature can be applied **individually (`Only This`) in separate uploads or combined freely** on top of each vehicle's own read backup—with **zero bundled dumps** and full protection for `VIN`, Immobilizer, `CarConfig`, `2 KB PBL`, `$73FE` `SCL` zones, and `BOOT+CBOOT`.

### Planned Feature Catalog (`21` Individual & Combinable Mods)

| ECU | Count | Planned Individual Features (Separate Upload or Combined) |
| :--- | :---: | :--- |
| **`CEM 0x50`** (`HS-CAN 500k`) | **6** | **1.** Full LED Compatibility (Pure DC + No Bulb Warning + No Hyperflash) · **2.** Remote Unlock Approach + `$5362` Mirror Bridge (`20–40 s`) · **3.** US Park Lights (`3×` Rear Fog toggle, factory-solid parks/plate) · **4.** Reverse Flash-to-Pass `v11` (`3×` Front Fog toggle: `2×` Reverse + Front/Rear Fog + Fast `3× Stop` trigger `$1358 b7` + `$1CAA b3` latched high-beam guard) · **5.** Low-Beam Footwell Bridge (`SendSignal $55EB`) · **6.** Reverse Lamp CAN Bridge (`CEM → DIM R`) |
| **`CEML 0x40`** (`MS-CAN 125k` · Outside `$73FE`) | **4** | **7.** Low-Beam Footwell LED (Dome Light Off) · **8.** Reverse Flash-to-Pass Fast `3× Stop` Bridge (`$11DF b7`, `< 2 ms`, zero `RPM` conflict) · **9.** F1 4-Flash Brake Strobe (`80/80 ms`, all 3 stop lamps) · **10.** Welcome Mirror Puddle LEDs (ignition-off key-fob unlock via `SendSignal $D8F7`) |
| **`DIM 0x51`** (`MS-CAN 125k` · Block-0 `v6`) | **2** | **11.** Trip Computer `TEMP` + Live Speed on `MPH` tab (preserving trip odometer & average speed) · **12.** Manual Gear Indicator `v6` (`1–5 / R / N / -`) |
| **`ECM 0x11`** (`Bosch EDC16C34-2.30` · `SW 1037503149P403850_`) | **9** | **13.** EGR / DPF / ADM (Eolys) & Start-Stop (`P0616`/`P2530`) Off + `105` Restored Critical Safety DTCs · **14.** `Vmax 260 km/h` + `Rail 1690 bar` · **15.** Launch Control `2500 / 2440 RPM` · **16.** Synchro Popcorn `4500 / 4420 RPM` · **17.** Synchro Hardcut `4500 / 4485 RPM` · **18.** Standalone `Mod 1` EcoPlus Comfort `v3` (`~125 HP / 285 Nm`) · **19.** Standalone `Mod 2` Stage 1+ Clean `v3` (`~140 HP / 312 Nm`) · **20.** Standalone `Mod 3` Stage 1+ Smoke `v3` (`~148 HP / 328 Nm`, `1st–6th` gear torque limit removed `340 Nm`) · **21.** **`⭐ v3` 3-Mode Switchable Full Multimap** (`Brake + Cruise +/-` atomic `r15` switch: Mod 1 EcoPlus boot default / Mod 2 Popcorn / Mod 3 Smoke Hardcut No-Gear-Limit + Launch 2500 + EGR/DPF/ADM/SS Off + Vmax 260 + 105 DTCs, `12/12` `0xCAFEAFFE` auto-checksum) |

<div align="center">

### Tab 7 Preview (Coming Soon): All `21` Modular P1 Mods (`CEM` / `CEML` / `DIM` / `ECM`)
![Tab 7 Coming Soon: Universal Volvo P1 Dynamic Feature Patcher](docs/screenshots/06_tab7_p1_mods_coming_soon.png)

---

### Tab 7 Preview (Coming Soon): `ECM 0x11` Bosch `EDC16C34` Calibration & `v3` 3-Mode Multimap
![Tab 7 Coming Soon: ECM EDC16C34 Multimap v3](docs/screenshots/06b_tab7_ecm_multimap_coming_soon.png)

</div>

---

## Code Signing & Build Provenance Policy

Release builds are transparently compiled on GitHub-hosted `windows-latest` runners via [`.github/workflows/release-sign.yml`](.github/workflows/release-sign.yml) with **GitHub Build Provenance Attestations** (`actions/attest-build-provenance@v2`), `SHA256SUMS.txt`, and free open-source Authenticode signing prepared for [SignPath.io](https://signpath.io) / [SignPath Foundation](https://signpath.org). See [CODE_SIGNING_POLICY.md](CODE_SIGNING_POLICY.md) for provenance, team roles, privacy policy, and verification commands (`Get-AuthenticodeSignature .\volvo_diag_server.exe` and `gh attestation verify`).
