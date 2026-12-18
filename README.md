# Volvo OBD Professional (`v2.28.01-BETA`)

<div align="center">

![Volvo OBD Professional Dashboard](docs/screenshots/dashboard.png)

### Native Windows SAE J2534 Diagnostic, Telemetry & P1 Feature Suite for Volvo Vehicles
**Developer:** [Ayem Kaan Yildirim — Automotive Systems & Energy Storage Engineer](https://kaanyildirim.com/)  
**Lightweight Local Web Dashboard (`http://127.0.0.1:8090`) · Zero SQL Server, IIS, or Java Dependencies**

[![Release](https://img.shields.io/badge/Release-v2.28.01--BETA-blue.svg)](#-quick-start)
[![Platform](https://img.shields.io/badge/Platform-Windows%2010%20%7C%2011-lightgrey.svg)](#-quick-start)
[![Hardware](https://img.shields.io/badge/Hardware-SAE%20J2534%20PassThru-success.svg)](#-100-live-verified-capabilities-2010-volvo-v50-16d)
[![License](https://img.shields.io/badge/License-Proprietary-red.svg)](LICENSE.md)

</div>

---

## Overview

**Volvo OBD Professional** is a standalone Windows diagnostic, live telemetry, vehicle configuration, and P1 feature customization application. Double-clicking `BASLAT.bat` starts the local native server (`volvo_diag_server.exe`) and serves the 7-tab browser interface (`index.html`) directly on `http://127.0.0.1:8090`, working with standard **SAE J2534 PassThru** adapters without heavy third-party runtimes.

---

## ✅ 100% Live-Verified Capabilities (`2010 Volvo V50 1.6D`)

All capabilities listed below were physically connected, tested, and verified working on a live **`2010 Volvo V50 1.6D` (Manual)** using **DrewTech MongoosePro JLR** and **Teensy 4.0 Dual-CAN J2534** adapters:

### Diagnostic, Telemetry & ECU Tools
- **Dual-Bus Vehicle Detection & Diagnostics:** Automatic J2534 adapter discovery from Windows Registry, live battery voltage readout, automatic VIN decoding, **16-module ECU identification** across both HS-CAN and MS-CAN, multi-module fault code scanning, and **15/15 module DTC clearing**.
- **Live Sensor Telemetry & CSV Road Logger:** Real-time streaming of **10 live engine sensors** (RPM, vehicle speed, fuel rail pressure, turbo boost/MAP, coolant temperature, intake air temperature, ambient temperature, battery voltage, engine load, and throttle position) with one-click timestamped `.csv` export.
- **Factory DTC Search & Service Reference Browser:** Multi-variant fault code lookup with module filtering and **80 offline service & calibration reference guides**.
- **PIN-Free P1 Vehicle Configuration Viewer:** Live read and offline inspection of the 142-byte P1 vehicle configuration map with structured feature toggles and hardware protection locks.
- **ECU Memory Backup & Verified Flash Updates:** Full ECU memory backups (`CEM`, `CEML`, and `DIM` Flash + EEPROM) and guarded differential Flash updates with automatic pre-write backup and readback verification.

### 8 Live-Verified Permanent P1 Vehicle Features *(Active Without OBD Cable)*
1. **US Park Lights (`3×` Rear Fog Toggle):** Default OFF; pressing Rear Fog 3 times toggles permanently. Front turn signals stay lit with parking lights and cut cleanly when signaling.
2. **Remote Unlock Welcome Lights + Welcome-Only Mirror Puddle LEDs:** Remote unlock illuminates parking lights (`20–40s`) and mirror puddle LEDs cleanly when ignition is off (no low-beam flicker).
3. **Full LED Compatibility (Zero Resistors / Zero Warnings):** Pure DC low-beam output with zero dash bulb-out warnings and no indicator hyperflash.
4. **Low-Beam Footwell LEDs (Roof Dome Light Off):** Footwell LEDs turn on with low beams without lighting the roof dome lamp while driving.
5. **Reverse Flash-to-Pass + Front Fog Strobe (`3×` Front Fog Toggle):** Default OFF; pressing Front Fog 3 times toggles permanently. High-beam flash pulses rear white reverse lamps and front fog lights together without triggering rear parking sensors.
6. **F1-Style 4-Flash Synchronized Brake Strobe:** All 3 brake lamps strobe 4 times synchronously on pedal press, then remain solid with zero steering-lock or bulb faults.
7. **Cluster Trip Computer — Live Coolant Temp + Speed:** Selecting Average Speed on the instrument cluster stalk displays live `SU SICAK` (coolant temp) and `HIZ` (vehicle speed) with `-40 C` hidden cleanly.
8. **Cluster Manual Transmission Gear Indicator (`1–5 / R / N / -`):** Displays active forward gears `1–5`, neutral `N` when coasting/declutched, `-` when stopped, and `R` when shifted into reverse.

---

## 📸 User Interface Walkthrough (`7` Tabs)

<div align="center">

### Tab 1: System Scan, Multi-Module DTCs & Factory Code Lookup
*Runs HS-CAN + MS-CAN ECU scans, clears trouble codes across all responding modules, and searches multi-variant Volvo fault descriptions.*
![Tab 1: System Scan & DTCs](docs/screenshots/01_diagnostics_scan.png)

---

### Tab 2: Live Sensor Telemetry & Road-Test CSV Logger
*Streams live OBD-II engine metrics in real time and exports timestamped CSV logs for road testing.*
![Tab 2: Live Data Telemetry](docs/screenshots/02_live_telemetry.png)

---

### Tab 3: Service & Calibration Reference Library
*Provides searchable service/calibration documentation across 44 Volvo models alongside platform-guarded routine panels.*
![Tab 3: Service & Calibrations](docs/screenshots/03_service_calibrations.png)

---

### Tab 5: Vehicle Configuration Inspector (`CarConfig`)
*Displays the structured vehicle configuration map with bidirectional option controls and hardware-safety locks.*
![Tab 5: Vehicle Configuration](docs/screenshots/04_car_configuration_cem.png)

---

### Tab 6: ECU Memory Backups, Diff Preview & DIM Service Tools
*Reads and backs up ECU Flash/EEPROM images, previews exact byte/sector differences before writing, inspects Hex/ASCII dumps, and includes DIM replacement odometer service calibration.*
![Tab 6: ECU Memory & DIM Tools](docs/screenshots/05_ram_sbl_dim_memory.png)

---

### Tab 7: Permanent P1 Feature Selector (`11` Options · `CEM / CEML / DIM`)
*Inspects your vehicle's own loaded ECU backup, highlights compatible vs already-active permanent features, and prepares the patched file for safe writing in Tab 6.*
![Tab 7: Permanent P1 Feature Selector](docs/screenshots/06_cfe_permanent_features.png)

</div>

---

## ⚡ Quick Start

1. Install your Windows **32-bit SAE J2534 PassThru** driver and plug the adapter into the OBD-II port.
2. Turn ignition to **Position II** (engine off; maintain steady battery voltage `>= 12.2V`).
3. Double-click **`BASLAT.bat`** (or run `volvo_diag_server.exe`) and open **`http://127.0.0.1:8090`** in your browser.
4. Select your J2534 adapter from the top bar and click **Connect**, then **Auto Detect**.

---

## 👨‍💻 Developer & License

- **Author:** [Ayem Kaan Yildirim](https://kaanyildirim.com/) (*Automotive Systems & Energy Storage Engineer*)
- **Terms of Use:** Distributed strictly as proprietary closed-source BETA software. See [LICENSE.md](LICENSE.md) for full restrictions and disclaimer terms.
