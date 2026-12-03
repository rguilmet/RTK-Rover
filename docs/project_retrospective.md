# Project Retrospective: RTK Rover Development & AI Pair Programming

**Document Version:** `v4.0.0`  
**Firmware Baseline:** `RTK_Rover v0.14.6` (Plan 1 Archived; Plan 2 Bench-Complete)  
**Shared Core & Companion Ecosystem:** `Field_Instrument_Core v1.2.5` (`FICP v1.0.0`) | `RTK-Rover-Mobile v0.5.16` (`versionCode 25`) | `Field_Instrument_Reference` | `Magnetic_Field_Scanner v6.0.1`  
**Base Station & CLI Software:** `e220_pacer.py v3.7.1` | `stage2_bench_verify.py v1.0.3` | `verify_g1_outdoor_soak.py v1.1.0` | `test_rover_core_math.py v1.7.0` | `cogo_solver.py v1.2.0` | `check_secrets.py v1.1.1`  
**Mechanical CAD Baseline:** `v2.2.7`  
**Date:** December 3, 2026  
**Status:** Plan 1 Archived; Plan 2 Bench-Complete -- Ready for Outdoor Field Trial & `v0.15.0` Close-Out  
**Participants:** Lead Systems Engineer & Antigravity AI Pair Programmer

---

## 1. Executive Reflection

The **RTK Rover** project evolved from empty directories and component datasheets into a field-proven, centimeter-accurate cadastral surveying instrument, expanded into a modular 5-repository embedded + mobile ecosystem (`Field_Instrument_Core`, `Field_Instrument_Reference`, `RTK_Rover`, `RTK-Rover-Mobile`, and `RTK_Rover_Private`) alongside a dual-toolchain (`CadQuery` + `OpenSCAD`) enclosure and base-station LoRa pacing stack.

Operating in dense New England timber in rural southern Maine where tree canopy, multipath, and fence iron challenge both GNSS phase lock and 900 MHz radio links, the standalone system recovered lost historical property monuments (`1.9 in` / `4.8 cm` deed closure in early field walks; `92.8% RTK_FIX` and `15/15` fixed pins across a `2h 40m` `7,481 ft` canopy survey) through **`v0.10.7`**. Plan 1 then extracted reusable ESP32-S3 hardware/UI/math layers into **`Field_Instrument_Core`**, and Plan 2 delivered `FICP v1.0.0` over BLE 5.0, Core 0 dual-source `LoRa` + cellular `NTRIP` arbitration (`RTK_Rover v0.14.6`), serviceable `CAD v2.2.7` mechanics, and the native Jetpack Compose **`RTK-Rover-Mobile v0.5.16`** companion app.

Across firmware, RF, mechanics, and Android, what consistently moved the needle was refusing surface workarounds: ELF section audits solved invisible `DRAM0` exhaustion, waveform timing characterized `E220` `AUX` transitions, `I2C1` bus isolation solved external cable stalls, lock-free framebuffer handshakes bypassed Core 1 mutex starvation, `69/69` STEP collision checks validated printed geometry, and root-cause debugging caught subtle C++ vtable wipes, non-recursive mutex deadlocks, and BLE payload frame ceilings on live hardware.

---

## 2. Evolutionary Timeline (`Oct 20 - Dec 3, 2026`)

```mermaid
timeline
    title RTK Rover & Companion Evolution (v0.1 -> v0.14.6, Mobile v0.5.16, CAD v2.2.7)
    section Phases 1 - 6.1 : Core Foundations (Oct 20 - Nov 7)
      : Dual-Core FreeRTOS + Bowring Midpoint Kinematics + LVGL 9 UI
      : Sibling Repo Decoupling (RTK_Rover_Private) + COGO + check_secrets.py
      : Half-Duplex 900MHz LoRa Telemetry, Rate Switch & Cadastral poly_order
      : AXP2101 UPS, PSRAM DRAM0 Rescue (v0.7.5), 18-Clk I2C0 Clear & RoverAudio (v0.7.7)
    section Phase 8 & Phase 9 : Bus & RF Hardening (Nov 8 - Nov 16)
      : Single-UART UM982 COM1 Multiplex (freeing IO47/48) & MMC5983MA (v0.8.0)
      : Independent Code Review (F-01..F-22) & AXP2101 VBUS_GOOD / VBAT Boost Fixes
      : GPS-Disciplined 5s TDMA, Stage 1 E220 Silicon Audit & Arch 2B Mailboxes (v0.8.12)
      : UART0 printf Redirect, 48B V3 Telemetry & stage2_bench_verify.py (v0.8.14)
    section Phase 10 & Plan 0 : Canopy Trial, Enclosure & Tile 0 (Nov 15 - Nov 24)
      : SEN0696 Passive Bring-Up & 2h 40m Canopy Trial test/_053 (92.8% RTK_FIX)
      : Dual-Toolchain Enclosure CAD v2.2.4 (62/62 Zero-Overlap Audit)
      : Isolated I2C1 SEN0696 + ahrs_9dof + Unified Tile 0 Log-Triangle (v0.9.0..v0.10.2)
      : Lock-Free FB Screenshots, BS Base Map Symbol & A/Line->B Readout (v0.10.3..v0.10.7)
    section Plan 1 & CAD v2.2.7 : Ecosystem Modularization (Nov 25 - Nov 26)
      : Field_Instrument_Core Extracted + Dual-Board CI (MFS v6.0.1 / Rover v0.11.0)
      : Field_Instrument_Reference (60 PDFs) & Shared e220/um98x Tooling
      : CAD v2.2.7 Hollow Plunger Housing, Plunger_Capture_Clip & Luban PETG Profiles (69/69)
    section Plan 2 : FICP BLE 5.0 & Android Companion (Nov 25 - Dec 3)
      : F-03 Survey Hardening, G1 CMP>FLT Priority & AXP2101 <3.40V SD Flush (v0.11.1..v0.11.3)
      : FICP BLE 5.0 Bridge, Dual-Source rtcm_arbiter & 0x82..0x8A/0xA1 RPCs (v0.12.0..v0.14.0)
      : Ring Logger Vtable Fix, LVGL Vector Compass, Tile 4 Subtabs & Split Snapshots (v0.14.1..v0.14.6)
      : RTK-Rover-Mobile v0.5.16 6-Tab Compose UI + Decoupled Auto-Start/NTRIP (R5CW20DHYER)
```

---

## 3. Evolution of Human-AI Engineering Collaboration

### 3.1. From Prompting to Peer Architecture Reviews
* Early iterations established warning-free compilation (`--warnings default`) and semantic versioning across firmware (`ROVER_FIRMWARE_VERSION`) and Python scripts (`__version__`).
* By Phase 9 and Plan 0, live field feedback drove tighter convergence: Arch 2B Ping-Pong Mailboxes after Stage 1 silicon measurements (`e220_pacer.py v3.7.1`), unified Tile 0 Log-Scale Triangle + Auto-Bullseye (`v0.10.0`), and signed `A:` / `Line->B:` progress (`v0.10.7`).

### 3.2. Context & Workflow Scaling (`.agents/`, Workspace Skills & Multi-Model Roles)
* Separating public project documentation (`README.md`, `CHANGELOG.md`, `docs/*.md`, `docs/plans/*.md`) from `.gitignore`'d `.agents/` session handoff files kept repository history focused while enabling fast cold restarts.
* Recurring release, CAD, and log-analysis runbooks were codified in `.agents/skills/` (`rtk-firmware-release`, `rtk-cad-pipeline`, `rtk-field-log-analysis`), paired with a two-tier Planner / Executor handoff workflow and automated `check_secrets.py` + `pre-push` checks.

### 3.3. Cross-Stack UI Polish & Human-Centered Design Convergence
* Building `RTK-Rover-Mobile` alongside `RTK_Rover` created rapid cross-pollination: aligning `A:DEED` / `A:HERE` wrap-around anchors (`v0.5.9`), porting the Android surveying compass bezel and recessed bubble back to ESP32 LVGL v9 `LV_EVENT_DRAW_MAIN` (`v0.14.5`), splitting `PIN` and `WP` tabs cleanly (`v0.5.13`), and reorganizing `Setup` toggles into 3-across rows (`v0.5.12`) matching Rover Tile 5.
* Equally valuable was knowing when to step back and rethink a UX pattern: collapsing NTRIP controls into a single 3-state cycling button (`v0.5.15`) mixed a sticky preference (`Auto NTRIP`) with live session actions (`Start`/`Stop`), which user critique caught immediately and resolved in `v0.5.16` via `Auto-Start: ON/OFF` + 1-tap `Start NTRIP` / `Stop NTRIP`.

---

## 4. Key Lessons Learned (The Good, The Bad, and The Ugly)

### 4.1. Architectural Wins Worth Preserving
* **Hardware Continuity Checks at Boot:** Active `M0`/`M1` `AUX` pulse verification, `UM982 COM1` `VERSIONA`/`MODE`/`LOGLIST` auditing, and `I2C` probe diagnostics convert silent wiring faults into explicit boot messages.
* **Lock-Free Cross-Task Interfaces:** `xQueueOverwrite()` between Core 0 and Core 1, task-scoped `s_io_owner_task` ring logger re-entrancy (`s_buf_mux`/`s_file_mux`), and the one-shot PSRAM framebuffer capture handshake inside `fic_lvgl_port` eliminate UI lockups.
* **Shared Core Library & Automated Regression Suites:** Extracting `Field_Instrument_Core v1.2.5` kept both `RTK_Rover` and `Magnetic_Field_Scanner` compiling cleanly (`0` warnings) while `test_rover_core_math.py v1.7.0` (`13/13`), `verify_g1_outdoor_soak.py` (`2/2`), and `:app` + `:fic-ble-sdk` JUnit tests (`26/26`) protected critical state-machine and geodesic invariants.
* **Parametric Dual-Toolchain CAD (`v2.2.7`):** Keeping `rover_specs.py` synced with `rtk_rover_enclosure.scad` and running `69/69` `0.0000 mm^3` rest and full-stroke checks prevented enclosure regressions through hardware connector and plunger redesigns.

### 4.2. Subtle Failure Modes Uncovered & Resolved
* **Invisible `UART0` Console Leaks & `I2C0` Cable Stalls (`v0.8.x - v0.9.0`):** Redirected C `printf()` / `ESP_LOG` off LoRa `UART0` to `SerialLogger`, and isolated `SEN0696` onto freed `I2C1` (`GPIO 47/48`) to eliminate `~6/min` `err=0x103` stalls.
* **Flat-Spin Ellipsoid Rank Deficiency & Core 1 `lvgl_mux` Starvation (`v0.9.1 - v0.10.4`):** Solved 2D spin Z-bias drift with regularized `3D -> 4-param` sphere fallback + `BZ_ref` self-heal, and solved screenshot lock starvation with in-task LVGL framebuffer capture + 2-row internal DMA writes.
* **C++ `fs::File` Vtable Wipe in `fic_ring_logger_init()` (`v0.14.3` / `Field_Instrument_Core v1.2.5`):** Raw `memset()` zeroed the C++ `fs::File` vtable pointer inside `fic_ring_logger_t`, causing immediate reboots on first `REC ON` tap until `File` initialization was fixed in Core.
* **Non-Recursive FreeRTOS Mutex Boot Self-Deadlock (`v0.14.1`):** Acquiring `settings_lock()` in `ble_bridge_rpc.cpp` before calling `settings_get_snapshot()` (which locks `s_settings_mux` internally) hung `setup()`, reinforcing strict acyclic lock ownership.
* **Monolithic FICP Snapshot Overflow (`1024 B` Limit, `v0.14.6` / `v0.5.11`):** Adding 7 logging/auto-off state fields pushed `STATE_SNAPSHOT_RSP("all")` to `~1,058 B`, causing reconnect loops until `FicBleClient` split startup sync into `"settings"` (`~767 B`) + `"runtime"` (`~348 B`).
* **Policy-vs.-Action Confusion in Field UI (`v0.5.15 -> v0.5.16`):** Mixing `Auto NTRIP` policy with `Start`/`Stop` actions inside one cycling button confused operators; separating `Auto-Start: ON/OFF` from `Start/Stop NTRIP` made intent immediately clear.

---

## 5. Enduring Engineering Principles

1. **Core Affinity & Physical Bus Isolation:** Keep Core 0 dedicated to UART/kinematics and Core 1 dedicated to I2C/UI/BLE/storage; isolate noisy off-board cables onto separate I2C buses (`I2C1`).
2. **Never Share Non-Owner Mutexes Across Real-Time & Background Tasks:** Use lock-free handshakes (`xQueueOverwrite()`, one-shot pointer + binary semaphore capture) instead of blocking Priority-1 background tasks on Priority-2/3 GUI locks.
3. **Explicit Memory-Tier Discipline on PSRAM SoCs:** Preserve internal DMA/wireless `DRAM0` (`<= 25%` static `.bss`) via explicit `MALLOC_CAP_SPIRAM` buffers, scoped `extmem_enable(64)` -> `4096`, and keep SPI-Flash-touching task stacks in internal SRAM.
4. **Pure ASCII, Single-Read Modularity & Privacy Separation:** Keep active firmware source modules concise (`<= 800 lines`), enforce 7-bit ASCII logs/UI, and keep all personal survey records/credentials strictly inside `RTK_Rover_Private` gated by `check_secrets.py`.
5. **Measure Silicon & Physics Directly:** From E220 `AUX` waveforms and ELF `.dram0.bss` maps to `STEP` full-stroke clearance checks and live hardware screenshots, verify physical behavior directly.
6. **Separate Persistent Policy from Live Actions in Field UI:** Keep mode preferences (such as `Auto-Start: ON/OFF`) distinct from immediate execution triggers (`Start NTRIP` / `Stop NTRIP`).
7. **Respect C++ Lifetimes, Acyclic Lock Hierarchies & Protocol Frame Budgets:** Never `memset()` non-POD C++ members, never nest non-recursive mutex wrappers around getters that acquire the same lock, and bound BLE protocol messages cleanly under MTU/frame limits.

---

## 6. Conclusion & Forward Horizon

At **`RTK_Rover v0.14.6` (`Field_Instrument_Core v1.2.5`, `RTK-Rover-Mobile v0.5.16`, `CAD v2.2.7`, `e220_pacer.py v3.7.1`)**, Plan 0 and Plan 1 are archived and Plan 2 is verified bench-complete across firmware (`COM3`), mechanical CAD, and the live Android companion (`R5CW20DHYER`).

Immediate next steps:
* **Outdoor Field Trial & `v0.15.0` Minor Release Close-Out:** Execute an end-to-end outdoor walk testing `v0.14.6` + `v0.5.16` together (`SLV FIX`, cellular NTRIP `Auto-Start` failover, `F-03` survey logging, `A: DEED`/`A: HERE` stakeout, and `G1`/`G5` verification), sync `project_overview.md` + `user_manual.md`, and archive `plan_2_rover_enhancements_and_android_companion.md`.
* **Mobile Map Expansion:** Deliver Persistent Multi-MBTiles Library & Semi-Transparent Terrain/Topo Overlay in `RTK-Rover-Mobile`.
