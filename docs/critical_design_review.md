# Critical Design Review (CDR) - RTK Rover

**Document Version:** `v4.0.0`  
**Firmware Baseline:** `RTK_Rover v0.14.6` (Plan 1 Archived; Plan 2 Bench-Complete)  
**Shared Core & Companion Ecosystem:** `Field_Instrument_Core v1.2.5` (`FICP v1.0.0`) | `RTK-Rover-Mobile v0.5.16` (`versionCode 25`) | `Field_Instrument_Reference` (`60` vendor PDFs) | `Magnetic_Field_Scanner v6.0.1`  
**Base Station & CLI Software:** `e220_pacer.py v3.7.1` | `stage2_bench_verify.py v1.0.3` | `verify_g1_outdoor_soak.py v1.1.0` | `test_rover_core_math.py v1.7.0` | `cogo_solver.py v1.2.0` | `check_secrets.py v1.1.1`  
**Mechanical CAD Baseline:** `v2.2.7` (`9/9` manifold STL parts, `69/69` `0.0000 mm^3` real-STEP & full-stroke clearance checks, Snapmaker Luban `4.15.0` PETG profiles)  
**Date:** December 3, 2026  
**Status:** Plan 1 Archived; Plan 2 Bench-Complete (`COM3` + Samsung Galaxy S23 Ultra Verified) -- Ready for Outdoor Field Trial & `v0.15.0` Close-Out  
**Author:** Engineering Team (Pair Programming Collaboration)

---

## 1. Executive Summary

The **RTK Rover** project was engineered to deliver an ultra-compact, centimeter-accurate, dual-antenna RTK GNSS receiver, cadastral boundary pin locator, and field survey instrument. Built around the **Waveshare ESP32-S3-Touch-LCD-3.5B**, **Holybro H-RTK Unicore UM982**, **Ebyte E220-900T30S** 1W LoRa transceiver, and pole-beam **DFRobot SEN0696** (`BMI323 + BMM350 + BMP581`) 10-DOF sensor, the system projects dual-antenna moving-baseline kinematics (`0.2 deg` true heading) directly to the survey pole centerline and ground tip (`1.800 m`).

Through Plan 0 (`v0.8.19 -> v0.10.7`), Plan 1 (`Field_Instrument_Core`, `v0.10.8 -> v0.11.0`), and Plan 2 (`FICP v1.0.0` BLE 5.0 + Android Companion, `v0.11.1 -> v0.14.6` & `RTK-Rover-Mobile v0.5.16`), the platform evolved into a dual-mode standalone + Android-tethered instrument featuring:
1. **Shared Multi-Instrument Core & 5-Repo Boundary (`Field_Instrument_Core v1.2.5`):** Consolidated shared ESP32-S3 BSP, `I2C0`/`I2C1` bus arbitration, LVGL v9 port/lock-free screenshot capture, ES8311 audio, Wi-Fi web portal, storage/ring loggers, matrix/9-DOF fusion, and the generic `FICP v1.0.0` BLE 5.0 companion engine alongside `Magnetic_Field_Scanner`, backed by CI builds (`-Target All`, `0` warnings) and host math tests.
2. **Core 0 Dual-Source `rtcm_arbiter` & E220 Arch 2B Link (`v0.8.12`, `v0.13.0`, `e220_pacer.py v3.7.1`):** Routes both 900 MHz LoRa (`4.8k/9.6k/19.2k` TDMA w/ `<= 200 B` coalescing and `48 B` V3 telemetry) and BLE `STREAM_RX` cellular NTRIP (`4 KB` PSRAM ring) through one `CRC24Q` gatekeeper into `UM982 COM1`, with `AUTO` failover (`3000 ms` silence threshold, 3-frame LoRa hysteresis) and local/remote `RTCM SRC` control (`0x88`).
3. **FICP v1.0.0 BLE Bridge & `RTK-Rover-Mobile v0.5.16` 6-Tab Android Companion:** Streams `5 Hz` 83-byte LE binary telemetry (`0x81`, including live tare/mag-cal flags and `0..100%` progress), bidirectional `STATE_SNAPSHOT` / `CONFIG_UPDATE` / `250 ms` `STATE_EVENT` sync across 6 logger toggles + `auto_shutdown_battery_min`, RPCs (`0x82..0x8A`, `0xA1`), and chunked SD file transfer (`0x30..0x34`) to a 6-tab Kotlin + Jetpack Compose companion app (`Setup`, `Map`, `Guide`, `Pins`, `Waypoints`, `Level`).
4. **Hardened Canopy Survey, Low-Battery Flush & Vector UI (`v0.11.1..v0.14.6`):** Added `F-03` epoch-deduplicated survey stratification with Welford sigma and tilt gating, calibrated-beam `[CMP]` priority over noisy `SLV FLT`, `5 s` debounced `< 3.40 V` `AXP2101` SD/settings flush (`G5`), LVGL v9 `LV_EVENT_DRAW_MAIN` Tile 3 surveying compass + recessed bubble well, and 4-subtab (`GNSS`/`RF`/`SYS`/`LINK`) fixed-card Tile 4 diagnostics.
5. **Serviceable Enclosure & Privacy Hygiene (`CAD v2.2.7`, `check_secrets.py v1.1.1`):** Added `Back_Chassis_Frame` unified hollow plunger housing, horizontal `Plunger_Capture_Clip` (`9/9` manifold solids, `69/69` `0.0000 mm^3` rest and full-stroke checks), Luban `4.15.0` PETG slicer profiles, and public/private separation (`RTK_Rover_Private`).

This Critical Design Review documents what succeeded (**The Good**), architectural traps diagnosed and resolved across hardware, firmware, and Android (**The Bad**), silicon/RTOS/protocol physics that required permanent guardrails (**The Ugly**), quantitative bench/field metrics, and readiness for the combined outdoor field trial (`v0.15.0` close-out).

---

## 2. Technical System Architecture Audit (`v0.14.6` + `RTK-Rover-Mobile v0.5.16`)

```text
+---------------------------------------------------------------------------------------------------+
|                     DUAL-CORE ESP32-S3 + BLE 5.0 COMPANION ARCHITECTURE (v0.14.6)                 |
+-------------------------------------------------+-------------------------------------------------+
| CORE 0: Real-Time Telemetry & Kinematics (Pri 4)| CORE 1: Audio, UI, I2C0/1, BLE & SD (Pri 4..1)  |
| * RoverCore0 task stack in Octal PSRAM (+8 KB)  | - RoverAudio (Pri 4, SRAM): <1ms ES8311 I2S     |
| - E220 LoRa UART0 (IO41/42 @ 115200, CH75 4.8k) |   * Dual-tone L/R chirps + Geiger/Beeps/Chimes  |
| - rx_stage CRC24Q + BLE STREAM_RX (4 KB PSRAM)  | - lvgl_port_task (Pri 3): LVGL 9 QSPI @ 40 MHz  |
|   -> Single-Gateway rtcm_arbiter (AUTO/LORA/    |   * 16-row DMA buf (10.2 KB), extmem_enable(64) |
|      NTRIP, 3s failover, 3-frame hysteresis)    |   * Lock-free FB capture handshake (screenshot) |
| - UM982 COM1 TX (Serial1 IO17/18, s_com1_tx_mux)|   * Tile 3 LV_EVENT_DRAW_MAIN surveying compass |
| - UM982 COM1 RX 3-Way Line Demuxer              |   * Tile 4 4-subtab (GNSS/RF/SYS/LINK) cards    |
|   (GGA w/ gga_seq, RMC, GST, GSV, GGAH, HDG, BS)| - RoverUI (Pri 2, PSRAM stack): I2C0 + I2C1     |
| - 3D Midpoint Lever-Arm + Bowring ECEF->WGS84   |   * I2C0 (IO7/8): Touch, RTC, AXP2101 (<3.40V), |
| - Deep-Woods Heading Fusion (FIX>CMP>FLT>GYR)   |     ES8311, QMI8658 (0.4Hz when I2C1 active)    |
| - Sec 0 48B V3 Uplink + 4-ACK 3-Rate Switch     |   * I2C1 (IO47/48): SEN0696 25-30Hz + CAL MAG   |
| - xQueueOverwrite -> roverStateQueue (<=2ms wk) | - loopTask (Pri 1, SRAM): FICP v1.0.0 BLE Bridge|
| - esp_task_wdt supervision (COM1 TX guarded)    |   * 5Hz 0x81 (83B), 0x82..0x8A/0xA1 RPCs,       |
|   ZERO printf() on UART0 (-> SerialLogger)      |     250ms STATE_EVENT diff, BLE/Wi-Fi mutex,    |
|                                                 |     F-03 SD survey flush, 2-row DMA BMP writes  |
+-------------------------------------------------+-------------------------------------------------+
| COMPACT BLE 5.0 LINK (MTU 517, FICP v1.0.0, CTRL_RX/TX + STREAM_RX, 1024 B Max Payload Ceiling)   |
+---------------------------------------------------------------------------------------------------+
| ANDROID COMPANION: RTK-Rover-Mobile v0.5.16 (`fic-ble-sdk` + 6-Tab Compose UI on Galaxy S23 U)   |
| - FicBleClient: Sequential "settings" (~767B) + "runtime" (~348B) snapshots; 1Hz notif throttle   |
| - RoverCompanionService: Foreground BLE + Cellular NTRIP (Auto-Start ON/OFF + Start/Stop NTRIP)   |
| - 6 Tabs: Setup | Map (GIS/MBTiles) | Guide (NAV) | Pins (PIN QC) | Waypoints (WP File) | Level   |
+---------------------------------------------------------------------------------------------------+
```

---

## 3. The Good: Architectural Triumphs

### 3.1. Strict Core Affinity & Single-UART `UM982 COM1` Consolidation (`v0.8.0`)
* **Asymmetric Core Isolation:** Core 0 owns all high-throughput UART streaming (`E220` + `UM982 COM1`), RTCM3 `CRC24Q` gatekeeping, `BASEINFOA` ECEF conversion, and 30 Hz lever-arm kinematics with zero I2C or LVGL coupling (`xQueueOverwrite` into `roverStateQueue`).
* **Single-UART Multiplexing (`COM1` Only):** Consolidating RTCM3 TX + command TX (`s_com1_tx_mutex`, `4096 B` TX ring) and NMEA/`UNIHEADINGA`/`BASEINFOA` + `#`/`$command` RX onto `Serial1` (`GPIO 17/18`) freed `Serial2` (`GPIO 47/48`) and `~6 KB` internal `DRAM0`, enabling physical electrical isolation of the external `SEN0696` cable onto `I2C1`.

### 3.2. Architecture 2B Ping-Pong Mailboxes & GPS-Disciplined TDMA (`v0.8.12`)
* **Zero Epoch Queue Backlog (`e220_pacer.py v3.7.1`):** A dedicated background ingress thread decodes TCP RTCM3 from `str2str` (`1006(5),1074,1084,1094,1230(10)`), drops empty MSMs (`<= 28 B`), and overwrites per-type ping-pong mailboxes (`2.5 s` dynamic / `15.0 s` static TTL). Starvation-fair constellation round robin anchored to `1074` plus `<= 200 B` frame coalescing saturates channel efficiency cleanly across `4.8k`, `9.6k`, and `19.2k` air rates.
* **Consolidated `Second 0` Window & 3-Rate Switching:** Consolidated the `48 B` V3 uplink (`FW:vX.Y.Z` + ANT1/ANT2/pitch/noise/RSSI) and single Mode 0 RSSI query into `Second 0`, backed by 4-ACK `Second 1` / Mode 3 `Second 2` remote air-rate switching and a 60s failsafe rollback.

### 3.3. Isolated `I2C1` `SEN0696` Fusion, Ellipsoid `CAL MAG` & Midpoint Kinematics (`v0.9.0..v0.9.2`, `v0.11.2`)
* **Midpoint Projection:** Placing the survey pole at the `27.75 cm` midpoint of the `55.5 cm` crossbar yields `< 8 mm` ground-tip orbit across `360 deg` pole rotations (`1.800 m` height).
* **9-DOF Canopy Priority & Iron Gatekeeping:** Polling `SEN0696` on isolated `I2C1` (`25-30 Hz`) through portable `matrix_math` + `ahrs_9dof` keeps `HDG_SRC_DUAL_FIX` Tier 1, ranks calibrated rigid-beam `[CMP]` ahead of noisy canopy `SLV FLT` (`v0.11.2`), and falls back cleanly into `[GYR]` + `HDG_FIX`-learned True-North/pitch tares.

### 3.4. Modular LVGL UI, Vector Surveying Compass & Mechanical CAD Toolchain (`v0.14.5`, `CAD v2.2.7`)
* **Zero-Extra-Framebuffer Vector Tile 3 Compass & 4-Subtab Tile 4:** Tile 3 (`ui_tile3_compass.c`) renders a metallic bezel, 12 o'clock green lubber triangle, rotating 5/15/30-deg graduations, 8-point compass rose star, and recessed dark-emerald plumb well directly in LVGL v9 `LV_EVENT_DRAW_MAIN` with zero added PSRAM/DRAM0 framebuffers; Tile 4 eliminates flex-wrap bounce via `GNSS`/`RF`/`SYS`/`LINK` fixed cards (`v0.14.2`).
* **Serviceable Zero-Overlap Enclosure (`CAD v2.2.7`):** Unified hollow rectangular plunger housing on `Back_Chassis_Frame` (`92.43 cm^3`) + horizontal `Plunger_Capture_Clip` (`0.28 cm^3`, `1.55 mm` stroke) keeps all 3 buttons working even with `Top_Cover` removed, verified across `9/9` manifold STLs, `69/69` `0.0000 mm^3` rest & full-stroke checks, and tuned Snapmaker Luban `4.15.0` PETG profiles.

### 3.5. Shared `Field_Instrument_Core v1.2.5`, `FICP v1.0.0` & Dual-Source `rtcm_arbiter` (`v0.11.0..v0.13.0`)
* **Cross-Instrument Abstraction:** Extracted shared hardware/BSP/LVGL/audio/web/BLE logic into `Field_Instrument_Core`, establishing clean 5-repo boundaries (`Field_Instrument_Core`, `Field_Instrument_Reference`, `RTK_Rover`, `RTK-Rover-Mobile`, `RTK_Rover_Private`) and `-Target All` CI (`0` warnings).
* **Unified `CRC24Q` Arbiter (`src/rtcm_arbiter/`):** Both E220 LoRa and BLE `STREAM_RX` cellular NTRIP enter Core 0 `rtcm_arbiter_submit_frame()`, preventing `UM982 COM1` corruption across source handoffs while eliminating BLE vs. Wi-Fi radio memory contention (`v0.12.0..v0.12.1`).

### 3.6. Companion App `RTK-Rover-Mobile v0.5.16`, `F-03` Hardening & Low-Battery Protection (`v0.11.1..v0.14.6`)
* **`F-03` & `G5` Field Safety:** Per-GGA `gga_seq` deduplication prevents `30 Hz` UI ticks from over-counting `2 Hz` epochs; Welford sigma + pole-tilt gating protect survey records; `5 s` debounced `< 3.40 V` `AXP2101` monitoring flushes SD loggers and dirty settings safely before PMIC UVLO.
* **Field-Tuned 6-Tab Android UX:** Separated `PIN` (`QC Survey`) and `WP` (`Waypoint Files & Authoring`), kept the 3-row status header and `SharedNavMapActionBar` visible at all times, standardized `ON`/`OFF` buttons, and cleanly separated NTRIP policy (`Auto-Start: ON/OFF`) from live actions (`Start NTRIP` / `Stop NTRIP`).

---

## 4. The Bad: Architectural Traps & Resolved Defects

* **Summary of `v0.6.x - v0.10.7` Remediations (Preserved):**
  * Boot `M0`/`M1` continuity self-test for silent Mode 1 WOR; `UART0` `printf()`/`ESP_LOG` redirection off E220 to `SerialLogger`; `AXP2101` `0x00 VBUS_GOOD` masking; `I2C1` isolation eliminating `~6/min` `err=0x103` external cable stalls (`test/_053`); `4`-param sphere `CAL MAG` fallback + stationary accel-variance FOC; lock-free PSRAM framebuffer screenshot handshake defeating Core 1 `lvgl_mux` starvation (`test/_056`); PSRAM offload rescuing internal `DRAM0` from `WL_STOPPED 254`.
* **Plan 1 & Plan 2 Remediations (`v0.11.0 - v0.14.6` & `RTK-Rover-Mobile v0.5.x`):**
  * **Canopy `SLV FLT` `> 80-105 deg` Hijack & `I2C0` `QMI8658` Contention (`v0.11.2`):** Slowing `QMI8658` polling from `2 Hz` to `0.4 Hz` when `I2C1` `SEN0696` is healthy reduced `I2C0` contention 5x; prioritizing calibrated `[CMP]` above `HDG_SRC_DUAL_FLT` prevented noisy float glitches from corrupting guidance arrows.
  * **PSRAM Task Stacks & Flash Crash Boundary (`v0.12.1`):** Adding BLE + Wi-Fi mutual exclusion pushed static `DRAM0` headroom tight; moving `RoverCore0` (`8 KB`) and `RoverUI` (`8 KB`) stacks to Octal PSRAM + shrinking the LVGL DMA buffer to `16` rows recovered `+21 KB` internal SRAM, after carefully keeping all SPI-Flash-touching tasks (`loopTask`, `wifi_connect`, `RoverAudio`) in internal SRAM.
  * **Boot Mutex Self-Deadlock in BLE State Reflection (`v0.14.1`):** Calling `settings_lock(20U)` around `settings_get_snapshot(&snap)` inside `capture_current_reflected_state()` self-deadlocked the non-recursive `s_settings_mux` on `setup()` because `settings_get_snapshot()` locks `s_settings_mux` internally. Caught cleanly in post-flash `COM3` boot verification.
  * **C++ `fs::File` Vtable Wipe in `fic_ring_logger_init()` (`v0.14.3` / `Field_Instrument_Core v1.2.5`):** `memset(logger, 0, sizeof(*logger))` zeroed the `fs::File` vtable pointer inside `fic_ring_logger_t` before `file.print()`, crashing and rebooting the Rover on the first `REC ON` tap. Fixed in `Field_Instrument_Core v1.2.5` by preserving/reconstructing the `File` object safely.
  * **`1024 B` `FICP_MAX_PAYLOAD_LEN` Snapshot Disconnect Loop (`v0.14.6` / `v0.5.11`):** Exposing 6 logging booleans + `auto_shutdown_battery_min` grew `STATE_SNAPSHOT_RSP("all")` to `~1,058 B > 1024 B`, triggering `NACK("Snapshot exceeds max frame")` and reconnect loops on connect. Fixed by splitting `FicBleClient.requestSnapshot("all")` into sequential `"settings"` (`~767 B`) and `"runtime"` (`~348 B`) requests merged incrementally in `FicStateStore`.
  * **Android `NotificationManager` Rate-Limit Shedding (`v0.5.14`):** Refreshing the foreground service notification on every `5-18 Hz` telemetry packet caused OS notification rate-limiting drops; fixed with a `1000 ms` throttle (bypassed on connection title change).

---

## 5. The Ugly: Silicon Quirks & Physical Compromises

1. **`E220` `AUX` Two-Regime Early Rise & Mode 3 Baud Order:** `AUX` stays `HIGH` during `<= 200 B` transmissions and rises `100-147 ms` *before* Subpacket 2 completes at `<= 9.6 kbps`; Mode 3 register config must restore `M0/M1=0` *before* switching ESP32 UART back from `9600` to `115200` baud to avoid `0xC1` echo corruption (`v0.8.7`).
2. **E220 `+14 dB` RX LNA Front-End Saturation:** Close indoor bench testing at `30 dBm` (`> -35 dBm` RX) saturates the E220 RX LNA with false CRC drops; run `21 dBm` (`REG1=0x23`) indoors (`< 2 m`) and `30 dBm / 4.8k` (`REG1=0x20`) outdoors.
3. **Prebuilt Arduino-ESP32 `sdkconfig` PSRAM Thresholds (`4096 B` / `RESERVE_INTERNAL = 0`):** Standard allocations `<= 4 KB` default to scarce internal `DRAM0` unless `heap_caps_malloc(..., MALLOC_CAP_SPIRAM)` or scoped `heap_caps_malloc_extmem_enable(64)` -> `(4096)` is used.
4. **UPS-Powered I2C Slaves Holding `SDA` LOW Across Warm Resets:** Always-on `AXP2101` LiPo UPS power keeps internal `I2C0` slaves mid-transaction across ESP32 warm resets; defended permanently by `18`-clock open-drain `SCL` GPIO bus-clear prior to `i2c_new_master_bus()`.
5. **Internal SPI-Flash Erase vs. Task Stacks & `115200` UART FIFO:** On ESP32-S3, tasks whose stack sits in Octal PSRAM fault if they trigger SPI-Flash cache disables (`FFat`/`NVS` erases); keep all Flash-writing tasks (`loopTask`, Wi-Fi) on internal SRAM stacks, minimize `FFat` erases via `non_index_settings_equal()`, and guard `UM982` RX with `rx_stage` `CRC24Q`.
6. **Fixed `1024 B` FICP Frame Ceiling:** Because `FICP_MAX_PAYLOAD_LEN` is bounded at `1024 B` to protect BLE GATT + heap predictability, future firmware telemetry/setting keys must use scoped snapshot categories (`"settings"`, `"runtime"`, etc.) rather than monolithic `"all"` JSON frames.

---

## 6. Quantitative Performance Verification

Field data across dense New England timber (`test/_053`), Stage 1/2 E220 bench suites, `v0.14.6` hardware verification on `COM3`, `RTK-Rover-Mobile v0.5.16` live GATT/NTRIP verification on Samsung Galaxy S23 Ultra (`R5CW20DHYER`), and `CAD v2.2.7` audits:

| Performance Metric | Specification / Target | Measured Result | Source / Status |
| :--- | :--- | :--- | :--- |
| **Extended Woods Survey (`test/_053`, 2h 40m)** | Continuous canopy RTK | **`92.8% RTK_FIX` (`96.9% Fix+Float`), `2.7 cm` med `h_acc`, `15/15` pins `RTK_FIX`** | Field Proven (`9,109` epochs, `7,481 ft` walked) |
| **RTK Fix Reliability (Open Sky)** | `> 95.0%` | **`100.0%` (`359/359` epochs)** | Field Proven |
| **Boundary Ground Truth Closure** | `< 3.0 in` / `100 ft` | **`1.9 in` (`4.8 cm`) misclosure (`0.78 mm` COGO parity across `37` corners)** | Field & COGO Proven |
| **Dual-Antenna Baseline & Heading** | `55.5 cm +/- 2.0 cm`, `< 0.4 deg` | **`55.4 cm` (`sigma = 1.82 cm`), `~0.2 deg` (`HDG FIX`), `< 8 mm` pole-spin orbit** | Field Proven |
| **Arch 2B LoRa RF Link (`4.8k/30dBm`)** | `> 98.0%` RTCM / Uplink | **`98.94%` (`14,772` verified RTCM3 frames), `100.0%` uplink PDR (`-75 dBm` med)** | Field & `stage2_bench_verify` (`7/7`) Proven |
| **Firmware Binary & Static SRAM (`v0.14.6`)** | `0` warn, `DRAM0 <= 25%` | **`2,048,058 B` (`65%`) flash, `72,916 B` (`22%`) `DRAM0`, `0` warnings** | Verified on `COM3` (`v0.14.6`) |
| **Android Companion (`v0.5.16`)** | `0` warn, clean BLE + NTRIP | **`26/26` JVM tests, `65/65` buttons, live GATT + NTRIP `STREAM_RX`** | Verified on `R5CW20DHYER` (`v0.5.16`) |
| **Automated Host Suites & Security** | Zero regressions / secrets | **`test_rover_core_math` (`13/13`), `Field_Instrument_Core` CI, `check_secrets` CLEAN** | Host CI Verified |
| **Mechanical CAD (`v2.2.7`)** | Support-free, `0` clashes | **`9/9` manifold STLs, `69/69` `0.0000 mm^3` rest & full-stroke checks** | CadQuery + OpenSCAD Verified |
| **Combined Outdoor Field Walk (`v0.14.6` + `v0.5.16`)** | End-to-end canopy + NTRIP + BLE | **Pending outdoor field test (closes `G1`/`G5` + Plan 2 archival at `v0.15.0`)** | Scheduled Next Field Outing |

---

## 7. Conclusion & Next Horizon

With **Plan 0 and Plan 1 archived** and **Plan 2 (`RTK_Rover v0.14.6` + `Field_Instrument_Core v1.2.5` + `RTK-Rover-Mobile v0.5.16` + `CAD v2.2.7`) verified on the bench**, the full rover-to-mobile hardware, RF, BLE 5.0, NTRIP, and enclosure stack is consistent and ready for outdoor qualification.

Immediate next steps:
1. **Outdoor Field Trial & `v0.15.0` Minor Release Close-Out:** Validate `v0.14.6` + `v0.5.16` outdoors (`SLV FIX`, cellular NTRIP `Auto-Start` failover, `F-03` survey logging, `A: DEED`/`A: HERE` stakeout, and `G1`/`G5` telemetry), record quantitative field numbers into `v4.1` / `v0.15.0`, sync `project_overview.md` + `user_manual.md`, and archive `plan_2_rover_enhancements_and_android_companion.md`.
2. **Android Companion Feature Growth:** Implement Persistent Multi-MBTiles Library & Semi-Transparent Terrain/Topo Overlay in `RTK-Rover-Mobile`.
