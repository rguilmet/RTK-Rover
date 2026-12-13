# Plan 4: Field_Instrument_Core v1.3.1 Generalized Observability, FICLOG L1 & Remote Control (`v0.15.0`)

> [!NOTE]
> **Status:** COMPLETE (`v0.15.0`, Verified on `COM3` & `ci_compile_all.ps1 -Target All` December 13, 2026)  
> **Document Version:** `1.3.0`  
> **Target Release:** `RTK_Rover v0.15.0` (`Field_Instrument_Core >= v1.3.1`)  
> **Pilot Reference:** `Differential_Pressure_Meter v0.2.1` (`COM5` verified)  
> **Core Specification:** [`../../libraries/Field_Instrument_Core/docs/fic_observability_remote_control.md`](../../libraries/Field_Instrument_Core/docs/fic_observability_remote_control.md) (**Spec `v1.1`**)  
> **Related Plans:** [`plan_2_rover_enhancements_and_android_companion.md`](plan_2_rover_enhancements_and_android_companion.md) | [`plan_3_android_offline_phone_gps_mode.md`](plan_3_android_offline_phone_gps_mode.md)

---

## 1. Executive Summary, Reference Pilot & Pre-Flight Reading List

### 1.1 Architectural Objective
Adopt `Field_Instrument_Core` (`>= v1.3.1`) generalized observability (`FICLOG L1`), three-layer Birth & Life forensics (`fic_device_life`), transport-agnostic CLI/HTTP command routing (`fic_cmd_router`), virtual UI action/touch simulation (`fic_ui_sim`), and periodic KPI summaries (`fic_stat_agg`) in `RTK_Rover` (`v0.14.15 -> v0.15.0`), aligning cleanly with the verified `Differential_Pressure_Meter v0.2.1` reference pilot ahead of migrating `Magnetic_Field_Scanner`.

**Core Purpose:** Establish one uniform observability, structured telemetry, and remote UI/CLI automation layer across the instrument family to strengthen **automated regression testing, AI-assisted engineering collaboration and diagnostics, and automated/manual bench and field troubleshooting**.

### 1.2 Mandatory Pre-Flight Reading List (Workspace Relative Paths)
1. **Rules & Continuity:** `AGENTS.md` / `RTK_Rover/GEMINI.md`, `RTK_Rover/.agents/session_handoff.md`, `RTK_Rover/.agents/hyper-context-anchor.md`
2. **Core Specification:** `libraries/Field_Instrument_Core/docs/fic_observability_remote_control.md` (`v1.1` & Section 7 Adoption Checklist)
3. **Verified Reference Pilot (`Differential_Pressure_Meter v0.2.1`):**
   * `Differential_Pressure_Meter/Differential_Pressure_Meter.ino`
   * `Differential_Pressure_Meter/src/settings_manager/settings_manager.cpp`
   * `Differential_Pressure_Meter/src/ui/ui_status_bar.cpp`
   * `Differential_Pressure_Meter/src/ui/dpm_ui_core.cpp`
4. **RTK_Rover Baseline Targets (`v0.14.15`):**
   * `RTK_Rover/RTK_Rover.ino` and `RTK_Rover/user_config.h`
   * `RTK_Rover/src/storage/serial_logger.{h,cpp}`
   * `RTK_Rover/src/settings_manager/settings_manager.{h,cpp}`
   * `RTK_Rover/src/lvgl_port/{lvgl_port.h,ui_header_nav.c}`
   * `RTK_Rover/src/ble_bridge/ble_bridge.cpp`

---

## 2. Phased Implementation Roadmap

### 2.0 Orchestrator Model & Effort Checkpoint Protocol
* **Starting Tier:** Start **Phase 4.1** on **`Orchestrator Neon (High)`** (`gemini-4-neon` planner + `gemini-4-hydrogen` executor).
* **Phase-Transition Switch Checkpoints:** At any phase boundary where the recommended `Model / Effort:` changes (specifically at the end of **Phase 4.3** before beginning **Phase 4.4**), **stop calling tools**, output a prominent `[MODEL / EFFORT CHECKPOINT]` banner in chat recommending `Orchestrator Neon (Medium)` (or `claude-sonnet-5-5` for scoped Phases 4.4-4.5), and wait for the user's reply so the UI model/effort selector can be switched between turns.
* **2-Strike Escalation Rule:** If an escalation condition triggers during a `Medium` or `claude-sonnet-5-5` phase (e.g., `DRAM0 >= 23%` PSRAM refactor complications, two consecutive build/verification failures, or a cross-task mutex/heap fault), halt execution, output a reverse `[MODEL / EFFORT CHECKPOINT]` banner recommending `Orchestrator Neon (High)` -- or **`Orchestrator Carbon`** / **`Orchestrator Opus`** if `Orchestrator Neon (High)` fails twice on a memory/macro/RTOS/hardware fault -- and wait for user confirmation before retrying.

### Phase 4.1 -- Early-Boot Identity, Zero-Stack `fic_log_ctrl` Migration & UTC Alignment
**Model / Effort:** `Orchestrator Neon (High)` (`gemini-4-neon`) | **Escalate (2-strike):** `Orchestrator Carbon` or `Orchestrator Opus` (early-boot stage-1 sequencing, PSRAM ring consolidation, zero-stack `va_list` safety, 4-path UTC alignment)  
**Primary Targets:** `RTK_Rover.ino`, `src/storage/serial_logger.{h,cpp}`, `src/um982_driver/um982_driver.cpp`, `src/ble_bridge/ble_bridge.cpp`

1. **Early-Boot Stage 1 (`setup()` line 1):**
   * Call `fic_device_life_init("RTK", ...)`, `fic_device_life_set_defer_nvs(true)` (protecting live audio/LVGL loops from NVS Flash stalls), `fic_log_ctrl_early_init()`, and `fic_device_life_emit_boot_records()` at the very start of `setup()`.
2. **Replace `fic_core_log` with Zero-Stack `fic_log_ctrl` (`src/storage/serial_logger.{h,cpp}`):**
   * **Consolidation Rule:** `serial_logger.cpp` currently owns a `32 KB` `fic_core_log` PSRAM ring (`/serial/serial-log*.txt`). Replace `fic_core_log` with `fic_log_ctrl` rather than running both concurrently (eliminating duplicate `32 KB` PSRAM rings and duplicate SD files).
   * Wire `serial_logger_start()` / `serial_logger_stop()` / `serial_logger_is_active()` cleanly to `fic_log_ctrl_activate_sd("/logs")` (active strictly when MicroSD is mounted; zero continuous `FFat` writes, supplying `sd_free_mb_cb`), preserving Tile 5's `SERIAL` toggle and BLE `STATE_SNAPSHOT` reflection.
   * **Zero-Stack `printf` Forwarding:** Forward `rover_printf()` `va_list` directly to `fic_log_ctrl_vwrite_raw(fmt, args)` -- never allocate `256-512 B` local stack buffers inside logging wrappers so compact ESP-IDF callbacks (`arduino_events` `4,096 B`, `sys_evt` `~2.3 KB`) stay stack-safe.
   * Map `FIC_CAT_APP0..APP5` categories cleanly via `fic_log_ctrl_set_cat_name()`: `APP0="GNSS"`, `APP1="E220"`, `APP2="NTRIP"`, `APP3="RTK"`, `APP4="SURVEY"`, `APP5="BLE"`.
   * Preserve Class-3 instrument data loggers (`nmea_logger`, `rtcm_logger`, `route_logger`, `/survey_logged_pins.csv`) untouched.
3. **Canonical UTC Alignment Across All 4 Clock Sync Paths:**
   * Keep `PCF85063` hardware RTC, POSIX clock, and telemetry logs strictly in UTC; call `fic_log_ctrl_set_tz(current_settings.minutesOffsetToUTC, current_settings.timezone_label)` on load/change.
   * Call `fic_log_ctrl_note_clock_sync(src)` + `fic_device_life_note_utc_valid()` across all four sync sources:
     1. `"RTC"` at boot (`PCF85063` valid UTC load)
     2. `"GNSS"` on first `UM982` UTC time lock
     3. `"BLE"` on FICP `0x08` (`MSG_SYS_RTC_SET` in `ble_bridge.cpp`)
     4. `"NTP"` on Wi-Fi portal NTP sync
   * Call `fic_log_ctrl_flush()` and `fic_log_ctrl_tick()` on Priority-1 `loop()`.

---

### Phase 4.2 -- Birth & Life Forensics, `settings.json` Remote Keys & Portal Guardrails
**Model / Effort:** `Orchestrator Neon (High)` (`gemini-4-neon`) | **Escalate (2-strike):** `Orchestrator Carbon` or `Orchestrator Opus` (lifecycle instrumentation, portal remote-cmd callbacks, BLE `1024 B` secrecy/ceiling guardrail)  
**Primary Targets:** `RTK_Rover.ino`, `src/settings_manager/settings_manager.{h,cpp}`, `src/rover_sensors/rover_sensors.cpp`, `src/storage/route_logger.cpp`

1. **Lifecycle & Forensic Instrumentation (`fic_device_life`):**
   * `fic_device_life_note_phase("RUN")` at the end of `setup()`, plus transient phase tags `"WIFI"`, `"SHOT"`, and `"SURVEY"`.
   * `fic_device_life_note_tile(rover_get_active_tile_index())` on tile transitions and `fic_device_life_tick_runtime()` once per `1 s`.
   * `fic_device_life_note_i2c_mask()` after probing both `I2C0` and `I2C1` (recording external `SEN0696` presence across boots once `MMC5983MA` fallback is retired in Phase 4.4).
   * `fic_device_life_note_calibration()` on Tile 3 / FICP `0x89` `CAL MAG` and `TARE LEVEL` completion.
   * `fic_device_life_note_shot()` on screenshot completion and `fic_device_life_note_rec()` on `REC` / survey monument logging.
2. **Settings Schema & `FicWebPortalCfg_t` Remote Control Wiring:**
   * Add `remote_cmd_enabled` (`bool`, default `false`) and `remote_cmd_token` (`char[64]`, default `""`) to `SystemSettings` and `/settings.json`.
   * Wire `is_remote_cmd_enabled_cb`, `get_remote_cmd_token_cb`, and `on_remote_cmd_rx_cb` in `FicWebPortalCfg_t` (preserving existing BLE FICP v1.0 <-> Wi-Fi Portal mutual exclusion and using `fic_web_portal_diag_register()` for `GET /api/health` + `POST /api/cmd`).
   * **CRITICAL FICP & Security Guardrail:** Do **NOT** expose `remote_cmd_token` inside BLE `MSG_STATE_SNAPSHOT_RSP` or plaintext logs -- both to protect credential secrecy and to stay safely inside the `1024 B` `FICP_MAX_PAYLOAD_LEN` ceiling.

---

### Phase 4.3 -- On-Screen `REM` Armed Indicator, Command Router & Virtual UI Control
**Model / Effort:** `Orchestrator Neon (High)` (`gemini-4-neon`) | **Escalate (2-strike):** `Orchestrator Carbon` or `Orchestrator Opus` (LVGL 9 `LV_USE_FLOAT = 0` UI overlay, `#define Serial SerialLogger` macro safety, `fic_cmd_router` + `fic_ui_sim` integration)  
**Primary Targets:** `src/lvgl_port/{lvgl_port.h,ui_header_nav.c}`, `RTK_Rover.ino`, new/local command hook wrappers

1. **On-Screen `REM` Armed Indicator (`src/lvgl_port/ui_header_nav.c`):**
   * Under LVGL 9 (`lv_layer_top()`, honoring `LV_USE_FLOAT = 0`), create the magenta (`#E040FB`) **`REM` header pill** (flashing on `on_remote_cmd_rx_cb`) and a **`2 px` magenta perimeter frame** rendered strictly when `fic_web_portal_is_remote_cmd_armed()` returns `true`.
2. **Command Router (`fic_cmd_router`) & `#define Serial SerialLogger` Macro Safety:**
   * Initialize `fic_cmd_init(&hooks)` and register Flash-resident `RTK_Rover` CLI extensions via `fic_cmd_register_ext()` (query/control telemetry, fix, E220 rate/RSSI, `rtcm_arbiter` mode, tile/nav helpers, leaving BLE RPCs intact).
   * **CRITICAL MACRO GUARDRAIL:** `src/storage/serial_logger.h` defines `#define Serial SerialLogger` when `RTK_ROVER_NO_SERIAL_REDIRECT` is unset, so writing `fic_cmd_poll_serial(&::Serial)` where `serial_logger.h` is active fails preprocessing (`&::SerialLogger`). Either poll **`fic_cmd_poll_serial(&SerialLogger)`** (since `SerialLoggerClass` inherits `Stream` and delegates `available()`/`read()`/`peek()` to `::Serial`) OR call `fic_cmd_poll_serial(&::Serial)` inside a helper translation unit with `#define RTK_ROVER_NO_SERIAL_REDIRECT`.
   * Note that `RTK_Rover` currently has **no** conflicting USB-CDC `Serial.read()` parser (`Serial0` loops serve `E220` `UART0` only).
3. **Virtual UI Control (`fic_ui_sim`):**
   * Register logical UI actions via `fic_ui_sim_register_actions()` (tile switching, Tile 0 `[GUIDANCE]`/`[MAP VIEW]`, `A:DEED`/`A:HERE`, `REC`, `CAL MAG`, `TARE`, `WIFI`, `BLE`).
   * Verify `fic_lvgl_port.c`'s built-in `fic_ui_sim_poll_touch()` handles `UI LIST`, `UI TILE`, `UI ACT`, `UI TAP`, and `UI SWIPE` cleanly under `rover_lvgl_lock()`.

> [!IMPORTANT]
> **`[MODEL / EFFORT CHECKPOINT -- High -> Medium / Sonnet]`**  
> Upon completing Phase 4.3, **stop calling tools** and print the following banner in chat, waiting for the user's reply before starting Phase 4.4:
> ```text
> ================================================================
> [MODEL / EFFORT CHECKPOINT] Phase 4.3 complete.
> Recommended setting for Phases 4.4-4.5:
>   Orchestrator Neon (Medium) (or claude-sonnet-5-5)
> Switch the model/effort picker now if desired, then reply "proceed".
> ================================================================
> ```

---

### Phase 4.4 -- Legacy Compatibility Pruning & Resource Reclaim Gates
**Model / Effort:** `Orchestrator Neon (Medium)` (or `claude-sonnet-5-5`) | **Escalate (2-strike):** `Orchestrator Neon (High)` -> `Orchestrator Carbon` / `Orchestrator Opus` *(pause with a reverse `[MODEL / EFFORT CHECKPOINT]` banner if the `DRAM0 >= 23%` PSRAM relocation or pruning hits unexpected build/runtime regressions)*  
**Primary Targets:** `src/rover_sensors/rover_sensors.cpp`, `src/rover_api.h`, `src/lvgl_port/ui_tile3_compass.c`, `src/settings_manager/settings_manager.cpp`, `src/waypoint_manager/waypoint_csv_store.cpp`, `src/lvgl_port/ui_tile0_map.c`

Trim superseded backward-compatibility layers at this minor boundary while explicitly retaining high-value field compatibility and protecting `DRAM0`/stack margins:

1. **Confirmed Legacy Pruning (`v0.15.0`):**
   * **Replace `fic_core_log` (`serial_logger.cpp`):** Remove completely in Phase 4.1 in favor of unified `fic_log_ctrl` (eliminating duplicate `32 KB` PSRAM rings and split `/serial/` vs `/logs/` paths).
   * **Retire `MMC5983MA` Fallback from `RTK_Rover`:** Remove Tier-B `MMC5983MA` probe/calibration/compass branches from `RTK_Rover` (`rover_sensors.cpp`, `rover_api.h`, `ui_tile3_compass.c`, `user_config.h`/docs), as `DFRobot SEN0696` on `I2C1` (with `I2C0` bench fallback) is locked permanent hardware. **Keep `fic_mmc5983ma` untouched inside `Field_Instrument_Core`** for future/sibling instruments.
   * **Retire `settings.json` Schema v1 -> v2 Migration (`settings_manager.cpp`):** Remove v1 key-upgrade branches now that all field SD/FFat configs run Schema v2 (`v0.10.0+`).
2. **Explicitly Retained (High Convenience, ~0 B RAM Cost):** Keep `19`-col vs `20`-col waypoint CSV parsing (`waypoint_csv_store.cpp`), `SEN0696` `I2C0` bench fallback, and `83/89 B` `0x81` BLE telemetry decoding.
3. **Hard Resource Decision Gates (Based on `v0.14.15` ELF Symbol Audit):**
   * **Static `DRAM0 >= 23%` (`> 75 KB`) Trigger:** Run `xtensa-esp32s3-elf-size -A` / `nm` and relocate top non-DMA `.bss` buffers to Octal PSRAM -- specifically `s_stem_cache` (`2,432 B` in `waypoint_csv_store.cpp`) and `s_bnd_pts` (`1,040 B` in `ui_tile0_map.c`) to reclaim **`+3,472 B` (`~1.1%` `DRAM0`)**.
   * **Task Stack `< 1,024 B` Free Margin Trigger (`fic_debug_cli.py STACK`):** Move any large local stack arrays into PSRAM or static scratch.

---

### Phase 4.5 -- `60 s` Aggregated KPIs, Build/`DRAM0` Gate, Live Verification & `v0.15.0` Release
**Model / Effort:** `Orchestrator Neon (Medium)` (or `claude-sonnet-5-5`) | **Escalate (2-strike):** `Orchestrator Neon (High)` -> `Orchestrator Carbon` / `Orchestrator Opus` *(pause with a reverse `[MODEL / EFFORT CHECKPOINT]` banner if any live `COM3` gate fails twice or exposes a mutex/heap/stack fault)*  
**Primary Targets:** `RTK_Rover` build, `user_config.h` (`v0.15.0`), Minor Docs Sync, `COM3` + `fic_debug_cli.py`

1. **`60 s` Aggregated KPIs (`FIC_LOG_AGG`):**
   * Emit a `60 s` `FicStatAgg_t` `FIC_LOG_AGG` record summarizing `win_s`, `dram` (`free`/`min`), `i2c0_err`, `i2c1_err`, and GNSS/RTCM summary stats (`rtcm_age`, `fix`, `sv`).
2. **Build, Symbol & `DRAM0` Headroom Gate:**
   * Compile cleanly with `--warnings default`:
     ```powershell
     & "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn esp32:esp32:esp32s3:UploadSpeed=921600,USBMode=hwcdc,CDCOnBoot=cdc,PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB RTK_Rover --warnings default
     ```
   * Because `v0.14.15` already sits at `72,988 B` (`22%`), run `xtensa-esp32s3-elf-size -A` (applying Phase 4.4 PSRAM reclaim if `>= 23%` / `> 75 KB`), verify static `DRAM0 <= 25%` (`< 80 KB`), run `python RTK_Rover/scripts/test_rover_core_math.py`, run `ci_compile_all.ps1 -Target All`, verify zero `< 1,024 B` stack high-water marks, and inspect live `[MEM] Post-Setup Heap` with both BLE ON and Wi-Fi Portal ON.
3. **Live Hardware Acceptance Gates (`COM3` + `fic_debug_cli.py`):**
   * **Gate F1 (Early-Boot, UTC & SD Isolation):** Capture cold boot -> verify Stage-1 `BOOT+...` records -> retroactive `BOOT_SYNC` -> `/logs/session_*.log` + permanent `/logs/lifecycle.log` on MicroSD with zero continuous `FFat` writes and continuous `1 Hz` `QMI8658C` (`I2C0:0`) health.
   * **Gate F2 (Serial `fic_debug_cli.py` + `UI` Sim):** Verify `VER`, `HEALTH`, `LIFE`, `STACK`, `LOGDUMP`, `UI LIST`, `UI TILE`, `UI ACT`, `UI TAP`, `UI SWIPE`, and lock-free `SHOT` (`460,854 B`).
   * **Gate F3 (Wi-Fi Portal HTTP Diagnostics & `REM` Frame):** With `remote_cmd_enabled=false`, confirm `GET /api/health` works while `POST /api/cmd` returns `403` and no `REM` frame draws; arm `remote_cmd_enabled=true` + token, confirm `401` on bad token, `200` on valid `X-FIC-Token`, visible `2 px` magenta frame, and `REM` pill flash.
   * **Gate F4 (BLE FICP v1.0 Coexistence):** Verify paired `RTK-Rover-Mobile v0.5.23` BLE telemetry/NTRIP and `BLE <-> Wi-Fi` toggle cleanly.
4. **Tiered Minor Release Sync (`v0.15.0`) & Plan Closure:**
   * Update `CHANGELOG.md`, `README.md`, `docs/project_overview.md`, `docs/user_manual.md`, `docs/critical_design_review.md` (if needed), archive completed Plans 2, 3, and 4 as appropriate at milestone sign-off, refresh `.agents/session_handoff.md`, run `python RTK_Rover/scripts/check_secrets.py` (`[PASS] 100% CLEAN`), and push `v0.15.0` to `origin/master`.

### Verification Results (`v0.15.0`, December 13, 2026)
* **`test_rover_core_math.py v1.7.5`:** `13/13 OK` (`src/` file line/byte/ASCII hygiene + C++17 syntax check passed).
* **Build (`--warnings default`):** `0` compiler warnings, Flash `2,084,970 B (66%)`, static `DRAM0` `73,972 B (22%)` (well under `<= 25%` / `80 KB` gate; PSRAM reclaim gate not triggered).
* **`ci_compile_all.ps1 -Target All`:** `[PASS] CI verification complete (All)` across `CoreSmoke_35B` (`54%`/`17%`), `RTK_Rover` (`66%`/`22%`), `Magnetic_Field_Scanner` (`52%`/`17%`), and `Differential_Pressure_Meter` (`56%`/`16%`).
* **Live `COM3` (`fic_debug_cli.py v1.0.0`):** `health` exit `0` (`dram_free=64,320 B`, `dram_largest=31,732 B`, `i2c0_err=0`, `i2c1_err=0`, `tasks: loop=2676 lvgl=4168 core0=3732 ui=4108 audio=2272`), `LIFE` (`dev=B81F3FD63250`, `i2c_mask=0x7F`), `LOGDUMP`, `UI LIST`, `UI TILE 3` <-> `UI TILE 0`, `UI ACT MODE`, `UI TAP`/`UI SWIPE`, `SHOT` (`460,854 B`), `STATUS`, `LS`, `E220`, `RTCM`, `BLE ON`, and Gate F3 Wi-Fi (`GET /api/health` HTTP `200`, `POST /api/cmd` HTTP `403` when `remote_cmd_enabled=false`). (`LOGCFG sd on` verified the `FIC_SD_MIN_FREE_MB = 64 MB` pause guard when the bench SD volume reported `Total=9 MB / Used=0 MB`.)

---

## 3. RTK_Rover-Specific Engineering Risks & Guardrails

| Risk / Hazard | Impact if Unhandled | Plan 4 Guardrail |
| :--- | :--- | :--- |
| **`#define Serial SerialLogger` Macro** | Compile error or wrong `Stream` reference on `fic_cmd_poll_serial(&::Serial)` | Pass `&SerialLogger` or isolate inside `#define RTK_ROVER_NO_SERIAL_REDIRECT`. |
| **Dual `32 KB` PSRAM Rings** | Running `fic_core_log` alongside `fic_log_ctrl` wastes PSRAM and writes split `/serial/` + `/logs/` files | Replace `fic_core_log` cleanly with `fic_log_ctrl` and wire Tile 5 `SERIAL` toggle to `fic_log_ctrl_activate_sd()`. |
| **`remote_cmd_token` in BLE Snapshot** | Leaks HTTP token over BLE and overflows `1024 B` `FICP_MAX_PAYLOAD_LEN` | Keep `remote_cmd_token` strictly in `/settings.json` + portal callbacks; omit from BLE `MSG_STATE_SNAPSHOT_RSP`. |
| **Static `DRAM0` Headroom (`22%` -> `~23%`)** | Approaching `25%` (`80 KB`) gate risks `ESP_ERR_NO_MEM` under Wi-Fi/BLE | Audit with `xtensa-esp32s3-elf-size -A`; if `>= 23%` (`> 75 KB`), move `s_stem_cache` (`2.4 KB`) + `s_bnd_pts` (`1.0 KB`) to PSRAM (`+3.47 KB`); keep `FicLogScratch_t` in PSRAM. |
| **Superseded Compatibility Debt** | Unneeded `MMC5983MA` Rover branches & Schema v1 upgrades add probe/maintenance noise | Retire `MMC5983MA` from `RTK_Rover` (keeping `fic_mmc5983ma` in Core) and drop Schema v1 migration in Phase 4.4. |
| **Caller Stack Overflow in `rover_printf`** | `4 KB` ESP-IDF event stacks (`arduino_events`/`sys_evt`) panic on `512 B` local buffers | Forward `va_list` directly to zero-stack `fic_log_ctrl_vwrite_raw(fmt, args)` (`Field_Instrument_Core >= v1.3.1`). |
| **Missed Sync Path for `BOOT_SYNC`** | Retroactive UTC anchor missed when time arrives over `BLE 0x08` or `GNSS` instead of `NTP` | Invoke `fic_log_ctrl_note_clock_sync()` + `fic_device_life_note_utc_valid()` on all 4 paths: `"RTC"`, `"GNSS"`, `"BLE"`, `"NTP"`. |
