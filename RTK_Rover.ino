#include <Arduino.h>
#include <math.h>
#include <SD_MMC.h>
#include <SD.h>
#include <FFat.h>
#include <SPI.h>
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <time.h>
#if defined(CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM)
#include <freertos/idf_additions.h>
#endif

#include "user_config.h"
#include <Field_Instrument_Core.h>
#include <ble/fic_ble_enable.h>
#include <boards/waveshare_s3_35b.h>
#include "src/rover_api.h"
#include "src/settings_manager/settings_manager.h"
#include "src/nav_engine/nav_engine.h"
#include "src/waypoint_manager/waypoint_manager.h"
#include "src/e220_driver/e220_driver.h"
#include "src/um982_driver/um982_driver.h"
#include "src/lvgl_port/lvgl_port.h"
#include "src/storage/route_logger.h"
#include "src/storage/nmea_logger.h"
#include "src/storage/rtcm_logger.h"
#include "src/storage/serial_logger.h"
#include "src/rover_audio/rover_audio.h"
#include "src/rover_power/rover_power.h"
#include "src/rover_sensors/rover_sensors.h"
#include "src/ble_bridge/ble_bridge.h"

FIC_DEFINE_OTA_TAG(ROVER_APP_ID, "ws35b", ROVER_FW_SEMVER);
#include "src/rtcm_arbiter/rtcm_arbiter.h"
#include "src/diag/rover_diag.h"

extern SemaphoreHandle_t fs_mux;
extern "C" void update_wifi_ip_label(const char *ip);

static esp_io_expander_handle_t s_io_expander = NULL;
static FicBoardProfile_t        s_board_cfg   = fic_board_waveshare_s3_35b();
bool sd_card_mounted = false;
bool sd_card_use_spi = false;
uint32_t sd_card_total_mb = 0U;
uint32_t sd_card_free_mb  = 0U;

static QueueHandle_t roverStateQueue = NULL;
SET_LOOP_TASK_STACK_SIZE(10 * 1024);
static TaskHandle_t  s_core0_task_h  = NULL;
static TaskHandle_t  s_ui_task_h     = NULL;
static volatile uint32_t s_remote_cmd_rx_ms = 0U;

extern "C" void rover_note_remote_cmd_rx(void)
{
    s_remote_cmd_rx_ms = millis();
}

extern "C" uint32_t rover_get_last_remote_cmd_rx_ms(void)
{
    return s_remote_cmd_rx_ms;
}

// =========================================================================
// Backlight PWM Control (GPIO 6 on ESP32-S3-Touch-LCD-3.5B)
// =========================================================================
extern "C" void set_backlight_pwm(uint8_t brightness_pct)
{
    if (brightness_pct > 100) brightness_pct = 100;
    uint8_t duty = (uint8_t)((brightness_pct * 255) / 100);
    ledcWrite(ROVER_PIN_BK_LIGHT, duty);
}

extern "C" void init_backlight_pwm(void)
{
    ledcAttach(ROVER_PIN_BK_LIGHT, 5000, 8);
    set_backlight_pwm(current_settings.brightness);
}

extern "C" void set_rover_brightness(uint8_t brightness_pct)
{
    if (brightness_pct > 100) brightness_pct = 100;
    current_settings.brightness = brightness_pct;
    set_backlight_pwm(brightness_pct);
}

static bool rover_touch_log_enabled_cb(void)
{
    return current_settings.enable_touch_logging;
}

static int16_t rover_rtc_utc_offset_cb(void)
{
    return current_settings.minutesOffsetToUTC;
}

static bool rover_rtc_allow_sys_sync_cb(void)
{
    return !gps_time_sync.time_synced;
}

static void rover_portal_on_set_time_cb(uint16_t y, uint8_t mo, uint8_t d,
                                        uint8_t h, uint8_t mi, uint8_t s)
{
    fic_rtc_set_time(y, mo, d, h, mi, s);
    fic_log_ctrl_note_clock_sync("NTP");
    fic_device_life_note_utc_valid((uint32_t)time(NULL));
}

static bool rover_get_wifi_creds_cb(char *ssid_out, size_t ssid_sz, char *pass_out, size_t pass_sz)
{
    SystemSettings snap;
    settings_get_snapshot(&snap);
    strncpy(ssid_out, snap.wifi_ssid, ssid_sz - 1U);
    ssid_out[ssid_sz - 1U] = '\0';
    strncpy(pass_out, snap.wifi_password, pass_sz - 1U);
    pass_out[pass_sz - 1U] = '\0';
    return true;
}

static bool rover_get_ap_creds_cb(char *ssid_out, size_t ssid_sz, char *pass_out, size_t pass_sz)
{
    SystemSettings snap;
    settings_get_snapshot(&snap);
    const char *ssid = (snap.ap_ssid[0] != '\0') ? snap.ap_ssid : "RTK_Rover_AP";
    snprintf(ssid_out, ssid_sz, "%s", ssid);
    if (strlen(snap.ap_password) >= 8U) {
        snprintf(pass_out, pass_sz, "%s", snap.ap_password);
    } else {
        uint64_t mac = ESP.getEfuseMac();
        snprintf(pass_out, pass_sz, "RTK-%02X%02X%02X",
                 (unsigned)((mac >> 24) & 0xFFU),
                 (unsigned)((mac >> 32) & 0xFFU),
                 (unsigned)((mac >> 40) & 0xFFU));
        Serial.println("[WIFI] SoftAP using per-unit MAC WPA2 passphrase (set ap_password in /settings.json to customize).");
    }
    return true;
}

extern "C" void rover_on_storage_file_updated(const char *filename, const char *fs_key)
{
    (void)fs_key;
    if (!filename) return;
    String fn(filename);
    if (fn.endsWith(".csv") || fn.endsWith(".CSV")) {
        waypoint_scan_files();
        if (fn.endsWith("waypoints.csv")) {
            waypoint_load_csv(current_settings.active_waypoint_file);
        }
        if (fic_lvgl_lock(100)) {
            refresh_waypoint_table_ui();
            fic_lvgl_unlock();
        }
        Serial.printf("[STORAGE] Refreshed waypoint list after CSV upload (%s)\n", filename);
    } else if (fn.endsWith("settings.json")) {
        load_settings();
        fic_axp2101_set_charge_current_ma(current_settings.axp_charge_ma, NULL);
        Serial.println("[STORAGE] Reloaded settings.json after upload!");
    }
}

static void rover_filename_ts_cb(char *buf, size_t max_len)
{
    fic_rtc_get_formatted_timestamp(buf, max_len, true);
}

static uint64_t rover_screenshot_free_kb_cb(fs::FS *fs)
{
    if (sd_card_mounted && ((sd_card_use_spi && fs == &SD) || (!sd_card_use_spi && fs == &SD_MMC))) {
        uint64_t free_b = 0ULL;
        if (rover_sd_get_space_bytes(nullptr, &free_b)) {
            sd_card_free_mb = (uint32_t)(free_b / (1024ULL * 1024ULL));
            return free_b / 1024ULL;
        }
    }
    if (fs == &FFat) {
        return FFat.freeBytes() / 1024ULL;
    }
    return 0ULL;
}

extern "C" bool rover_take_screenshot_to(char *out_path, size_t out_path_sz)
{
    fic_device_life_note_phase("SHOT");
    char local_path[96] = {0};
    char *path_dst  = (out_path && out_path_sz > 0U) ? out_path : local_path;
    size_t path_cap = (out_path && out_path_sz > 0U) ? out_path_sz : sizeof(local_path);

    FicScreenshotCfg_t scfg = {};
    fs::FS *sd_fs      = sd_card_mounted ? (sd_card_use_spi ? (fs::FS *)&SD : (fs::FS *)&SD_MMC) : nullptr;
    scfg.primary_fs    = sd_fs ? sd_fs : (fs::FS *)&FFat;
    scfg.primary_name  = sd_fs ? "SD" : "FFat";
    scfg.fallback_fs   = sd_fs ? (fs::FS *)&FFat : nullptr;
    scfg.fallback_name = sd_fs ? "FFat" : nullptr;
    scfg.fs_mux        = fs_mux;
    scfg.dir_path      = "/screenshots";
    scfg.width         = ROVER_LCD_H_RES;
    scfg.height        = ROVER_LCD_V_RES;
    scfg.timestamp_cb  = rover_filename_ts_cb;
    scfg.free_kb_cb    = rover_screenshot_free_kb_cb;
    scfg.log_cb        = rover_printf;
    const uint32_t t0  = millis();
    bool ok            = fic_screenshot_save_bmp(&scfg, path_dst, path_cap);
    const uint32_t dt  = millis() - t0;
    if (ok) {
        fic_device_life_note_shot();
        FIC_LOG_EVT(FIC_CAT_DISP, "shot=OK;path=%s;ms=%lu", path_dst, (unsigned long)dt);
    } else {
        FIC_LOG_FLT(FIC_LVL_WARN, FIC_CAT_DISP, "shot=FAIL");
    }
    fic_device_life_note_phase((fic_web_portal_is_active() || fic_web_portal_is_starting())
                                   ? "WIFI"
                                   : (waypoint_is_survey_in_progress() ? "SURVEY" : "RUN"));
    return ok;
}

static bool rover_take_screenshot(void)
{
    return rover_take_screenshot_to(NULL, 0);
}

static void rover_init_display(void)
{
    FicLvglDisplayCfg_t cfg = {};
    fic_lvgl_cfg_from_board(&s_board_cfg, &cfg);
    cfg.dma_buf_bytes        = LVGL_DMA_BUFF_LEN;
    cfg.spiram_buf_bytes     = LVGL_SPIRAM_BUFF_LEN;
    cfg.tick_period_ms       = LVGL_TICK_PERIOD_MS;
    cfg.task_max_delay_ms    = LVGL_TASK_MAX_DELAY_MS;
    cfg.task_min_delay_ms    = LVGL_TASK_MIN_DELAY_MS;
    cfg.task_stack_size      = LVGL_TASK_STACK_SIZE;
    cfg.task_priority        = LVGL_TASK_PRIORITY;
    cfg.init_backlight_cb    = init_backlight_pwm;
    cfg.create_ui_cb         = create_rover_ui;
    cfg.touch_log_enabled_cb = rover_touch_log_enabled_cb;
    cfg.log_printf_cb        = rover_printf;
    fic_lvgl_set_io_expander(s_io_expander);
    fic_lvgl_port_init(&cfg);
}

// =========================================================================
// Core 0 Task: Real-Time UART Bridge (E220 <-> UM982 COM1) & Geodesic Math
// NOTE: Core 0 performs ZERO I2C bus transactions. All I2C0 peripherals live
// exclusively on Core 1 to eliminate cross-core I2C bus contention.
// =========================================================================
void task_rover_core0(void *pvParameters)
{
    (void)pvParameters;
    esp_task_wdt_add(NULL);
    RoverUIData_t state = {};
    uint32_t last_ui_push_ms   = 0;
    uint32_t last_telem_log_ms = 0;
    uint32_t last_wp_seq       = g_waypoint_change_seq;

    for (;;) {
        // 1. Poll E220 LoRa UART0 (IO41/42) & Core 0 Dual-Source RTCM3 Arbiter (LoRa + BLE NTRIP -> UM982 COM1)
        e220_poll_and_forward_rtcm();
        rtcm_arbiter_poll();

        // 2. Poll UM982 COM1 (IO17/18) for NMEA GGA/RMC/GST/GSV, Heading, and Command Responses
        um982_poll_com1();

        uint32_t now = millis();
        uint32_t cur_wp_seq = g_waypoint_change_seq;
        bool wp_changed = (cur_wp_seq != last_wp_seq);

        // 3. At ~30Hz (or immediately within <=2ms when active waypoint/file changes), fuse GNSS kinematics & guidance
        if (wp_changed || (now - last_ui_push_ms >= 33)) {
            last_ui_push_ms = now;
            last_wp_seq     = cur_wp_seq;

            um982_get_latest_state(&state);
            um982_get_port_stats(&state.um982_stats);
            e220_get_stats(&state.e220_stats);
            rtcm_arbiter_get_stats(&state.rtcm_arbiter);

            // Compute Pole Centerline Ground Tip Position (compensating Master->Slave 555mm spacing & pole height)
            state.lever_arm_applied = nav_compute_pole_tip_position(state.raw_lat,
                                                                    state.raw_lon,
                                                                    state.raw_alt_m,
                                                                    state.heading_valid,
                                                                    state.heading_source,
                                                                    state.true_heading_deg,
                                                                    state.baseline_pitch_deg,
                                                                    &state.tip_lat,
                                                                    &state.tip_lon,
                                                                    &state.tip_height_m);

            // Compute Geodesic Guidance to Active CSV Waypoint
            WaypointRecord_t active_wp;
            state.total_targets     = g_waypoint_count;
            state.active_target_idx = g_active_waypoint_idx;
            if (waypoint_get_active(&active_wp)) {
                state.has_active_target = true;
                strncpy(state.target_label, active_wp.label, WAYPOINT_LABEL_LEN - 1);
                strncpy(state.target_notes, active_wp.notes, WAYPOINT_NOTES_LEN - 1);
                nav_compute_target_guidance(state.tip_lat,
                                            state.tip_lon,
                                            state.heading_valid ? state.true_heading_deg : 0.0f,
                                            active_wp.latitude,
                                            active_wp.longitude,
                                            &state.distance_to_target_m,
                                            &state.bearing_to_target_deg,
                                            &state.rel_bearing_deg,
                                            &state.d_north_m,
                                            &state.d_east_m);
            } else {
                state.has_active_target = false;
            }

            // Attach Core 1 calibrated pole tilt snapshot so telemetry & downstream consumers stay aligned
            rover_sensors_get_pole_tilt_snapshot(&state.pole_bubble_x_deg,
                                                 &state.pole_bubble_y_deg,
                                                 &state.pole_tilt_deg);

            if (roverStateQueue) {
                xQueueOverwrite(roverStateQueue, &state);
            }

            // Periodic 5-second diagnostic telemetry log to Serial Monitor / SD Logger
            if (current_settings.enable_telemetry_logging && (now - last_telem_log_ms >= 5000)) {
                last_telem_log_ms = now;
                const char *hdg_mode = "--";
                if (state.heading_valid) {
                    if (state.heading_source == HDG_SRC_DUAL_FIX) hdg_mode = "FIX";
                    else if (state.heading_source == HDG_SRC_DUAL_FLT) hdg_mode = "FLT";
                    else if (state.heading_source == HDG_SRC_DISP) hdg_mode = "WALK";
                    else if (state.heading_source == HDG_SRC_COMP) hdg_mode = "CMP";
                    else if (state.heading_source == HDG_SRC_GYRO) hdg_mode = "GYRO";
                    else if (state.heading_source == HDG_SRC_HOLD) hdg_mode = "HLD";
                    else if (state.heading_source == HDG_SRC_COG) hdg_mode = "COG";
                    else hdg_mode = state.heading_is_fixed ? "FIX" : "FLT";
                }
                char rssi_str[36];
                if (state.e220_stats.rssi_valid) {
                    snprintf(rssi_str, sizeof(rssi_str), "Noise:%ddBm Pkt:%ddBm",
                             (int)state.e220_stats.ambient_noise_dbm,
                             (int)state.e220_stats.last_pkt_rssi_dbm);
                } else {
                    snprintf(rssi_str, sizeof(rssi_str), "Noise:--dBm Pkt:--dBm");
                }
                char pwr_str[32];
                FicAxp2101Status_t pwr_snap;
                rover_power_get_snapshot(&pwr_snap);
                if (!pwr_snap.online) {
                    snprintf(pwr_str, sizeof(pwr_str), "Pwr:--");
                } else if (pwr_snap.vbus_good) {
                    snprintf(pwr_str, sizeof(pwr_str), "USB:%.2fV%s",
                             pwr_snap.vbus_voltage_v,
                             pwr_snap.is_charging ? "+" : "");
                } else {
                    snprintf(pwr_str, sizeof(pwr_str), "BAT:%u%%(%.2fV)",
                             pwr_snap.battery_percent,
                             pwr_snap.battery_voltage_v);
                }
                Serial.printf("[TELEM] Fix:%d SVs:%u/%u Hdg:%s(%.1f) BL:%.1fcm Spd:%.1fm/s Base:%u Diff:%.1fs | %s | COM1 RX:%luB NMEA:%lu RTCM_TX:%luB | E220 AUX:%d (Edges:%lu) %s RX:%luB Fwd:%luB OK:%lu (1006:%u 1074:%u 1084:%u 1094:%u 1230:%u) Err:%lu (Trunc:%lu) Orph:%luB\n",
                              (int)state.fix_type,
                              state.num_sats,
                              state.sats_in_view,
                              hdg_mode,
                              state.true_heading_deg,
                              state.baseline_length_m * 100.0f,
                              state.speed_m_s,
                              state.base_station_id,
                              state.diff_age_s,
                              pwr_str,
                              (unsigned long)state.um982_stats.com1_rx_bytes,
                              (unsigned long)state.um982_stats.nmea_sentences_ok,
                              (unsigned long)state.um982_stats.rtcm_tx_bytes,
                              state.e220_stats.aux_pin_high ? 1 : 0,
                              (unsigned long)state.e220_stats.aux_fall_count,
                              rssi_str,
                              (unsigned long)state.e220_stats.rx_bytes_total,
                              (unsigned long)state.e220_stats.rtcm_bytes_forwarded,
                              (unsigned long)state.e220_stats.rtcm_frames_ok,
                              state.e220_stats.msg_1005_count,
                              state.e220_stats.msg_1074_count,
                              state.e220_stats.msg_1084_count,
                              state.e220_stats.msg_1094_count,
                              state.e220_stats.msg_1230_count,
                              (unsigned long)state.e220_stats.rtcm_crc_errors,
                              (unsigned long)state.e220_stats.rtcm_trunc_drops,
                              (unsigned long)state.e220_stats.rtcm_orphan_bytes);
            }
        }

        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// =========================================================================
// Core 1 Task: UI Display Update, Onboard I2C Peripherals & Audio Alerts
// =========================================================================
void task_display_and_audio(void *pvParameters)
{
    (void)pvParameters;
    RoverUIData_t ui_state            = {};
    double        motion_anchor_lat   = 0.0;
    double        motion_anchor_lon   = 0.0;
    bool          motion_anchor_valid = false;
    uint32_t      last_gnss_motion_ms = 0;

    for (;;) {
        uint32_t now = millis();

        // 1..3: Execute Core 1 I2C transactions (RTC sync, IMU/Mag/10DOF AHRS, PMIC)
        uint16_t yy; uint8_t mo, dd, hh, mm, ss;
        if (um982_poll_pending_rtc_sync(&yy, &mo, &dd, &hh, &mm, &ss)) {
            fic_rtc_set_time(yy, mo, dd, hh, mm, ss);
            Serial.printf("RTC auto-synced to GNSS UTC: %04u-%02u-%02u %02u:%02u:%02u\n", yy, mo, dd, hh, mm, ss);
        }

        rover_sensors_poll_core1(now);
        rover_power_poll(now);

        bool imu_motion_active  = rover_sensors_is_imu_motion_recent(now, 3000U);
        bool gnss_motion_active = (last_gnss_motion_ms != 0 && (now - last_gnss_motion_ms) < 5000U);
        rover_power_update_auto_shutdown(now,
                                         ui_state.speed_m_s,
                                         waypoint_is_survey_in_progress(),
                                         rover_sensors_is_mag_cal_collecting(),
                                         imu_motion_active,
                                         gnss_motion_active);

        // 4. Receive latest GNSS/Nav state from Core 0, attach Core 1 IMU/PMIC data, and update UI
        // (Note: Dirty settings persistence runs in background loop() and audio beeps run in task_audio_beep
        //  so UI rendering and IMU updates are never stalled by flash/SD writes or audio synthesis.)
        if (xQueueReceive(roverStateQueue, &ui_state, pdMS_TO_TICKS(33)) == pdPASS) {
            // GNSS tip displacement anchor (>= 1.5 m) keeps Auto-Off reset during slow canopy walking
            if (ui_state.fix_type != GNSS_FIX_NONE && fabs(ui_state.tip_lat) > 0.0001) {
                if (!motion_anchor_valid) {
                    motion_anchor_lat   = ui_state.tip_lat;
                    motion_anchor_lon   = ui_state.tip_lon;
                    motion_anchor_valid = true;
                } else {
                    double disp_m = 0.0;
                    nav_compute_target_guidance(motion_anchor_lat, motion_anchor_lon, 0.0f,
                                                ui_state.tip_lat, ui_state.tip_lon,
                                                &disp_m, NULL, NULL, NULL, NULL);
                    if (disp_m >= 1.5) {
                        motion_anchor_lat   = ui_state.tip_lat;
                        motion_anchor_lon   = ui_state.tip_lon;
                        last_gnss_motion_ms = (now == 0) ? 1 : now;
                    }
                }
            }

            rover_sensors_apply_to_ui_state(now, &ui_state);
            if (!ui_state.lever_arm_applied &&
                current_settings.apply_lever_arm &&
                current_settings.apply_lever_arm_on_calibrated_beam &&
                ui_state.heading_valid &&
                ui_state.heading_source == HDG_SRC_COMP &&
                ui_state.beam_10dof_valid &&
                !ui_state.mag_anomaly) {
                float bp_tare = (isfinite(current_settings.beam_pitch_tare_deg) &&
                                 fabsf(current_settings.beam_pitch_tare_deg) < 45.0f)
                                ? current_settings.beam_pitch_tare_deg : 0.0f;
                float beam_pitch_tared = ui_state.beam_pitch_deg - bp_tare;
                ui_state.lever_arm_applied = nav_compute_pole_tip_position(ui_state.raw_lat,
                                                                           ui_state.raw_lon,
                                                                           ui_state.raw_alt_m,
                                                                           ui_state.heading_valid,
                                                                           ui_state.heading_source,
                                                                           ui_state.true_heading_deg,
                                                                           beam_pitch_tared,
                                                                           &ui_state.tip_lat,
                                                                           &ui_state.tip_lon,
                                                                           &ui_state.tip_height_m);
                WaypointRecord_t active_wp;
                if (ui_state.lever_arm_applied && waypoint_get_active(&active_wp)) {
                    nav_compute_target_guidance(ui_state.tip_lat,
                                                ui_state.tip_lon,
                                                ui_state.true_heading_deg,
                                                active_wp.latitude,
                                                active_wp.longitude,
                                                &ui_state.distance_to_target_m,
                                                &ui_state.bearing_to_target_deg,
                                                &ui_state.rel_bearing_deg,
                                                &ui_state.d_north_m,
                                                &ui_state.d_east_m);
                }
            }
            rover_power_apply_to_ui_state(&ui_state);

            waypoint_update_survey_averaging(&ui_state,
                                             &ui_state.survey_in_progress,
                                             &ui_state.survey_progress_pct,
                                             &ui_state.survey_epochs_collected,
                                             ui_state.last_logged_label);
            waypoint_get_survey_quality_snapshot(&ui_state.survey_skipped_epochs,
                                                 ui_state.survey_gate_reason,
                                                 sizeof(ui_state.survey_gate_reason),
                                                 &ui_state.last_survey_h_sigma_m,
                                                 &ui_state.last_survey_max_tilt_deg);

            if (ui_state.has_active_target && ui_state.heading_valid) {
                float rel = ui_state.bearing_to_target_deg - ui_state.true_heading_deg;
                while (rel < -180.0f) rel += 360.0f;
                while (rel > 180.0f)  rel -= 360.0f;
                ui_state.rel_bearing_deg = rel;
            }

            // Unified Guidance Bullseye Hysteresis (< 4.8 m Bullseye entry, > 5.3 m Triangle exit)
            static bool    s_mode1_bullseye   = false;
            static int16_t s_mode1_last_b_idx = -1;
            bool           mode1_entered_bullseye = false;
            bool           has_mode1_line         = false;
            NavLineStakeout_t mode1_stakeout      = {};
            double            mode1_dist_b_m      = 0.0;

            ActiveGuidanceSegment_t active_seg;
            if (waypoint_guidance_get_segment(ui_state.tip_lat, ui_state.tip_lon, &active_seg)) {
                has_mode1_line = true;
                nav_compute_line_stakeout(ui_state.tip_lat, ui_state.tip_lon,
                                          active_seg.lat_a, active_seg.lon_a,
                                          active_seg.lat_b, active_seg.lon_b,
                                          &mode1_stakeout);
                nav_compute_target_guidance(ui_state.tip_lat, ui_state.tip_lon, 0.0f,
                                            active_seg.lat_b, active_seg.lon_b,
                                            &mode1_dist_b_m, NULL, NULL, NULL, NULL);
                if (active_seg.idx_b != s_mode1_last_b_idx) {
                    s_mode1_last_b_idx = active_seg.idx_b;
                    s_mode1_bullseye   = (mode1_dist_b_m < 4.8);
                } else if (!s_mode1_bullseye && mode1_dist_b_m < 4.8) {
                    s_mode1_bullseye       = true;
                    mode1_entered_bullseye = true;
                } else if (s_mode1_bullseye && mode1_dist_b_m > 5.3) {
                    s_mode1_bullseye = false;
                }
            } else {
                s_mode1_bullseye   = false;
                s_mode1_last_b_idx = -1;
            }
            ui_state.mode1_bullseye_active = s_mode1_bullseye;

            // Feed fully augmented & fused state (including Battery, IMU, and Woods Fallback Heading) to E220 & BLE Uplink Telemetry
            e220_feed_telemetry_state(&ui_state);
            ble_bridge_feed_state(&ui_state);

            update_rover_ui(&ui_state);
            route_logger_log_point(&ui_state);

            // 7. Proximity & Acoustic Fade Directional Line-Follow Audio Synthesis
            rover_audio_update_nav_guidance(&ui_state,
                                            has_mode1_line,
                                            s_mode1_bullseye,
                                            mode1_entered_bullseye,
                                            mode1_stakeout.offset_m,
                                            mode1_dist_b_m);
        }
    }
}

// =========================================================================
// Arduino Setup & Loop
// =========================================================================
static BaseType_t create_psram_stack_task(TaskFunction_t fn,
                                          const char *name,
                                          uint32_t stack_bytes,
                                          void *param,
                                          UBaseType_t prio,
                                          TaskHandle_t *handle,
                                          BaseType_t core_id)
{
#if defined(CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM)
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(fn,
                                                    name,
                                                    stack_bytes,
                                                    param,
                                                    prio,
                                                    handle,
                                                    core_id,
                                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ok == pdPASS) {
        return ok;
    }
#endif
    return xTaskCreatePinnedToCore(fn, name, stack_bytes, param, prio, handle, core_id);
}

void setup()
{
    Serial.begin(115200);
    Serial.setTxTimeoutMs(20); // Bounded USB CDC write timeout prevents 256B buffer truncation while remaining non-blocking on disconnect
    pinMode(ROVER_PIN_BOOT_BTN, INPUT_PULLUP);

    // Wait for native USB Serial to connect, with a 3 second timeout
    // so the wand still boots instantly on battery power without a PC!
    unsigned long start_ms = millis();
    while (!Serial && (millis() - start_ms) < 3000) {
        delay(10);
    }

    if (Serial) {
        delay(500); // Give the Arduino IDE Serial Monitor a half-second to fully render
    }

    fic_device_life_init(ROVER_APP_ID, ROVER_FW_SEMVER);
    fic_device_life_set_defer_nvs(true);
    serial_logger_early_init();
    fic_device_life_emit_boot_records();

    Serial.printf("\n====================================================\n");
    Serial.printf("   RTK Rover %s -- Power-Up Diagnostics\n", ROVER_FIRMWARE_VERSION);
    Serial.printf("   Reset Reason: %d\n", (int)esp_reset_reason());
    Serial.printf("====================================================\n");

    // 1. Initialize Shared I2C0 Bus (IO7=SCL, IO8=SDA), Isolated I2C1 Bus (IO47=SDA, IO48=SCL) & TCA9554 IO Expander
    // Match Waveshare 01_factory: leave EXIO3 (ROVER_EXIO_SD_CS) as Input/High-Z initially.
    // Retry with full GPIO SCL bus-clear recovery so a slave holding SDA low across a warm/UPS reset never causes a panic loop.
    fic_i2c_set_log_callback(rover_printf);
    (void)fic_i2c_init_from_board(&s_board_cfg);
    esp_err_t exio_err = ESP_FAIL;
    for (int attempt = 1; attempt <= 5; attempt++) {
        exio_err = esp_io_expander_new_i2c_tca9554(fic_i2c0_bus, ROVER_I2C_ADDR_TCA9554, &s_io_expander);
        if (exio_err == ESP_OK && s_io_expander != NULL) {
            break;
        }
        Serial.printf("[I2C WARN] TCA9554 init attempt %d/5 failed (err=0x%X) -> running GPIO bus-clear & reinit\n",
                      attempt, (unsigned int)exio_err);
        fic_i2c_reinit_bus();
        delay(30);
    }
    if (s_io_expander != NULL) {
        esp_io_expander_set_dir(s_io_expander, ROVER_EXIO_LCD_RST | ROVER_EXIO_PA_CTRL | ROVER_EXIO_CAM_PWDN, IO_EXPANDER_OUTPUT);
    } else {
        Serial.printf("[I2C ERROR] TCA9554 (0x20) unresponsive after 5 bus-clear attempts (err=0x%X); continuing degraded boot\n",
                      (unsigned int)exio_err);
    }

    // 2. Scan Shared I2C0 (IO7/8) & Isolated I2C1 (IO47/48) Buses & Initialize Peripherals
    uint8_t i2c0_beam_addr = sen0696_detect_i2c_addr_on_bus(0U, ROVER_I2C_ADDR_BEAM_IMU, ROVER_I2C_ADDR_BEAM_IMU_MAX);
    uint8_t i2c1_beam_addr = sen0696_detect_i2c_addr_on_bus(1U, ROVER_I2C_ADDR_BEAM_IMU, ROVER_I2C_ADDR_BEAM_IMU_MAX);
    bool ok_tca    = fic_i2c_probe_addr(ROVER_I2C_ADDR_TCA9554);
    bool ok_axp    = fic_i2c_probe_addr(ROVER_I2C_ADDR_AXP2101);
    bool ok_touch  = fic_i2c_probe_addr(ROVER_I2C_ADDR_TOUCH);
    bool ok_rtc    = fic_i2c_probe_addr(ROVER_I2C_ADDR_RTC);
    bool ok_imu    = fic_i2c_probe_addr(ROVER_I2C_ADDR_IMU);
    bool ok_es8311 = fic_i2c_probe_addr(ROVER_I2C_ADDR_ES8311);
    Serial.printf("[I2C0 SCAN] TCA9554(0x20):%s | AXP2101(0x34):%s | Touch(0x3B):%s | RTC(0x51):%s | IMU(0x6B):%s | ES8311(0x18):%s | 10DOF(0x%02X):%s\n",
                  ok_tca    ? "OK" : "--",
                  ok_axp    ? "OK" : "--",
                  ok_touch  ? "OK" : "--",
                  ok_rtc    ? "OK" : "--",
                  ok_imu    ? "OK" : "--",
                  ok_es8311 ? "OK" : "--",
                  (unsigned)(i2c0_beam_addr ? i2c0_beam_addr : ROVER_I2C_ADDR_BEAM_IMU),
                  i2c0_beam_addr ? "OK" : "--");
    Serial.printf("[I2C1 SCAN] (IO47 SDA / IO48 SCL @ 400kHz) | 10DOF(0x%02X):%s\n",
                  (unsigned)(i2c1_beam_addr ? i2c1_beam_addr : ROVER_I2C_ADDR_BEAM_IMU),
                  i2c1_beam_addr ? "OK" : "--");
    uint32_t hw_mask = 0U;
    if (ok_tca)                 hw_mask |= (1UL << 0);
    if (ok_axp)                 hw_mask |= (1UL << 1);
    if (ok_touch)               hw_mask |= (1UL << 2);
    if (ok_rtc)                 hw_mask |= (1UL << 3);
    if (ok_imu)                 hw_mask |= (1UL << 4);
    if (ok_es8311)              hw_mask |= (1UL << 5);
    if (i2c1_beam_addr != 0U)   hw_mask |= (1UL << 6);
    if (i2c0_beam_addr != 0U)   hw_mask |= (1UL << 7);
    fic_device_life_note_i2c_mask(hw_mask);

    fic_axp2101_set_log_callback(rover_printf);
    fic_axp2101_init_cfg(current_settings.axp_charge_ma);
    fic_rtc_set_log_callback(rover_printf);
    fic_rtc_set_utc_offset_callback(rover_rtc_utc_offset_cb);
    fic_rtc_set_sys_clock_guard_callback(rover_rtc_allow_sys_sync_cb);
    fic_rtc_init();
    rover_sensors_hw_init();

    // 3. Mount Internal FFat & MicroSD Card (CLK=11, CMD=10, D0=9)
    if (!FFat.begin(true)) {
        Serial.println("[STORAGE] FFat Mount Failed");
    } else {
        Serial.printf("[STORAGE] FFat Mounted (Total: %lu KB, Used: %lu KB)\n",
                      (unsigned long)(FFat.totalBytes() / 1024),
                      (unsigned long)(FFat.usedBytes() / 1024));
    }

    // Enable ESP32-S3 internal pull-ups on SD lines (matching SDMMC_SLOT_FLAG_INTERNAL_PULLUP in 01_factory)
    gpio_pullup_en((gpio_num_t)ROVER_PIN_SD_SCLK);
    gpio_pullup_en((gpio_num_t)ROVER_PIN_SD_MOSI);
    gpio_pullup_en((gpio_num_t)ROVER_PIN_SD_MISO);
    vTaskDelay(pdMS_TO_TICKS(50));

    // Stage 1: Native 1-bit SD_MMC with EXIO3 High-Z (Input with 100k internal pull-up, matching Waveshare 01_factory)
    if (s_io_expander != NULL) {
        esp_io_expander_set_dir(s_io_expander, ROVER_EXIO_SD_CS, IO_EXPANDER_INPUT);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    SD_MMC.setPins(ROVER_PIN_SD_SCLK, ROVER_PIN_SD_MOSI, ROVER_PIN_SD_MISO);
    if (SD_MMC.begin("/sdcard", true, false, 20000, 10) && SD_MMC.cardType() != CARD_NONE) {
        sd_card_mounted = true;
        sd_card_use_spi = false;
        Serial.println("[STORAGE] Stage 1 OK: SD_MMC 1-bit mounted (EXIO3=Input/High-Z)");
    } else {
        SD_MMC.end();
        // Stage 2: Native 1-bit SD_MMC with EXIO3 driven LOW (in case EXIO3 drives a P-MOSFET high-side SD power switch)
        if (s_io_expander != NULL) {
            esp_io_expander_set_dir(s_io_expander, ROVER_EXIO_SD_CS, IO_EXPANDER_OUTPUT);
            esp_io_expander_set_level(s_io_expander, ROVER_EXIO_SD_CS, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(60));
        gpio_pullup_en((gpio_num_t)ROVER_PIN_SD_SCLK);
        gpio_pullup_en((gpio_num_t)ROVER_PIN_SD_MOSI);
        gpio_pullup_en((gpio_num_t)ROVER_PIN_SD_MISO);
        SD_MMC.setPins(ROVER_PIN_SD_SCLK, ROVER_PIN_SD_MOSI, ROVER_PIN_SD_MISO);
        if (SD_MMC.begin("/sdcard", true, false, 20000, 10) && SD_MMC.cardType() != CARD_NONE) {
            sd_card_mounted = true;
            sd_card_use_spi = false;
            Serial.println("[STORAGE] Stage 2 OK: SD_MMC 1-bit mounted (EXIO3=LOW)");
        } else {
            SD_MMC.end();
            // Stage 3: SPI SD mode with EXIO3 driven LOW (CS asserted via TCA9554 EXIO3)
            SPI.begin(ROVER_PIN_SD_SCLK, ROVER_PIN_SD_MISO, ROVER_PIN_SD_MOSI, -1);
            if (SD.begin(-1, SPI, 4000000, "/sdcard", 10) && SD.cardType() != CARD_NONE) {
                sd_card_mounted = true;
                sd_card_use_spi = true;
                Serial.println("[STORAGE] Stage 3 OK: SD SPI mounted (EXIO3=LOW)");
            } else {
                SD.end();
                Serial.println("[STORAGE] SD Card not detected across Stage 1..3 (using FFat storage fallback).");
            }
        }
    }

    if (sd_card_mounted) {
        uint8_t cardType = sd_card_use_spi ? SD.cardType() : SD_MMC.cardType();
        const char *typeStr = (cardType == CARD_MMC) ? "MMC" :
                              (cardType == CARD_SD)  ? "SDSC" :
                              (cardType == CARD_SDHC) ? "SDHC" : "UNKNOWN";
        uint64_t cardSizeMB = (sd_card_use_spi ? SD.cardSize() : SD_MMC.cardSize()) / (1024ULL * 1024ULL);
        uint64_t tot_b = 0ULL, free_b = 0ULL;
        if (rover_sd_get_space_bytes(&tot_b, &free_b)) {
            sd_card_total_mb = (uint32_t)(tot_b / (1024ULL * 1024ULL));
            sd_card_free_mb  = (uint32_t)(free_b / (1024ULL * 1024ULL));
        }
        Serial.printf("[STORAGE] MicroSD Ready (%s, %s): Size=%llu MB (Free=%lu MB / Total=%lu MB)\n",
                      sd_card_use_spi ? "SPI" : "SD_MMC", typeStr, cardSizeMB,
                      (unsigned long)sd_card_free_mb, (unsigned long)sd_card_total_mb);
    }

    // 4. Load Settings, Register Storage & Configure Web Portal, Allocate PSRAM Beam AHRS & CSV Waypoints
    init_settings_manager();
    fic_axp2101_set_charge_current_ma(current_settings.axp_charge_ma, NULL);
    if (fic_rtc_is_online()) {
        FicRtcTime_t boot_rtc = fic_rtc_get_time();
        time_t boot_utc = time(NULL);
        if (boot_rtc.year >= 2025U && boot_utc >= 1735689600L) {
            fic_log_ctrl_note_clock_sync("RTC");
            fic_device_life_note_utc_valid((uint32_t)boot_utc);
        }
    }
    {
        FicStorageHandle_t ffat_h = {
            &FFat,
            "Internal Flash (FFat)",
            "/ffat",
            fs_mux,
            false,
            false
        };
        fic_fs_register_fallback(&ffat_h);
        if (sd_card_mounted) {
            FicStorageHandle_t sd_h = {
                sd_card_use_spi ? (fs::FS *)&SD : (fs::FS *)&SD_MMC,
                "MicroSD Card",
                "/sdcard",
                fs_mux,
                true,
                sd_card_use_spi
            };
            fic_fs_register_primary(&sd_h);
        }
        FicWebPortalCfg_t wcfg = {};
        wcfg.portal_title        = "RTK Rover";
        wcfg.version_str         = ROVER_FIRMWARE_VERSION;
        wcfg.ap_ssid             = current_settings.ap_ssid;
        wcfg.ap_password         = current_settings.ap_password;
        wcfg.ntp_server          = "pool.ntp.org";
        wcfg.http_port           = 80U;
        wcfg.primary_fs          = sd_card_mounted ? (sd_card_use_spi ? (fs::FS *)&SD : (fs::FS *)&SD_MMC) : nullptr;
        wcfg.primary_label       = "MicroSD Card";
        wcfg.primary_vfs_path    = "/sdcard";
        wcfg.fallback_fs         = &FFat;
        wcfg.fallback_label      = "Internal Flash (FFat)";
        wcfg.fallback_vfs_path   = "/ffat";
        wcfg.fs_mux              = fs_mux;
        wcfg.mirror_filename     = "settings.json";
        wcfg.get_wifi_creds_cb   = rover_get_wifi_creds_cb;
        wcfg.on_status_cb        = update_wifi_ip_label;
        wcfg.on_set_time_cb      = rover_portal_on_set_time_cb;
        wcfg.on_file_uploaded_cb = rover_on_storage_file_updated;
        wcfg.log_cb              = rover_printf;
        wcfg.get_ap_creds_cb        = rover_get_ap_creds_cb;
        wcfg.is_write_locked_cb     = rover_is_storage_write_locked;
        wcfg.is_remote_cmd_enabled_cb = settings_is_remote_cmd_enabled;
        wcfg.get_remote_cmd_token_cb  = settings_get_remote_cmd_token;
        wcfg.on_remote_cmd_rx_cb      = rover_note_remote_cmd_rx;
        wcfg.mdns_hostname            = "rtk";
        wcfg.app_id                   = ROVER_APP_ID;
        wcfg.board_id                 = "ws35b";
        wcfg.ota_enabled              = true;
        fic_web_portal_configure(&wcfg);
    }
    rover_sensors_ahrs_init();
    if (current_settings.enable_serial_logging) {
        serial_logger_start();
    }
    if (current_settings.enable_nmea_logging) {
        nmea_logger_start();
    }
    if (current_settings.enable_rtcm_logging) {
        rtcm_logger_start();
    }
    waypoint_manager_init();

    // 5. Initialize Display & LVGL 9 UI (320x480 Portrait)
    rover_init_display();
    rover_audio_init();

    // 6. Initialize Dual-Source RTCM Arbiter, E220 LoRa (UART0), UM982 GNSS (Single-UART COM1), and BLE Companion
    rtcm_arbiter_init();
    e220_driver_init();
    e220_run_powerup_selftest();
    um982_driver_init();
    ble_bridge_init();

    Serial.println("====================================================");
    Serial.println("   Setup Complete -- Launching FreeRTOS Tasks");
    Serial.println("====================================================\n");

    // 7. Launch FreeRTOS Tasks (RoverCore0 & RoverUI touch zero SPI Flash/NVS -> PSRAM stacks safe)
    roverStateQueue = xQueueCreate(1, sizeof(RoverUIData_t));
    rover_audio_start_task();
    create_psram_stack_task(task_rover_core0,       "RoverCore0", 8192, NULL, 4, &s_core0_task_h, 0);
    create_psram_stack_task(task_display_and_audio, "RoverUI",    8192, NULL, 2, &s_ui_task_h,    1);
    rover_diag_init(s_core0_task_h, s_ui_task_h);

    Serial.printf("[MEM] Post-Setup Heap -> Internal Free: %u B (Largest: %u B, DMA: %u B) | PSRAM Free: %u KB\n",
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
                  (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    fic_device_life_note_phase("RUN");
}

void loop()
{
    // Process active Web Portal & FICP BLE Companion requests
    fic_web_portal_handle();
    {
        static bool s_prev_wifi_phase = false;
        const bool cur_wifi_phase = fic_web_portal_is_active() || fic_web_portal_is_starting();
        if (cur_wifi_phase != s_prev_wifi_phase) {
            s_prev_wifi_phase = cur_wifi_phase;
            fic_device_life_note_phase(cur_wifi_phase ? "WIFI" : (waypoint_is_survey_in_progress() ? "SURVEY" : "RUN"));
        }

        static uint8_t s_last_noted_tile = 0xFFU;
        const uint8_t cur_tile = rover_get_active_tile_index();
        if (cur_tile != s_last_noted_tile) {
            s_last_noted_tile = cur_tile;
            fic_device_life_note_tile(cur_tile);
        }

        static uint32_t s_last_life_tick_ms = 0U;
        static FicStatAgg_t s_agg_dram_60s;
        static FicStatAgg_t s_agg_sv_60s;
        static FicStatAgg_t s_agg_rtcm_age_60s;
        static uint32_t s_last_agg_ms = 0U;
        static bool s_agg_inited = false;
        const uint32_t life_now_ms = millis();
        if (s_last_life_tick_ms == 0U || (life_now_ms - s_last_life_tick_ms) >= 1000U) {
            s_last_life_tick_ms = life_now_ms;
            const uint32_t dram_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            fic_device_life_tick_runtime(life_now_ms / 1000U, dram_free);

            if (!s_agg_inited) {
                fic_stat_agg_reset(&s_agg_dram_60s);
                fic_stat_agg_reset(&s_agg_sv_60s);
                fic_stat_agg_reset(&s_agg_rtcm_age_60s);
                s_last_agg_ms = life_now_ms;
                s_agg_inited = true;
            }
            RoverUIData_t agg_st = {};
            um982_get_latest_state(&agg_st);
            fic_stat_agg_push(&s_agg_dram_60s, (float)dram_free);
            fic_stat_agg_push(&s_agg_sv_60s, (float)agg_st.num_sats);
            fic_stat_agg_push(&s_agg_rtcm_age_60s, agg_st.diff_age_s);

            if ((life_now_ms - s_last_agg_ms) >= 60000U) {
                s_last_agg_ms = life_now_ms;
                FIC_LOG_AGG(FIC_CAT_SYS,
                            "win_s=60;n=%lu;dram=%lu;dram_min=%lu;i2c0_err=%lu;i2c1_err=%lu;fix=%d;sv=%.1f;rtcm_age=%.1f;rtcm_max=%.1f",
                            (unsigned long)s_agg_dram_60s.count,
                            (unsigned long)dram_free,
                            (unsigned long)s_agg_dram_60s.min_val,
                            (unsigned long)fic_i2c_get_bus_err_count(0U),
                            (unsigned long)fic_i2c_get_bus_err_count(1U),
                            (int)agg_st.fix_type,
                            (double)fic_stat_agg_mean(&s_agg_sv_60s),
                            (double)fic_stat_agg_mean(&s_agg_rtcm_age_60s),
                            (double)s_agg_rtcm_age_60s.max_val);
                fic_stat_agg_reset(&s_agg_dram_60s);
                fic_stat_agg_reset(&s_agg_sv_60s);
                fic_stat_agg_reset(&s_agg_rtcm_age_60s);

                if (sd_card_mounted && fs_mux != NULL && xSemaphoreTake(fs_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
                    uint64_t tot_b = 0ULL, free_b = 0ULL;
                    if (rover_sd_get_space_bytes(&tot_b, &free_b)) {
                        sd_card_total_mb = (uint32_t)(tot_b / (1024ULL * 1024ULL));
                        sd_card_free_mb  = (uint32_t)(free_b / (1024ULL * 1024ULL));
                    }
                    xSemaphoreGive(fs_mux);
                }
            }
        }
    }
    ble_bridge_loop();

    // Flush pending buffered route CSV points to active storage medium
    if (route_logger_is_active()) {
        route_logger_flush();
    }

    // Flush pending raw NMEA sentences to active storage medium
    if (nmea_logger_is_active()) {
        nmea_logger_flush();
    }

    // Flush pending raw RTCM packets to active storage medium
    if (rtcm_logger_is_active()) {
        rtcm_logger_flush();
    }

    // Flush pending serial diagnostic logs & run command router / TTL expiry / deferred reboot
    fic_log_ctrl_flush();
    rover_diag_poll_serial();
    fic_cmd_tick();

    // Flush completed multi-epoch survey pin record atomically on Priority-1 loop()
    waypoint_flush_pending_survey_csv();

    // Service proactive low-battery (< 3.40 V sustained 5s) SD/settings flush on Priority-1 loop()
    rover_power_service_deferred_flush();

    // Persist dirty settings in Priority-1 background task after 5s quiet debounce
    if (settings_dirty) {
        uint32_t dirty_ts = last_settings_change_ms;
        uint32_t now_ms   = millis();
        if ((int32_t)(now_ms - dirty_ts) >= 5000) {
            settings_dirty = false;
            save_settings();
        }
    }

    // =====================================================================
    // Physical BOOT Button (GPIO 0):
    // - Long-Press (>= 1.5s hold): Save Screenshot to SD Card on ALL screens
    // (Short-press logging removed per user request: on-screen buttons used instead)
    // =====================================================================
    static uint32_t btn_press_start = 0;
    static bool     btn_is_pressed   = false;
    static bool     long_press_fired = false;

    if (digitalRead(ROVER_PIN_BOOT_BTN) == LOW) {
        if (!btn_is_pressed) {
            btn_is_pressed   = true;
            long_press_fired = false;
            btn_press_start  = millis();
            rover_note_user_activity();
        } else if (!long_press_fired && (millis() - btn_press_start >= 1500)) {
            long_press_fired = true;
            Serial.println("BOOT Long-Press: Taking Screenshot...");
            play_rover_beep(2000, 40);
            if (rover_take_screenshot()) {
                play_rover_beep(2600, 100);
            } else {
                play_rover_beep(400, 120);
                play_rover_beep(300, 180);
            }
        }
    } else {
        btn_is_pressed = false;
    }

    vTaskDelay(pdMS_TO_TICKS(15));
}
