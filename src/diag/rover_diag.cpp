#define RTK_ROVER_NO_SERIAL_REDIRECT
#include "rover_diag.h"
#include "../../user_config.h"
#include <Field_Instrument_Core.h>
#include <Arduino.h>
#include <SD.h>
#include <SD_MMC.h>
#include <FFat.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "../settings_manager/settings_manager.h"
#include "../um982_driver/um982_driver.h"
#include "../e220_driver/e220_driver.h"
#include "../rtcm_arbiter/rtcm_arbiter.h"
#include "../rover_power/rover_power.h"
#include "../rover_sensors/rover_sensors.h"
#include "../waypoint_manager/waypoint_manager.h"
#include "../storage/route_logger.h"
#include "../ble_bridge/ble_bridge.h"
#include "../lvgl_port/lvgl_port.h"

extern bool sd_card_mounted;
extern bool sd_card_use_spi;
extern SemaphoreHandle_t fs_mux;
extern "C" void rover_note_remote_cmd_rx(void);

static TaskHandle_t s_core0_task_h = NULL;
static TaskHandle_t s_ui_task_h    = NULL;

static const char *fix_short_str(GnssFixType_t fix)
{
    switch (fix) {
        case GNSS_FIX_RTK_FIXED: return "RTK_FIX";
        case GNSS_FIX_RTK_FLOAT: return "RTK_FLT";
        case GNSS_FIX_DGPS:      return "DGPS";
        case GNSS_FIX_PPS:       return "PPS";
        case GNSS_FIX_SINGLE:    return "SINGLE";
        case GNSS_FIX_DR:        return "DR";
        default:                 return "NONE";
    }
}

static size_t rover_health_ext_json_cb(char *out, size_t out_sz)
{
    RoverUIData_t st = {};
    Um982PortStats_t u_st = {};
    E220LinkStats_t e_st = {};
    RtcmArbiterStats_t r_st = {};
    FicAxp2101Status_t p_st = {};

    um982_get_latest_state(&st);
    um982_get_port_stats(&u_st);
    e220_get_stats(&e_st);
    rtcm_arbiter_get_stats(&r_st);
    rover_power_get_snapshot(&p_st);

    int n = snprintf(
        out, out_sz,
        "{\"fix\":%d,\"sv\":%u,\"sv2\":%u,\"hacc_m\":%.3f,\"diff_s\":%.1f,"
        "\"com1\":%d,\"hdg_ok\":%d,\"hdg\":%.1f,\"e220\":%d,\"rate\":%.1f,"
        "\"rssi\":%d,\"noise\":%d,\"rtcm_src\":\"%s\",\"rtcm_ok\":%lu,"
        "\"rtcm_err\":%lu,\"bat_v\":%.3f,\"bat_pct\":%u,\"vbus\":%d,"
        "\"sd\":%d,\"rec\":%d,\"survey\":%d,\"wifi\":%d,\"ap\":%d,"
        "\"ble\":%d,\"ble_conn\":%d,\"rem\":%d}",
        (int)st.fix_type,
        (unsigned)st.num_sats,
        (unsigned)st.slave_num_sats,
        (double)st.h_acc_m,
        (double)st.diff_age_s,
        u_st.com1_online ? 1 : 0,
        st.heading_valid ? 1 : 0,
        (double)(st.heading_valid ? st.true_heading_deg : -1.0f),
        e_st.radio_online ? 1 : 0,
        (double)e_st.active_air_rate_kbps,
        (int)(e_st.rssi_valid ? e_st.last_pkt_rssi_dbm : 0),
        (int)(e_st.rssi_valid ? e_st.ambient_noise_dbm : 0),
        rtcm_arbiter_source_to_str(r_st.active_source),
        (unsigned long)(r_st.lora_frames_ok + r_st.ntrip_frames_ok),
        (unsigned long)(e_st.rtcm_crc_errors + r_st.ntrip_crc_errors),
        (double)p_st.battery_voltage_v,
        (unsigned)p_st.battery_percent,
        p_st.vbus_good ? 1 : 0,
        sd_card_mounted ? 1 : 0,
        route_logger_is_active() ? 1 : 0,
        waypoint_is_survey_in_progress() ? 1 : 0,
        fic_web_portal_is_active() ? 1 : 0,
        fic_web_portal_is_softap() ? 1 : 0,
        ble_bridge_is_active() ? 1 : 0,
        ble_bridge_is_connected() ? 1 : 0,
        fic_web_portal_is_remote_cmd_armed() ? 1 : 0);
    return (n > 0) ? (((size_t)n < out_sz) ? (size_t)n : (out_sz - 1U)) : 0U;
}

static size_t rover_tasks_hwm_cb(char *out, size_t out_sz)
{
    TaskHandle_t lvgl_h  = NULL;
    TaskHandle_t audio_h = NULL;
#if (INCLUDE_xTaskGetHandle == 1)
    lvgl_h  = xTaskGetHandle("LVGL");
    audio_h = xTaskGetHandle("FicAudio");
#endif
    int n = snprintf(
        out, out_sz,
        "loop=%lu lvgl=%lu core0=%lu ui=%lu audio=%lu",
        (unsigned long)uxTaskGetStackHighWaterMark(NULL),
        lvgl_h ? (unsigned long)uxTaskGetStackHighWaterMark(lvgl_h) : 0UL,
        s_core0_task_h ? (unsigned long)uxTaskGetStackHighWaterMark(s_core0_task_h) : 0UL,
        s_ui_task_h ? (unsigned long)uxTaskGetStackHighWaterMark(s_ui_task_h) : 0UL,
        audio_h ? (unsigned long)uxTaskGetStackHighWaterMark(audio_h) : 0UL);
    return (n > 0) ? (((size_t)n < out_sz) ? (size_t)n : (out_sz - 1U)) : 0U;
}

static int parse_tile_arg(int tile_idx, const char *tile_name)
{
    if (tile_idx >= 0 && tile_idx < 6) {
        return tile_idx;
    }
    if (!tile_name || tile_name[0] == '\0') {
        return -1;
    }
    if (tile_name[0] >= '0' && tile_name[0] <= '5' && tile_name[1] == '\0') {
        return (int)(tile_name[0] - '0');
    }
    if (strncasecmp(tile_name, "GUIDE", 5) == 0 || strcasecmp(tile_name, "MAP") == 0 ||
        strcasecmp(tile_name, "SEEK") == 0) {
        return 0;
    }
    if (strncasecmp(tile_name, "SURVEY", 6) == 0 || strcasecmp(tile_name, "PIN") == 0) {
        return 1;
    }
    if (strcasecmp(tile_name, "CSV") == 0 || strcasecmp(tile_name, "WP") == 0) {
        return 2;
    }
    if (strncasecmp(tile_name, "COMP", 4) == 0 || strcasecmp(tile_name, "CAL") == 0) {
        return 3;
    }
    if (strncasecmp(tile_name, "DIAG", 4) == 0 || strcasecmp(tile_name, "TEST") == 0) {
        return 4;
    }
    if (strncasecmp(tile_name, "SET", 3) == 0 || strcasecmp(tile_name, "CFG") == 0) {
        return 5;
    }
    return -1;
}

static bool rover_select_tile_cb(int tile_idx, const char *tile_name)
{
    int idx = parse_tile_arg(tile_idx, tile_name);
    if (idx < 0 || idx >= 6) {
        return false;
    }
    return rover_select_tile_index((uint8_t)idx);
}

static int rover_get_active_tile_cb(void)
{
    return (int)rover_get_active_tile_index();
}

static bool rover_request_shot_cb(char *path_out, size_t path_sz, uint32_t *bytes_out, uint32_t *ms_out)
{
    char local_path[96] = {0};
    const uint32_t t0 = millis();
    bool ok = rover_take_screenshot_to(local_path, sizeof(local_path));
    const uint32_t dt = millis() - t0;

    if (path_out && path_sz > 0U) {
        snprintf(path_out, path_sz, "%s", local_path);
    }
    if (bytes_out) {
        *bytes_out = ok ? ((uint32_t)ROVER_LCD_H_RES * (uint32_t)ROVER_LCD_V_RES * 3U + 54U) : 0UL;
    }
    if (ms_out) {
        *ms_out = dt;
    }
    return ok;
}

static size_t rover_i2c_scan_cb(char *out, size_t out_sz)
{
    uint8_t beam0 = sen0696_detect_i2c_addr_on_bus(0U, ROVER_I2C_ADDR_BEAM_IMU, ROVER_I2C_ADDR_BEAM_IMU_MAX);
    uint8_t beam1 = sen0696_detect_i2c_addr_on_bus(1U, ROVER_I2C_ADDR_BEAM_IMU, ROVER_I2C_ADDR_BEAM_IMU_MAX);
    int n = snprintf(
        out, out_sz,
        "I2C0: TCA(0x20)=%s AXP(0x34)=%s TP(0x3B)=%s RTC(0x51)=%s IMU(0x6B)=%s ES(0x18)=%s BEAM0(0x%02X)=%s | "
        "I2C1: BEAM1(0x%02X)=%s",
        fic_i2c_probe_addr(ROVER_I2C_ADDR_TCA9554) ? "OK" : "--",
        fic_i2c_probe_addr(ROVER_I2C_ADDR_AXP2101) ? "OK" : "--",
        fic_i2c_probe_addr(ROVER_I2C_ADDR_TOUCH)   ? "OK" : "--",
        fic_i2c_probe_addr(ROVER_I2C_ADDR_RTC)     ? "OK" : "--",
        fic_i2c_probe_addr(ROVER_I2C_ADDR_IMU)     ? "OK" : "--",
        fic_i2c_probe_addr(ROVER_I2C_ADDR_ES8311)  ? "OK" : "--",
        (unsigned)(beam0 ? beam0 : ROVER_I2C_ADDR_BEAM_IMU), beam0 ? "OK" : "--",
        (unsigned)(beam1 ? beam1 : ROVER_I2C_ADDR_BEAM_IMU), beam1 ? "OK" : "--");
    return (n > 0) ? (((size_t)n < out_sz) ? (size_t)n : (out_sz - 1U)) : 0U;
}

static size_t rover_list_dir_cb(const char *dir_path, char *out, size_t out_sz)
{
    fs::FS *fs = &get_active_fs();
    if (!fs_mux || xSemaphoreTake(fs_mux, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return (size_t)snprintf(out, out_sz, "FS mutex busy");
    }
    const char *dirs[3] = { dir_path ? dir_path : "/", "/logs", "/screenshots" };
    size_t n_dirs = (dir_path && strcmp(dir_path, "/") != 0) ? 1U : 3U;
    size_t w = 0U;
    for (size_t i = 0U; i < n_dirs && (w + 32U) < out_sz; i++) {
        File d = fs->open(dirs[i]);
        if (!d || !d.isDirectory()) {
            if (d) d.close();
            w += (size_t)snprintf(out + w, out_sz - w, "[LS] %s (missing)\n", dirs[i]);
            continue;
        }
        w += (size_t)snprintf(out + w, out_sz - w, "[LS] %s:\n", dirs[i]);
        File f = d.openNextFile();
        while (f && (w + 64U) < out_sz) {
            w += (size_t)snprintf(out + w, out_sz - w, "  %s%s (%lu B)\n",
                                  f.name(), f.isDirectory() ? "/" : "", (unsigned long)f.size());
            f.close();
            f = d.openNextFile();
        }
        if (f) f.close();
        d.close();
    }
    xSemaphoreGive(fs_mux);
    return w;
}

static void rover_on_pre_reboot_cb(void)
{
    rover_power_flush_all_logs();
}

static void rover_on_remote_cmd_rx_cb(const char *src)
{
    (void)src;
    rover_note_remote_cmd_rx();
}

static bool ext_cmd_status(const char *args, char *out, size_t out_sz)
{
    (void)args;
    RoverUIData_t st = {};
    Um982PortStats_t u_st = {};
    E220LinkStats_t e_st = {};
    RtcmArbiterStats_t r_st = {};
    FicAxp2101Status_t p_st = {};

    um982_get_latest_state(&st);
    um982_get_port_stats(&u_st);
    e220_get_stats(&e_st);
    rtcm_arbiter_get_stats(&r_st);
    rover_power_get_snapshot(&p_st);

    char tasks_buf[128] = "";
    (void)rover_tasks_hwm_cb(tasks_buf, sizeof(tasks_buf));

    snprintf(
        out, out_sz,
        "[STATUS] FW=%s FIC=v%s up=%lus I2C0_err=%lu I2C1_err=%lu tile=%u\n"
        "[GNSS] Fix=%s SV=%u/%u SV2=%u hAcc=%.3fm diff=%.1fs hdg=%.1f(ok=%d) com1=%d\n"
        "[E220] online=%d rate=%.1fk rssi=%ddBm noise=%ddBm rtcm_src=%s ok=%lu err=%lu\n"
        "[PWR] VBAT=%.3fV (%u%%) vbus=%d chg=%d | SD=%d REC=%d BLE=%d WIFI=%d REM=%d\n"
        "[MEM] DRAM0 free=%lu B (largest=%lu B) | PSRAM free=%lu B\n"
        "[STACK] %s",
        ROVER_FIRMWARE_VERSION, FIC_CORE_VERSION_STR, (unsigned long)(millis() / 1000U),
        (unsigned long)fic_i2c_get_bus_err_count(0U), (unsigned long)fic_i2c_get_bus_err_count(1U),
        (unsigned)rover_get_active_tile_index(),
        fix_short_str(st.fix_type), (unsigned)st.num_sats, (unsigned)st.sats_in_view,
        (unsigned)st.slave_num_sats, (double)st.h_acc_m, (double)st.diff_age_s,
        (double)(st.heading_valid ? st.true_heading_deg : -1.0f), st.heading_valid ? 1 : 0,
        u_st.com1_online ? 1 : 0,
        e_st.radio_online ? 1 : 0, (double)e_st.active_air_rate_kbps,
        (int)(e_st.rssi_valid ? e_st.last_pkt_rssi_dbm : 0),
        (int)(e_st.rssi_valid ? e_st.ambient_noise_dbm : 0),
        rtcm_arbiter_source_to_str(r_st.active_source),
        (unsigned long)(r_st.lora_frames_ok + r_st.ntrip_frames_ok),
        (unsigned long)(e_st.rtcm_crc_errors + r_st.ntrip_crc_errors),
        (double)p_st.battery_voltage_v, (unsigned)p_st.battery_percent,
        p_st.vbus_good ? 1 : 0, p_st.is_charging ? 1 : 0,
        sd_card_mounted ? 1 : 0, route_logger_is_active() ? 1 : 0,
        ble_bridge_is_active() ? 1 : 0, fic_web_portal_is_active() ? 1 : 0,
        fic_web_portal_is_remote_cmd_armed() ? 1 : 0,
        (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
        tasks_buf);
    return true;
}

static bool ext_cmd_telem(const char *args, char *out, size_t out_sz)
{
    (void)args;
    RoverUIData_t st = {};
    E220LinkStats_t e_st = {};
    RtcmArbiterStats_t r_st = {};
    um982_get_latest_state(&st);
    e220_get_stats(&e_st);
    rtcm_arbiter_get_stats(&r_st);
    snprintf(
        out, out_sz,
        "fix=%s sv=%u/%u hacc=%.3fm diff=%.1fs hdg=%.1f(ok=%d) "
        "rtcm=%s lora_ok=%lu ntrip_ok=%lu rssi=%ddBm rate=%.1fk",
        fix_short_str(st.fix_type), (unsigned)st.num_sats, (unsigned)st.slave_num_sats,
        (double)st.h_acc_m, (double)st.diff_age_s,
        (double)(st.heading_valid ? st.true_heading_deg : -1.0f), st.heading_valid ? 1 : 0,
        rtcm_arbiter_source_to_str(r_st.active_source),
        (unsigned long)r_st.lora_frames_ok, (unsigned long)r_st.ntrip_frames_ok,
        (int)(e_st.rssi_valid ? e_st.last_pkt_rssi_dbm : 0), (double)e_st.active_air_rate_kbps);
    return true;
}

static bool ext_cmd_fix(const char *args, char *out, size_t out_sz)
{
    (void)args;
    RoverUIData_t st = {};
    um982_get_latest_state(&st);
    snprintf(
        out, out_sz,
        "pos=%s sv=%u/%u hdop=%.1f hacc=%.3fm vacc=%.3fm diff=%.1fs base=%u | "
        "slv=%s sv2=%u hdg=%.2f(ok=%d src=%d) bl=%.3fm",
        fix_short_str(st.fix_type), (unsigned)st.num_sats, (unsigned)st.sats_in_view,
        (double)st.hdop, (double)st.h_acc_m, (double)st.v_acc_m, (double)st.diff_age_s,
        (unsigned)st.base_station_id,
        fix_short_str(st.slave_fix_type), (unsigned)st.slave_num_sats,
        (double)st.true_heading_deg, st.heading_valid ? 1 : 0, (int)st.heading_source,
        (double)st.baseline_length_m);
    return true;
}

static bool ext_cmd_e220(const char *args, char *out, size_t out_sz)
{
    if (args && strncasecmp(args, "RATE", 4) == 0) {
        const char *val = args + 4;
        while (*val == ' ' || *val == '\t') val++;
        float r = (float)atof(val);
        if (fabsf(r - 4.8f) < 0.2f) r = 4.8f;
        else if (fabsf(r - 9.6f) < 0.2f) r = 9.6f;
        else if (fabsf(r - 19.2f) < 0.3f) r = 19.2f;
        else {
            snprintf(out, out_sz, "Usage: E220 [RATE <4.8|9.6|19.2>]");
            return false;
        }
        bool ok = e220_request_air_rate_switch(r);
        snprintf(out, out_sz, ok ? "e220 rate switch requested: %.1fk" : "e220 rate switch busy/rejected", (double)r);
        return ok;
    }
    E220LinkStats_t e_st = {};
    e220_get_stats(&e_st);
    snprintf(out, out_sz,
             "online=%d rate=%.1fk pending=%d rssi=%ddBm noise=%ddBm rx=%luB fwd=%luB ok=%lu err=%lu",
             e_st.radio_online ? 1 : 0, (double)e_st.active_air_rate_kbps,
             e_st.rate_switch_pending ? 1 : 0,
             (int)(e_st.rssi_valid ? e_st.last_pkt_rssi_dbm : 0),
             (int)(e_st.rssi_valid ? e_st.ambient_noise_dbm : 0),
             (unsigned long)e_st.rx_bytes_total, (unsigned long)e_st.rtcm_bytes_forwarded,
             (unsigned long)e_st.rtcm_frames_ok, (unsigned long)e_st.rtcm_crc_errors);
    return true;
}

static bool ext_cmd_rtcm(const char *args, char *out, size_t out_sz)
{
    if (args && args[0] != '\0') {
        if (!rtcm_arbiter_set_mode_from_str(args)) {
            snprintf(out, out_sz, "Usage: RTCM [AUTO|LORA|NTRIP]");
            return false;
        }
        mark_settings_dirty();
        snprintf(out, out_sz, "rtcm_mode=%s active=%s",
                 rtcm_arbiter_mode_to_str(rtcm_arbiter_get_mode()),
                 rtcm_arbiter_source_to_str(rtcm_arbiter_get_active_source()));
        return true;
    }
    RtcmArbiterStats_t r_st = {};
    rtcm_arbiter_get_stats(&r_st);
    snprintf(out, out_sz,
             "mode=%s active=%s lora_ok=%lu ntrip_ok=%lu failovers=%lu",
             rtcm_arbiter_mode_to_str(r_st.mode),
             rtcm_arbiter_source_to_str(r_st.active_source),
             (unsigned long)r_st.lora_frames_ok,
             (unsigned long)r_st.ntrip_frames_ok,
             (unsigned long)r_st.failover_count);
    return true;
}

static bool ext_cmd_tile(const char *args, char *out, size_t out_sz)
{
    int idx = parse_tile_arg(-1, args);
    if (idx >= 0 && rover_select_tile_index((uint8_t)idx)) {
        snprintf(out, out_sz, "tile=%d", idx);
        return true;
    }
    snprintf(out, out_sz, "Usage: TILE <0..5>");
    return false;
}

static bool ext_cmd_wp(const char *args, char *out, size_t out_sz)
{
    bool changed = false;
    if (args && args[0] != '\0') {
        if (strcasecmp(args, "NEXT") == 0) {
            waypoint_select_next();
            changed = true;
        } else if (strcasecmp(args, "PREV") == 0) {
            waypoint_select_prev();
            changed = true;
        } else {
            char *endp = NULL;
            long idx = strtol(args, &endp, 10);
            if (endp == args || *endp != '\0' || idx < 0 || idx >= (long)g_waypoint_count) {
                snprintf(out, out_sz, "Usage: WP [NEXT|PREV|<0..%d>]", (int)(g_waypoint_count > 0 ? g_waypoint_count - 1 : 0));
                return false;
            }
            waypoint_select_index((int16_t)idx);
            changed = true;
        }
        if (changed && rover_lvgl_lock(500)) {
            refresh_waypoint_table_ui();
            rover_lvgl_unlock();
        }
    }
    WaypointRecord_t wp = {};
    bool has = waypoint_get_active(&wp);
    snprintf(out, out_sz, "wp=%d/%d label=%s file=%s",
             (int)g_active_waypoint_idx, (int)g_waypoint_count,
             has ? wp.label : "NONE", waypoint_file_get_active_name());
    return true;
}

static bool ext_cmd_rec(const char *args, char *out, size_t out_sz)
{
    if (args && strcasecmp(args, "ON") == 0) {
        bool ok = route_logger_start();
        snprintf(out, out_sz, ok ? "rec=ON file=%s" : "rec start failed", route_logger_get_current_filename());
        return ok;
    }
    if (args && strcasecmp(args, "OFF") == 0) {
        route_logger_stop();
        snprintf(out, out_sz, "rec=OFF pts=%lu", (unsigned long)route_logger_get_point_count());
        return true;
    }
    snprintf(out, out_sz, "rec=%s pts=%lu file=%s",
             route_logger_is_active() ? "ON" : "OFF",
             (unsigned long)route_logger_get_point_count(),
             route_logger_get_current_filename());
    return true;
}

static bool ext_cmd_wifi(const char *args, char *out, size_t out_sz)
{
    if (args && strcasecmp(args, "ON") == 0) {
        if (!fic_web_portal_is_active() && !fic_web_portal_is_starting()) {
            if (fic_web_portal_is_busy()) {
                snprintf(out, out_sz, "wifi busy");
                return false;
            }
            fic_web_portal_start();
        }
        snprintf(out, out_sz, "wifi starting/active ip=%s", fic_web_portal_get_ip());
        return true;
    }
    if (args && strcasecmp(args, "OFF") == 0) {
        fic_web_portal_stop();
        snprintf(out, out_sz, "wifi stopped");
        return true;
    }
    snprintf(out, out_sz, "wifi=%s ap=%s ip=%s rem=%s",
             fic_web_portal_is_active() ? "ON" : (fic_web_portal_is_starting() ? "STARTING" : "OFF"),
             fic_web_portal_is_softap() ? "true" : "false",
             fic_web_portal_get_ip(),
             fic_web_portal_is_remote_cmd_armed() ? "ARMED" : "OFF");
    return true;
}

static bool ext_cmd_ble(const char *args, char *out, size_t out_sz)
{
    if (args && strcasecmp(args, "ON") == 0) {
        if (!ble_bridge_is_active()) {
            ble_bridge_request_toggle();
        }
        snprintf(out, out_sz, "ble enable queued");
        return true;
    }
    if (args && strcasecmp(args, "OFF") == 0) {
        if (ble_bridge_is_active()) {
            ble_bridge_request_toggle();
        }
        snprintf(out, out_sz, "ble disable queued");
        return true;
    }
    snprintf(out, out_sz, "ble=%s conn=%s",
             ble_bridge_is_active() ? "ON" : "OFF",
             ble_bridge_is_connected() ? "true" : "false");
    return true;
}

static const FicCmdDef_t kRoverExtCmds[] = {
    { "STATUS", "STATUS",                     ext_cmd_status },
    { "TELEM",  "TELEM",                      ext_cmd_telem },
    { "FIX",    "FIX",                        ext_cmd_fix },
    { "E220",   "E220 [RATE <4.8|9.6|19.2>]", ext_cmd_e220 },
    { "RTCM",   "RTCM [AUTO|LORA|NTRIP]",     ext_cmd_rtcm },
    { "TILE",   "TILE <0..5>",                ext_cmd_tile },
    { "WP",     "WP [NEXT|PREV|<idx>]",       ext_cmd_wp },
    { "REC",    "REC [ON|OFF]",               ext_cmd_rec },
    { "WIFI",   "WIFI [ON|OFF]",              ext_cmd_wifi },
    { "BLE",    "BLE [ON|OFF]",               ext_cmd_ble },
};

static bool ui_act_next(const char *a, char *out, size_t sz)
{
    (void)a;
    uint8_t n = (uint8_t)((rover_get_active_tile_index() + 1U) % 6U);
    bool ok = rover_select_tile_index(n);
    snprintf(out, sz, "tile=%u", (unsigned)n);
    return ok;
}

static bool ui_act_prev(const char *a, char *out, size_t sz)
{
    (void)a;
    uint8_t n = (uint8_t)((rover_get_active_tile_index() + 5U) % 6U);
    bool ok = rover_select_tile_index(n);
    snprintf(out, sz, "tile=%u", (unsigned)n);
    return ok;
}

static bool ui_act_tile(const char *a, char *out, size_t sz)
{
    int idx = parse_tile_arg(-1, a);
    if (idx >= 0 && rover_select_tile_index((uint8_t)idx)) {
        snprintf(out, sz, "tile=%d", idx);
        return true;
    }
    snprintf(out, sz, "invalid tile");
    return false;
}

static bool ui_act_mode(const char *a, char *out, size_t sz)
{
    int mode_arg = -1;
    if (a && a[0] != '\0') {
        if (strcasecmp(a, "0") == 0 || strncasecmp(a, "GUIDE", 5) == 0) mode_arg = 0;
        else if (strcasecmp(a, "1") == 0 || strcasecmp(a, "MAP") == 0) mode_arg = 1;
        else {
            snprintf(out, sz, "usage: UI ACT MODE [GUIDANCE|MAP]");
            return false;
        }
    }
    uint8_t m = rover_set_tile0_nav_mode(mode_arg);
    snprintf(out, sz, "tile0_mode=%s", (m == 1U) ? "MAP" : "GUIDANCE");
    return true;
}

static bool ui_act_anchor(const char *a, char *out, size_t sz)
{
    int mode_arg = -1;
    if (a && a[0] != '\0') {
        if (strcasecmp(a, "DEED") == 0) mode_arg = 0;
        else if (strcasecmp(a, "HERE") == 0) mode_arg = 1;
        else {
            snprintf(out, sz, "usage: UI ACT ANCHOR [DEED|HERE]");
            return false;
        }
    }
    bool direct = rover_set_tile0_anchor_mode(mode_arg);
    snprintf(out, sz, "anchor=%s", direct ? "HERE" : "DEED");
    return true;
}

static bool ui_act_rec(const char *a, char *out, size_t sz)
{
    (void)a;
    if (route_logger_is_active()) {
        route_logger_stop();
        snprintf(out, sz, "rec=OFF pts=%lu", (unsigned long)route_logger_get_point_count());
        return true;
    }
    bool ok = route_logger_start();
    snprintf(out, sz, ok ? "rec=ON file=%s" : "rec start failed", route_logger_get_current_filename());
    return ok;
}

static bool ui_act_cal_mag(const char *a, char *out, size_t sz)
{
    if (a && strcasecmp(a, "CANCEL") == 0) {
        trigger_mag_cal_cancel();
        snprintf(out, sz, "mag_cal=CANCEL");
        return true;
    }
    trigger_mag_cal_start_or_finish();
    snprintf(out, sz, "mag_cal=%s", rover_sensors_is_mag_cal_collecting() ? "FINISH_OR_COLLECT" : "START");
    return true;
}

static bool ui_act_tare(const char *a, char *out, size_t sz)
{
    bool reset = (a && (strcasecmp(a, "RESET") == 0 || strcasecmp(a, "CLR") == 0));
    bool force_set = (a && strcasecmp(a, "SET") == 0);
    bool has_tare = (fabsf(current_settings.pole_tilt_tare_pitch_deg) > 0.05f ||
                     fabsf(current_settings.pole_tilt_tare_roll_deg)  > 0.05f);
    if (reset || (!force_set && has_tare)) {
        if (settings_lock(50U)) {
            current_settings.pole_tilt_tare_pitch_deg = 0.0f;
            current_settings.pole_tilt_tare_roll_deg  = 0.0f;
            settings_unlock();
        } else {
            current_settings.pole_tilt_tare_pitch_deg = 0.0f;
            current_settings.pole_tilt_tare_roll_deg  = 0.0f;
        }
        mark_settings_dirty();
        snprintf(out, sz, "tare=RESET");
    } else {
        trigger_tare_pole_level();
        snprintf(out, sz, "tare=QUEUED");
    }
    return true;
}

static bool ui_act_wifi(const char *a, char *out, size_t sz)
{
    (void)a;
    if (fic_web_portal_is_active() || fic_web_portal_is_starting()) {
        fic_web_portal_stop();
        snprintf(out, sz, "wifi=STOPPED");
        return true;
    }
    if (fic_web_portal_is_busy()) {
        snprintf(out, sz, "wifi=BUSY");
        return false;
    }
    fic_web_portal_start();
    snprintf(out, sz, "wifi=STARTING");
    return true;
}

static bool ui_act_ble(const char *a, char *out, size_t sz)
{
    (void)a;
    ble_bridge_request_toggle();
    snprintf(out, sz, "ble_toggle_queued");
    return true;
}

static bool ui_act_shot(const char *a, char *out, size_t sz)
{
    (void)a;
    char p[96] = {0};
    uint32_t bytes = 0U, ms = 0U;
    bool ok = rover_request_shot_cb(p, sizeof(p), &bytes, &ms);
    snprintf(out, sz, ok ? "shot=%s bytes=%lu ms=%lu" : "shot failed",
             p, (unsigned long)bytes, (unsigned long)ms);
    return ok;
}

static const FicUiActionDef_t kRoverUiActions[] = {
    { "NEXT",    "Next screen tile",                        ui_act_next },
    { "PREV",    "Previous screen tile",                    ui_act_prev },
    { "TILE",    "Jump to tile 0..5 or name",               ui_act_tile },
    { "MODE",    "Toggle or set Tile 0 GUIDANCE / MAP",     ui_act_mode },
    { "ANCHOR",  "Toggle or set Tile 0 A:DEED / A:HERE",    ui_act_anchor },
    { "REC",     "Toggle route CSV recording",              ui_act_rec },
    { "CAL_MAG", "Start, finish, or CANCEL mag calibration", ui_act_cal_mag },
    { "TARE",    "Tare or RESET pole bubble level",         ui_act_tare },
    { "WIFI",    "Toggle Wi-Fi Web Portal",                 ui_act_wifi },
    { "BLE",     "Toggle FICP BLE Companion",               ui_act_ble },
    { "SHOT",    "Capture 24-bit BMP screenshot",           ui_act_shot },
};

extern "C" void rover_diag_init(TaskHandle_t core0_task_h, TaskHandle_t ui_task_h)
{
    s_core0_task_h = core0_task_h;
    s_ui_task_h    = ui_task_h;

    FicCmdHooks_t h = {};
    h.app_id                 = ROVER_APP_ID;
    h.fw_ver                 = ROVER_FW_SEMVER;
    h.get_health_ext_json_cb = rover_health_ext_json_cb;
    h.get_tasks_hwm_cb       = rover_tasks_hwm_cb;
    h.select_tile_cb         = rover_select_tile_cb;
    h.get_active_tile_cb     = rover_get_active_tile_cb;
    h.request_shot_cb        = rover_request_shot_cb;
    h.i2c_scan_cb            = rover_i2c_scan_cb;
    h.list_dir_cb            = rover_list_dir_cb;
    h.on_pre_reboot_cb       = rover_on_pre_reboot_cb;
    h.on_remote_cmd_rx_cb    = rover_on_remote_cmd_rx_cb;
    fic_cmd_init(&h);
    fic_cmd_register_ext(kRoverExtCmds, sizeof(kRoverExtCmds) / sizeof(kRoverExtCmds[0]));
    fic_ui_sim_register_actions(kRoverUiActions, sizeof(kRoverUiActions) / sizeof(kRoverUiActions[0]));
}

extern "C" void rover_diag_poll_serial(void)
{
    fic_cmd_poll_serial(&::Serial);
}
