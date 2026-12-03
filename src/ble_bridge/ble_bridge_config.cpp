#include "ble_bridge_internal.h"
#include "../../user_config.h"
#include <Field_Instrument_Core.h>
#include "../settings_manager/settings_manager.h"
#include "../e220_driver/e220_driver.h"
#include "../rtcm_arbiter/rtcm_arbiter.h"
#include "../rover_sensors/rover_sensors.h"
#include "../rover_audio/rover_audio.h"
#include "../lvgl_port/lvgl_port.h"
#include "../storage/serial_logger.h"
#include "../storage/nmea_logger.h"
#include "../storage/rtcm_logger.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

extern "C" void set_rover_brightness(uint8_t brightness_pct);

static bool fail_cfg_rpc(FicpErrCode_t *err_code_out,
                         char *err_reason_out,
                         size_t err_reason_sz,
                         FicpErrCode_t code,
                         const char *reason)
{
    if (err_code_out) *err_code_out = code;
    if (err_reason_out && err_reason_sz > 0U) {
        snprintf(err_reason_out, err_reason_sz, "%s", reason ? reason : "Invalid request");
    }
    return false;
}

bool ble_bridge_config_update_cb(JsonObjectConst settings_in,
                                 JsonObject applied_out,
                                 bool persist,
                                 char *err_reason,
                                 size_t err_reason_sz)
{
    bool changed = false;
    bool req_rate = false;
    float req_rate_kbps = 0.0f;
    bool chg_bright = false;
    uint8_t new_bright = 80U;
    bool chg_vol = false;
    uint8_t new_vol = 40U;
    bool chg_serial = false;
    bool new_serial = false;
    bool chg_nmea = false;
    bool new_nmea = false;
    bool chg_rtcm = false;
    bool new_rtcm = false;
    bool chg_auto_off = false;

    if (!settings_lock(200U)) {
        snprintf(err_reason, err_reason_sz, "Settings lock timeout");
        return false;
    }

    if (settings_in["antenna_height_m"].is<float>()) {
        float v = settings_in["antenna_height_m"].as<float>();
        if (isfinite(v) && v >= 0.2f && v <= 5.0f) {
            current_settings.antenna_height_m = v;
            applied_out["antenna_height_m"] = v;
            changed = true;
        }
    }
    if (settings_in["antenna_spacing_m"].is<float>()) {
        float v = settings_in["antenna_spacing_m"].as<float>();
        if (isfinite(v) && v >= 0.2f && v <= 3.0f) {
            current_settings.antenna_spacing_m = v;
            applied_out["antenna_spacing_m"] = v;
            changed = true;
        }
    }
    if (settings_in["apply_lever_arm"].is<bool>()) {
        current_settings.apply_lever_arm = settings_in["apply_lever_arm"].as<bool>();
        applied_out["apply_lever_arm"] = current_settings.apply_lever_arm;
        changed = true;
    }
    if (settings_in["apply_lever_arm_on_calibrated_beam"].is<bool>()) {
        current_settings.apply_lever_arm_on_calibrated_beam =
            settings_in["apply_lever_arm_on_calibrated_beam"].as<bool>();
        applied_out["apply_lever_arm_on_calibrated_beam"] =
            current_settings.apply_lever_arm_on_calibrated_beam;
        changed = true;
    }
    if (settings_in["use_imperial_units"].is<bool>()) {
        current_settings.use_imperial_units = settings_in["use_imperial_units"].as<bool>();
        applied_out["use_imperial_units"] = current_settings.use_imperial_units;
        changed = true;
    }
    if (settings_in["brightness"].is<int>()) {
        int b = settings_in["brightness"].as<int>();
        if (b < 10) b = 10;
        if (b > 100) b = 100;
        new_bright = (uint8_t)b;
        chg_bright = true;
        applied_out["brightness"] = new_bright;
        changed = true;
    }
    if (settings_in["volume"].is<int>()) {
        int v = settings_in["volume"].as<int>();
        if (v < 0) v = 0;
        if (v > 100) v = 100;
        new_vol = (uint8_t)v;
        chg_vol = true;
        applied_out["volume"] = new_vol;
        changed = true;
    }
    if (settings_in["audio_nav_mode"].is<int>()) {
        int m = settings_in["audio_nav_mode"].as<int>();
        if (m >= AUDIO_NAV_BEEPS && m <= AUDIO_NAV_MUTE) {
            current_settings.audio_nav_mode = (uint8_t)m;
            applied_out["audio_nav_mode"] = current_settings.audio_nav_mode;
            changed = true;
        }
    }
    if (settings_in["survey_avg_seconds"].is<int>()) {
        int s = settings_in["survey_avg_seconds"].as<int>();
        if (s == 1 || s == 5 || s == 10 || s == 30) {
            current_settings.survey_avg_seconds = (uint8_t)s;
            applied_out["survey_avg_seconds"] = current_settings.survey_avg_seconds;
            changed = true;
        }
    }
    if (settings_in["survey_max_tilt_deg"].is<float>()) {
        float t = settings_in["survey_max_tilt_deg"].as<float>();
        if (isfinite(t) && t >= 0.0f && t <= 15.0f) {
            current_settings.survey_max_tilt_deg = t;
            applied_out["survey_max_tilt_deg"] = t;
            changed = true;
        }
    }
    if (settings_in["line_log_max_m"].is<float>()) {
        float l = settings_in["line_log_max_m"].as<float>();
        if (isfinite(l) && l >= 2.0f && l <= 500.0f) {
            current_settings.line_log_max_m = l;
            applied_out["line_log_max_m"] = l;
            changed = true;
        }
    }
    if (settings_in["line_audio_fade_m"].is<float>()) {
        float f = settings_in["line_audio_fade_m"].as<float>();
        if (isfinite(f) && f >= 0.0f && f <= 200.0f) {
            current_settings.line_audio_fade_m = f;
            applied_out["line_audio_fade_m"] = f;
            changed = true;
        }
    }
    if (settings_in["rtcm_source_mode"].is<const char *>()) {
        const char *m = settings_in["rtcm_source_mode"].as<const char *>();
        if (rtcm_arbiter_set_mode_from_str(m)) {
            applied_out["rtcm_source_mode"] = current_settings.rtcm_source_mode;
            changed = true;
        }
    }
    if (settings_in["lora_air_rate_bps"].is<uint32_t>()) {
        uint32_t bps = settings_in["lora_air_rate_bps"].as<uint32_t>();
        if (bps == 4800U || bps == 9600U || bps == 19200U) {
            req_rate      = true;
            req_rate_kbps = (float)bps / 1000.0f;
            applied_out["lora_air_rate_bps"] = bps;
            changed = true;
        }
    }
    if (settings_in["enable_serial_logging"].is<bool>()) {
        bool v = settings_in["enable_serial_logging"].as<bool>();
        current_settings.enable_serial_logging = v;
        applied_out["enable_serial_logging"] = v;
        chg_serial = true;
        new_serial = v;
        changed = true;
    }
    if (settings_in["enable_nmea_logging"].is<bool>()) {
        bool v = settings_in["enable_nmea_logging"].as<bool>();
        current_settings.enable_nmea_logging = v;
        applied_out["enable_nmea_logging"] = v;
        chg_nmea = true;
        new_nmea = v;
        changed = true;
    }
    if (settings_in["enable_rtcm_logging"].is<bool>()) {
        bool v = settings_in["enable_rtcm_logging"].as<bool>();
        current_settings.enable_rtcm_logging = v;
        applied_out["enable_rtcm_logging"] = v;
        chg_rtcm = true;
        new_rtcm = v;
        changed = true;
    }
    if (settings_in["enable_telemetry_logging"].is<bool>()) {
        current_settings.enable_telemetry_logging = settings_in["enable_telemetry_logging"].as<bool>();
        applied_out["enable_telemetry_logging"] = current_settings.enable_telemetry_logging;
        changed = true;
    }
    if (settings_in["enable_imu_logging"].is<bool>()) {
        current_settings.enable_imu_logging = settings_in["enable_imu_logging"].as<bool>();
        applied_out["enable_imu_logging"] = current_settings.enable_imu_logging;
        changed = true;
    }
    if (settings_in["enable_touch_logging"].is<bool>()) {
        current_settings.enable_touch_logging = settings_in["enable_touch_logging"].as<bool>();
        applied_out["enable_touch_logging"] = current_settings.enable_touch_logging;
        changed = true;
    }
    if (settings_in["auto_shutdown_battery_min"].is<int>()) {
        int m = settings_in["auto_shutdown_battery_min"].as<int>();
        if (m == 0 || m == 5 || m == 15 || m == 30) {
            current_settings.auto_shutdown_battery_min = (uint8_t)m;
            applied_out["auto_shutdown_battery_min"] = current_settings.auto_shutdown_battery_min;
            chg_auto_off = true;
            changed = true;
        }
    }
    settings_unlock();

    if (chg_serial) {
        if (new_serial) serial_logger_start();
        else            serial_logger_stop();
    }
    if (chg_nmea) {
        if (new_nmea) nmea_logger_start();
        else          nmea_logger_stop();
    }
    if (chg_rtcm) {
        if (new_rtcm) rtcm_logger_start();
        else          rtcm_logger_stop();
    }
    if (chg_auto_off) {
        rover_note_user_activity();
    }

    if (chg_bright) {
        if (ble_bridge_is_slave_dimmed()) {
            current_settings.brightness = new_bright;
        } else {
            set_rover_brightness(new_bright);
        }
    }
    if (chg_vol) {
        set_rover_volume(new_vol);
        if (ble_bridge_is_slave_dimmed() && fic_ble_companion_is_active()) {
            // Preserve slave audio mute unless follow mode was active
        }
    }
    if (req_rate) {
        (void)e220_request_air_rate_switch(req_rate_kbps);
    }

    if (!changed) {
        snprintf(err_reason, err_reason_sz, "No valid mirrored keys in update");
        return false;
    }

    if (persist) {
        mark_settings_dirty();
    }
    ble_bridge_sync_reflected_snapshot();
    ble_bridge_mark_ui_dirty(false);
    return true;
}

bool ble_bridge_handle_sensor_cal(const JsonDocument &doc,
                                    char *ack_json_out,
                                    size_t ack_json_sz,
                                    FicpErrCode_t *err_code_out,
                                    char *err_reason_out,
                                    size_t err_reason_sz)
{
    const char *act = doc["action"] | "";
    if (strcasecmp(act, "tare") == 0 || strcasecmp(act, "tare_level") == 0) {
        trigger_tare_pole_level();
    } else if (strcasecmp(act, "tare_reset") == 0 || strcasecmp(act, "reset_tare") == 0) {
        if (!settings_lock(50U)) {
            return fail_cfg_rpc(err_code_out, err_reason_out, err_reason_sz,
                                FICP_ERR_BUSY_LOCKED, "Settings lock timeout");
        }
        current_settings.pole_tilt_tare_pitch_deg = 0.0f;
        current_settings.pole_tilt_tare_roll_deg  = 0.0f;
        settings_unlock();
        mark_settings_dirty();
    } else if (strcasecmp(act, "mag_cal_start_or_finish") == 0 || strcasecmp(act, "mag_cal") == 0) {
        trigger_mag_cal_start_or_finish();
    } else if (strcasecmp(act, "mag_cal_cancel") == 0 || strcasecmp(act, "cancel") == 0) {
        trigger_mag_cal_cancel();
    } else {
        return fail_cfg_rpc(err_code_out, err_reason_out, err_reason_sz,
                            FICP_ERR_INVALID_PARAM, "Unknown sensor calibration action");
    }
    ble_bridge_mark_ui_dirty(false);
    ble_bridge_sync_reflected_snapshot();
    const bool has_tare = (fabsf(current_settings.pole_tilt_tare_pitch_deg) > 0.05f ||
                           fabsf(current_settings.pole_tilt_tare_roll_deg)  > 0.05f);
    if (ack_json_out && ack_json_sz > 0U) {
        snprintf(ack_json_out, ack_json_sz,
                 "{\"action\":\"%s\",\"mag_cal_active\":%s,\"level_tare_active\":%s}",
                 act,
                 rover_sensors_is_mag_cal_collecting() ? "true" : "false",
                 has_tare ? "true" : "false");
    }
    return true;
}

bool ble_bridge_handle_pole_geom_set(const JsonDocument &doc,
                                     char *ack_json_out,
                                     size_t ack_json_sz,
                                     FicpErrCode_t *err_code_out,
                                     char *err_reason_out,
                                     size_t err_reason_sz)
{
    if (!settings_lock(50U)) {
        return fail_cfg_rpc(err_code_out, err_reason_out, err_reason_sz,
                            FICP_ERR_BUSY_LOCKED, "Settings lock timeout");
    }
    bool changed = false;
    if (doc["antenna_height_m"].is<float>() || doc["antenna_height_m"].is<double>()) {
        float h = doc["antenna_height_m"].as<float>();
        if (h >= 0.0f && h <= 5.0f) {
            current_settings.antenna_height_m = h;
            changed = true;
        }
    }
    if (doc["antenna_spacing_m"].is<float>() || doc["antenna_spacing_m"].is<double>()) {
        float s = doc["antenna_spacing_m"].as<float>();
        if (s >= 0.2f && s <= 5.0f) {
            current_settings.antenna_spacing_m = s;
            changed = true;
        }
    }
    if (doc["line_log_max_m"].is<float>() || doc["line_log_max_m"].is<double>()) {
        float v = doc["line_log_max_m"].as<float>();
        if (v >= 2.0f && v <= 200.0f) {
            current_settings.line_log_max_m = v;
            changed = true;
        }
    }
    if (doc["line_audio_fade_m"].is<float>() || doc["line_audio_fade_m"].is<double>()) {
        float v = doc["line_audio_fade_m"].as<float>();
        if (v >= 1.0f && v <= 200.0f) {
            current_settings.line_audio_fade_m = v;
            changed = true;
        }
    }
    if (doc["apply_lever_arm"].is<bool>()) {
        current_settings.apply_lever_arm = doc["apply_lever_arm"].as<bool>();
        changed = true;
    }
    if (doc["apply_lever_arm_on_calibrated_beam"].is<bool>()) {
        current_settings.apply_lever_arm_on_calibrated_beam =
            doc["apply_lever_arm_on_calibrated_beam"].as<bool>();
        changed = true;
    }
    float out_h = current_settings.antenna_height_m;
    float out_s = current_settings.antenna_spacing_m;
    settings_unlock();

    if (!changed) {
        return fail_cfg_rpc(err_code_out, err_reason_out, err_reason_sz,
                            FICP_ERR_INVALID_PARAM, "No valid pole geometry fields provided");
    }
    mark_settings_dirty();
    ble_bridge_mark_ui_dirty(false);
    ble_bridge_sync_reflected_snapshot();
    if (ack_json_out && ack_json_sz > 0U) {
        snprintf(ack_json_out, ack_json_sz,
                 "{\"antenna_height_m\":%.3f,\"antenna_spacing_m\":%.3f}", out_h, out_s);
    }
    return true;
}
