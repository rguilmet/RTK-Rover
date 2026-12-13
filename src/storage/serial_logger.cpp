#define RTK_ROVER_NO_SERIAL_REDIRECT
#include "serial_logger.h"
#include "../../user_config.h"
#include <Field_Instrument_Core.h>
#include <Arduino.h>
#include <SD.h>
#include <SD_MMC.h>
#include <esp_heap_caps.h>
#include <esp_vfs_fat.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdarg.h>
#include <stdio.h>

extern bool sd_card_mounted;
extern bool sd_card_use_spi;

static const size_t kRoverLineBufCap = 320U;

static bool              s_log_inited           = false;
static bool              s_ts_pref              = true;
static char             *s_line_buf             = nullptr;
static size_t            s_line_len             = 0U;
static SemaphoreHandle_t s_line_mux             = nullptr;
static char              s_active_file_cache[80] = {0};

// Query the mounted /sdcard VFS directly; Arduino SD_MMC.totalBytes() hardcodes "0:" (reading FFat when mounted first).
extern "C" bool rover_sd_get_space_bytes(uint64_t *total_bytes_out, uint64_t *free_bytes_out)
{
    if (!sd_card_mounted) {
        return false;
    }
    uint64_t tot    = 0ULL;
    uint64_t free_b = 0ULL;
    if (esp_vfs_fat_info("/sdcard", &tot, &free_b) != ESP_OK || tot == 0ULL || free_b > tot) {
        return false;
    }
    if (total_bytes_out != nullptr) {
        *total_bytes_out = tot;
    }
    if (free_bytes_out != nullptr) {
        *free_bytes_out = free_b;
    }
    return true;
}

// Called by fic_log_sd.cpp while fs_mux is already held; never re-take fs_mux here.
static bool rover_sd_free_mb_cb(uint64_t *free_mb_out)
{
    if (free_mb_out == nullptr) {
        return false;
    }
    uint64_t free_b = 0ULL;
    if (!rover_sd_get_space_bytes(nullptr, &free_b)) {
        return false;
    }
    *free_mb_out = free_b / (1024ULL * 1024ULL);
    return true;
}

static void ensure_line_buf(void)
{
    if (s_line_mux == nullptr) {
        s_line_mux = xSemaphoreCreateRecursiveMutex();
    }
    if (s_line_buf == nullptr) {
        s_line_buf = (char *)heap_caps_malloc(kRoverLineBufCap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_line_buf == nullptr) {
            s_line_buf = (char *)malloc(kRoverLineBufCap);
        }
        if (s_line_buf != nullptr) {
            s_line_buf[0] = '\0';
        }
        s_line_len = 0U;
    }
}

extern "C" void serial_logger_early_init(void)
{
    if (s_log_inited) {
        return;
    }
    ensure_line_buf();
    fic_log_ctrl_attach_stream(&::Serial);

    FicLogCtrlCfg_t cfg = {};
    cfg.app_id            = ROVER_APP_ID;
    cfg.fw_ver            = ROVER_FW_SEMVER;
    cfg.board_name        = "ws35b";
    cfg.logs_dir          = "/logs";
    cfg.hist_ring_bytes   = 32768U;
    cfg.sd_ring_bytes     = 32768U;
    cfg.flush_interval_ms = 500U;
    cfg.capture_esp_log   = true;
    cfg.serial_level      = FIC_LVL_INFO;
    cfg.serial_mask       = FIC_CAT_MASK_ALL;
    cfg.sd_level          = FIC_LVL_INFO;
    cfg.sd_mask           = FIC_CAT_MASK_ALL;
    cfg.sd_free_mb_cb     = rover_sd_free_mb_cb;
    fic_log_ctrl_early_init(&cfg);

    fic_log_ctrl_set_cat_name(FIC_CAT_APP0, "GNSS");
    fic_log_ctrl_set_cat_name(FIC_CAT_APP1, "E220");
    fic_log_ctrl_set_cat_name(FIC_CAT_APP2, "NTRIP");
    fic_log_ctrl_set_cat_name(FIC_CAT_APP3, "RTK");
    fic_log_ctrl_set_cat_name(FIC_CAT_APP4, "SURVEY");
    fic_log_ctrl_set_cat_name(FIC_CAT_APP5, "BLE");

    s_log_inited = true;
}

SerialLoggerClass SerialLogger;

SerialLoggerClass::SerialLoggerClass() {}

void SerialLoggerClass::begin(unsigned long baud)
{
    ::Serial.begin(baud);
}

void SerialLoggerClass::end()
{
    ::Serial.end();
}

void SerialLoggerClass::setTxTimeoutMs(uint32_t timeout)
{
    ::Serial.setTxTimeoutMs(timeout);
}

int SerialLoggerClass::available()
{
    return ::Serial.available();
}

int SerialLoggerClass::read()
{
    return ::Serial.read();
}

int SerialLoggerClass::peek()
{
    return ::Serial.peek();
}

void SerialLoggerClass::flush()
{
    if (s_log_inited && s_line_buf != nullptr && s_line_mux != nullptr && !xPortInIsrContext()) {
        if (xSemaphoreTakeRecursive(s_line_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (s_line_len > 0U) {
                s_line_buf[s_line_len] = '\0';
                s_line_len = 0U;
                fic_log_ctrl_write_raw_line(s_line_buf);
            }
            xSemaphoreGiveRecursive(s_line_mux);
        }
    }
    ::Serial.flush();
    fic_log_ctrl_flush();
}

void SerialLoggerClass::setTimestampEnabled(bool enabled)
{
    s_ts_pref = enabled;
}

bool SerialLoggerClass::isTimestampEnabled() const
{
    return s_ts_pref;
}

size_t SerialLoggerClass::write(uint8_t c)
{
    return write(&c, 1U);
}

size_t SerialLoggerClass::write(const uint8_t *buffer, size_t size)
{
    if (!buffer || size == 0U) {
        return 0U;
    }
    if (!s_log_inited || s_line_buf == nullptr || s_line_mux == nullptr || xPortInIsrContext()) {
        return ::Serial.write(buffer, size);
    }
    if (xSemaphoreTakeRecursive(s_line_mux, pdMS_TO_TICKS(50)) != pdTRUE) {
        return ::Serial.write(buffer, size);
    }

    for (size_t i = 0U; i < size; i++) {
        char ch = (char)buffer[i];
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            if (s_line_len > 0U) {
                s_line_buf[s_line_len] = '\0';
                s_line_len = 0U;
                fic_log_ctrl_write_raw_line(s_line_buf);
            }
        } else {
            s_line_buf[s_line_len++] = ch;
            if (s_line_len >= (kRoverLineBufCap - 1U)) {
                s_line_buf[s_line_len] = '\0';
                s_line_len = 0U;
                fic_log_ctrl_write_raw_line(s_line_buf);
            }
        }
    }

    xSemaphoreGiveRecursive(s_line_mux);
    return size;
}

bool SerialLoggerClass::start()
{
    return serial_logger_start();
}

void SerialLoggerClass::stop()
{
    serial_logger_stop();
}

bool SerialLoggerClass::isActive() const
{
    return serial_logger_is_active();
}

void SerialLoggerClass::flushBuffer()
{
    serial_logger_flush();
}

const char *SerialLoggerClass::getCurrentFilename() const
{
    return serial_logger_get_current_filename();
}

uint32_t SerialLoggerClass::getBytesLogged() const
{
    return serial_logger_get_bytes_logged();
}

extern "C" bool serial_logger_start(void)
{
    if (!s_log_inited) {
        serial_logger_early_init();
    }
    if (!sd_card_mounted) {
        return false;
    }
    return fic_log_ctrl_activate_sd("/logs");
}

extern "C" void serial_logger_stop(void)
{
    fic_log_ctrl_deactivate_sd();
}

extern "C" bool serial_logger_is_active(void)
{
    FicLogStats_t st;
    fic_log_ctrl_get_stats(&st);
    return st.sd_active;
}

extern "C" void serial_logger_flush(void)
{
    fic_log_ctrl_flush();
}

extern "C" const char *serial_logger_get_current_filename(void)
{
    FicLogStats_t st;
    fic_log_ctrl_get_stats(&st);
    snprintf(s_active_file_cache, sizeof(s_active_file_cache), "%s", st.active_file);
    return s_active_file_cache;
}

extern "C" uint32_t serial_logger_get_bytes_logged(void)
{
    FicLogStats_t st;
    fic_log_ctrl_get_stats(&st);
    return st.bytes_logged;
}

extern "C" void serial_logger_set_timestamp_enabled(bool enabled)
{
    s_ts_pref = enabled;
}

extern "C" bool serial_logger_is_timestamp_enabled(void)
{
    return s_ts_pref;
}

extern "C" int rover_printf(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    int n = fic_log_ctrl_vwrite_raw(format, args);
    va_end(args);
    return n;
}
