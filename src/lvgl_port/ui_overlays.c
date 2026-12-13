#include "lvgl_ui_internal.h"
#include "../rover_power/rover_power.h"
#include "../ble_bridge/ble_bridge.h"
#include "../storage/route_logger.h"

static lv_obj_t *auto_off_modal     = NULL;
static lv_obj_t *auto_off_modal_lbl = NULL;
static lv_obj_t *low_batt_modal     = NULL;
static lv_obj_t *low_batt_modal_lbl = NULL;
static lv_obj_t *slave_hud_modal    = NULL;
static lv_obj_t *slave_hud_lbl      = NULL;
static lv_obj_t *rem_border_frame   = NULL;

static void auto_off_cancel_cb(lv_event_t *e)
{
    (void)e;
    rover_note_user_activity();
    play_rover_beep(1800, 40);
    if (auto_off_modal) {
        lv_obj_set_hidden(auto_off_modal, true);
    }
    if (current_settings.enable_touch_logging) {
        rover_printf("[POWER] Auto Power-Off countdown cancelled by user tap.\n");
    }
}

static void low_batt_dismiss_cb(lv_event_t *e)
{
    (void)e;
    rover_power_dismiss_low_batt_modal();
    play_rover_beep(1200, 30);
    if (low_batt_modal) {
        lv_obj_set_hidden(low_batt_modal, true);
    }
    if (current_settings.enable_touch_logging) {
        rover_printf("[POWER] Low-battery warning modal dismissed by user tap.\n");
    }
}

static void slave_reclaim_btn_cb(lv_event_t *e)
{
    (void)e;
    rover_note_user_activity();
    ble_bridge_reclaim_local();
    play_rover_beep(1800, 40);
    if (slave_hud_modal) {
        lv_obj_set_hidden(slave_hud_modal, true);
    }
    if (current_settings.enable_touch_logging) {
        rover_printf("[BLE] Local control reclaimed via HUD button.\n");
    }
}

void ui_overlays_create(void)
{
    // 4. Top-Layer 30-Second Auto Power-Off Warning Modal (hidden until active)
    auto_off_modal = lv_obj_create(lv_layer_top());
    lv_obj_set_size(auto_off_modal, ROVER_LCD_H_RES, ROVER_LCD_V_RES);
    lv_obj_align(auto_off_modal, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(auto_off_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(auto_off_modal, LV_OPA_70, 0);
    lv_obj_set_style_border_width(auto_off_modal, 0, 0);
    lv_obj_set_style_radius(auto_off_modal, 0, 0);
    lv_obj_set_style_pad_all(auto_off_modal, 0, 0);
    lv_obj_set_scrollbar_mode(auto_off_modal, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(auto_off_modal, false);
    lv_obj_set_clickable(auto_off_modal, true);
    lv_obj_add_event_cb(auto_off_modal, auto_off_cancel_cb, LV_EVENT_PRESSED, NULL);

    lv_obj_t *ao_card = lv_obj_create(auto_off_modal);
    lv_obj_set_size(ao_card, 296, 124);
    lv_obj_center(ao_card);
    lv_obj_set_style_bg_color(ao_card, lv_color_hex(0x7F1D1D), 0);
    lv_obj_set_style_border_color(ao_card, lv_color_hex(0xF59E0B), 0);
    lv_obj_set_style_border_width(ao_card, 3, 0);
    lv_obj_set_style_radius(ao_card, 10, 0);
    lv_obj_set_style_pad_all(ao_card, 10, 0);
    lv_obj_set_scrollbar_mode(ao_card, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(ao_card, false);
    lv_obj_set_clickable(ao_card, true);
    lv_obj_add_event_cb(ao_card, auto_off_cancel_cb, LV_EVENT_PRESSED, NULL);

    auto_off_modal_lbl = lv_label_create(ao_card);
    lv_obj_set_width(auto_off_modal_lbl, 272);
    lv_label_set_long_mode(auto_off_modal_lbl, LV_LABEL_LONG_WRAP);
    lv_label_set_text(auto_off_modal_lbl, "AUTO POWER-OFF IN 30s\n\nTAP ANYWHERE TO CANCEL");
    lv_obj_set_style_text_color(auto_off_modal_lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(auto_off_modal_lbl, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_align(auto_off_modal_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(auto_off_modal_lbl);

    lv_obj_set_hidden(auto_off_modal, true);

    // 5. Top-Layer Proactive Low-Battery (< 3.40V) Data-Loss Protection Modal
    low_batt_modal = lv_obj_create(lv_layer_top());
    lv_obj_set_size(low_batt_modal, ROVER_LCD_H_RES, ROVER_LCD_V_RES);
    lv_obj_align(low_batt_modal, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(low_batt_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(low_batt_modal, LV_OPA_70, 0);
    lv_obj_set_style_border_width(low_batt_modal, 0, 0);
    lv_obj_set_style_radius(low_batt_modal, 0, 0);
    lv_obj_set_style_pad_all(low_batt_modal, 0, 0);
    lv_obj_set_scrollbar_mode(low_batt_modal, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(low_batt_modal, false);
    lv_obj_set_clickable(low_batt_modal, true);
    lv_obj_add_event_cb(low_batt_modal, low_batt_dismiss_cb, LV_EVENT_PRESSED, NULL);

    lv_obj_t *lb_card = lv_obj_create(low_batt_modal);
    lv_obj_set_size(lb_card, 296, 144);
    lv_obj_center(lb_card);
    lv_obj_set_style_bg_color(lb_card, lv_color_hex(0x7F1D1D), 0);
    lv_obj_set_style_border_color(lb_card, lv_color_hex(0xEF4444), 0);
    lv_obj_set_style_border_width(lb_card, 3, 0);
    lv_obj_set_style_radius(lb_card, 10, 0);
    lv_obj_set_style_pad_all(lb_card, 10, 0);
    lv_obj_set_scrollbar_mode(lb_card, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(lb_card, false);
    lv_obj_set_clickable(lb_card, true);
    lv_obj_add_event_cb(lb_card, low_batt_dismiss_cb, LV_EVENT_PRESSED, NULL);

    low_batt_modal_lbl = lv_label_create(lb_card);
    lv_obj_set_width(low_batt_modal_lbl, 272);
    lv_label_set_long_mode(low_batt_modal_lbl, LV_LABEL_LONG_WRAP);
    lv_label_set_text(low_batt_modal_lbl, "LOW BATTERY (<3.40V)\nSD LOGS & SETTINGS SAVED\nPLUG USB OR SWAP BATTERY\nTAP TO DISMISS");
    lv_obj_set_style_text_color(low_batt_modal_lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(low_batt_modal_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_align(low_batt_modal_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(low_batt_modal_lbl);

    lv_obj_set_hidden(low_batt_modal, true);

    // 6. Top-Layer Companion Slave Mode Overlay w/ Instant [LOCAL CONTROL] Reclaim
    slave_hud_modal = lv_obj_create(lv_layer_top());
    lv_obj_set_size(slave_hud_modal, ROVER_LCD_H_RES, ROVER_LCD_V_RES);
    lv_obj_align(slave_hud_modal, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(slave_hud_modal, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(slave_hud_modal, LV_OPA_80, 0);
    lv_obj_set_style_border_width(slave_hud_modal, 0, 0);
    lv_obj_set_style_radius(slave_hud_modal, 0, 0);
    lv_obj_set_scrollbar_mode(slave_hud_modal, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(slave_hud_modal, false);

    lv_obj_t *sh_card = lv_obj_create(slave_hud_modal);
    lv_obj_set_size(sh_card, 288, 210);
    lv_obj_center(sh_card);
    lv_obj_set_style_bg_color(sh_card, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_border_color(sh_card, lv_color_hex(0x22D3EE), 0);
    lv_obj_set_style_border_width(sh_card, 2, 0);
    lv_obj_set_style_radius(sh_card, 12, 0);
    lv_obj_set_scrollbar_mode(sh_card, LV_SCROLLBAR_MODE_OFF);

    slave_hud_lbl = lv_label_create(sh_card);
    lv_obj_set_width(slave_hud_lbl, 260);
    lv_label_set_long_mode(slave_hud_lbl, LV_LABEL_LONG_WRAP);
    lv_label_set_text(slave_hud_lbl, "COMPANION SLAVE MODE\nControlled by Phone\nWait...");
    lv_obj_set_style_text_color(slave_hud_lbl, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_style_text_font(slave_hud_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_align(slave_hud_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(slave_hud_lbl, LV_ALIGN_TOP_MID, 0, 12);

    lv_obj_t *sh_btn = lv_button_create(sh_card);
    lv_obj_set_size(sh_btn, 224, 52);
    lv_obj_align(sh_btn, LV_ALIGN_BOTTOM_MID, 0, -10);
    lv_obj_set_style_bg_color(sh_btn, lv_color_hex(0x107C41), 0);
    lv_obj_set_style_radius(sh_btn, 8, 0);
    lv_obj_add_event_cb(sh_btn, slave_reclaim_btn_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *sh_btn_lbl = lv_label_create(sh_btn);
    lv_label_set_text(sh_btn_lbl, "LOCAL CONTROL");
    lv_obj_set_style_text_font(sh_btn_lbl, &lv_font_montserrat_16, 0);
    lv_obj_center(sh_btn_lbl);

    lv_obj_set_hidden(slave_hud_modal, true);

    // 7. Top-layer non-clickable 2 px magenta perimeter frame when HTTP remote control is armed
    rem_border_frame = lv_obj_create(lv_layer_top());
    lv_obj_set_pos(rem_border_frame, 0, 0);
    lv_obj_set_size(rem_border_frame, ROVER_LCD_H_RES, ROVER_LCD_V_RES);
    lv_obj_set_style_bg_opa(rem_border_frame, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_color(rem_border_frame, lv_color_hex(0xE040FB), 0);
    lv_obj_set_style_border_width(rem_border_frame, 2, 0);
    lv_obj_set_style_radius(rem_border_frame, 0, 0);
    lv_obj_set_style_pad_all(rem_border_frame, 0, 0);
    lv_obj_set_clickable(rem_border_frame, false);
    lv_obj_set_scrollable(rem_border_frame, false);
    lv_obj_set_hidden(rem_border_frame, true);
}

void ui_overlays_set_rem_border_visible(bool visible)
{
    if (rem_border_frame) {
        lv_obj_set_hidden(rem_border_frame, !visible);
    }
}

void ui_overlays_update(const RoverUIData_t *d, char *buf, size_t buf_sz)
{
    if (!d || !auto_off_modal || !auto_off_modal_lbl) return;

    if (d->auto_off_countdown_s > 0) {
        snprintf(buf, buf_sz, "AUTO POWER-OFF IN %us\n\nTAP ANYWHERE TO CANCEL",
                 (unsigned int)d->auto_off_countdown_s);
        lv_label_set_text(auto_off_modal_lbl, buf);
        lv_obj_set_hidden(auto_off_modal, false);
        if (low_batt_modal)  lv_obj_set_hidden(low_batt_modal, true);
        if (slave_hud_modal) lv_obj_set_hidden(slave_hud_modal, true);
    } else {
        lv_obj_set_hidden(auto_off_modal, true);
        const bool show_low_batt = (low_batt_modal && low_batt_modal_lbl &&
                                    d->low_batt_warning && rover_power_should_show_low_batt_modal());
        if (show_low_batt) {
            snprintf(buf, buf_sz,
                     "LOW BATTERY (%.2fV / %u%%)\n%s\nPLUG USB OR SWAP BATTERY\nTAP TO DISMISS",
                     d->battery_voltage,
                     (unsigned int)d->battery_percent,
                     d->low_batt_logs_flushed ? "SD LOGS & SETTINGS SAVED" : "FLUSHING SD LOGS...");
            lv_label_set_text(low_batt_modal_lbl, buf);
            lv_obj_set_hidden(low_batt_modal, false);
            if (slave_hud_modal) lv_obj_set_hidden(slave_hud_modal, true);
        } else {
            if (low_batt_modal) lv_obj_set_hidden(low_batt_modal, true);
            if (slave_hud_modal && slave_hud_lbl) {
                if (ble_bridge_is_slave_dimmed()) {
                    const char *fx = (d->fix_type == GNSS_FIX_RTK_FIXED) ? "RTK FIX" :
                                     (d->fix_type == GNSS_FIX_RTK_FLOAT) ? "RTK FLT" :
                                     (d->fix_type == GNSS_FIX_DGPS)      ? "DGPS" :
                                     (d->fix_type == GNSS_FIX_SINGLE)    ? "SINGLE" : "NO FIX";
                    snprintf(buf, buf_sz,
                             "COMPANION SLAVE MODE\n%s | SV:%u\n%s\nTap button to reclaim control",
                             fx, (unsigned)d->num_sats,
                             route_logger_is_active() ? "REC: ON" : "REC: OFF");
                    rover_label_set_text_if_changed(slave_hud_lbl, buf);
                    lv_obj_set_hidden(slave_hud_modal, false);
                } else {
                    lv_obj_set_hidden(slave_hud_modal, true);
                }
            }
        }
    }
}
