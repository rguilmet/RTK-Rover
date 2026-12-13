#include "lvgl_ui_internal.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "../storage/route_logger.h"

// =========================================================================
// Tile 0: Main Guidance / Pin Seeker Widgets (Hybrid Navigation)
// =========================================================================
lv_obj_t *t0_target_lbl      = NULL;
lv_obj_t *t0_notes_lbl       = NULL;
lv_obj_t *t0_rec_btn         = NULL;
lv_obj_t *t0_rec_btn_lbl     = NULL;

// Navigation Canvas (304x276)
lv_obj_t *t0_nav_canvas      = NULL;
lv_obj_t *t0_mode_badge      = NULL;
lv_obj_t *t0_hdg_hud_lbl     = NULL;
lv_obj_t *t0_tgt_hdg_lbl     = NULL;
lv_obj_t *t0_cross_h         = NULL;
lv_obj_t *t0_cross_v         = NULL;
lv_obj_t *t0_bullseye_ring1  = NULL;
lv_obj_t *t0_bullseye_ring2  = NULL;
lv_obj_t *t0_bullseye_center = NULL;
lv_obj_t *t0_beam_arrow      = NULL;
lv_obj_t *t0_target_icon     = NULL;
lv_obj_t *t0_rover_icon      = NULL;
lv_obj_t *t0_lbl_pt_a        = NULL;
lv_obj_t *t0_lbl_pt_b        = NULL;
lv_obj_t *t0_lbl_pt_r        = NULL;
lv_obj_t *t0_grid_v[T0_GRID_V_LINES] = {0};
lv_obj_t *t0_log_lbl_inner   = NULL;
lv_obj_t *t0_log_lbl_outer   = NULL;
lv_obj_t *t0_anchor_btn      = NULL;
lv_obj_t *t0_anchor_btn_lbl  = NULL;

lv_obj_t *t0_chev_left[3]    = {0};
lv_obj_t *t0_chev_right[3]   = {0};
lv_obj_t *t0_ontrack_bar_l   = NULL;
lv_obj_t *t0_ontrack_bar_r   = NULL;

lv_obj_t *t0_dist_lbl        = NULL;
lv_obj_t *t0_offsets_lbl     = NULL;

// Unified Guidance Triangle & Line Overlays
lv_obj_t *t0_line_baseline   = NULL;
lv_obj_t *t0_line_ext_top    = NULL;
lv_obj_t *t0_line_ext_bot    = NULL;
lv_obj_t *t0_line_tie        = NULL;
lv_obj_t *t0_line_hyp        = NULL;
lv_obj_t *t0_line_arrow      = NULL;
lv_obj_t *t0_line_pt_a       = NULL;
lv_obj_t *t0_line_chord      = NULL;

uint8_t s_tile0_nav_mode = 0; // 0 = Unified Guidance (Log-Triangle + Auto-Bullseye), 1 = Map View
static volatile int8_t s_pending_nav_mode    = -2; // -2=none, -1=toggle, 0=GUIDANCE, 1=MAP
static volatile int8_t s_pending_anchor_mode = -2; // -2=none, -1=toggle, 0=DEED, 1=HERE

uint8_t rover_get_tile0_nav_mode(void)
{
    return s_tile0_nav_mode;
}

static void sync_anchor_button_visuals(void)
{
    if (!t0_anchor_btn || !t0_anchor_btn_lbl) return;
    bool direct = waypoint_guidance_is_direct_mode();
    const char *want_txt = direct ? "A: HERE" : "A: DEED";
    const char *cur_txt = lv_label_get_text(t0_anchor_btn_lbl);
    if (!cur_txt || strcmp(cur_txt, want_txt) != 0) {
        lv_label_set_text(t0_anchor_btn_lbl, want_txt);
    }
    lv_obj_set_style_bg_color(t0_anchor_btn, direct ? COLOR_BTN_WIFI_AP : COLOR_UNIT_SI_TEAL, 0);
}

static void t0_mode_toggle_cb(lv_event_t *e)
{
    (void)e;
    play_rover_beep(1600, 25);
    s_tile0_nav_mode = (s_tile0_nav_mode + 1) % 2;
    update_t0_target_label();
    if (current_settings.enable_touch_logging) {
        rover_printf("[TOUCH BTN] Tile 0 Nav Mode -> %s\n",
                     (s_tile0_nav_mode == 1) ? "MAP VIEW" : "GUIDANCE");
    }
}

static void t0_anchor_toggle_cb(lv_event_t *e)
{
    (void)e;
    play_rover_beep(1650, 25);
    double cur_lat = s_has_last_ui_data ? s_last_ui_data.tip_lat : 0.0;
    double cur_lon = s_has_last_ui_data ? s_last_ui_data.tip_lon : 0.0;
    if (g_waypoint_count <= 1) {
        waypoint_guidance_reanchor_here(cur_lat, cur_lon);
    } else {
        waypoint_guidance_set_direct_mode(!waypoint_guidance_is_direct_mode(), cur_lat, cur_lon);
    }
    update_t0_target_label();
    if (current_settings.enable_touch_logging) {
        rover_printf("[TOUCH BTN] Start Anchor A -> %s\n",
                     waypoint_guidance_is_direct_mode() ? "HERE (DIRECT)" : "DEED");
    }
}

static void t0_target_lbl_cb(lv_event_t *e)
{
    (void)e;
    if (waypoint_guidance_is_direct_mode()) {
        play_rover_beep(1700, 25);
        double cur_lat = s_has_last_ui_data ? s_last_ui_data.tip_lat : 0.0;
        double cur_lon = s_has_last_ui_data ? s_last_ui_data.tip_lon : 0.0;
        waypoint_guidance_reanchor_here(cur_lat, cur_lon);
        update_t0_target_label();
        if (current_settings.enable_touch_logging) {
            rover_printf("[TOUCH BTN] Direct Anchor A Re-Anchored to HERE\n");
        }
    } else if (g_waypoint_count >= 2) {
        play_rover_beep(1700, 25);
        waypoint_line_stakeout_swap();
        update_t0_target_label();
        if (current_settings.enable_touch_logging) {
            rover_printf("[TOUCH BTN] Guidance Segment A<->B Swapped\n");
        }
    }
}

static uint8_t apply_tile0_nav_mode_locked(int mode_arg)
{
    s_tile0_nav_mode = (mode_arg == 0 || mode_arg == 1)
                           ? (uint8_t)mode_arg
                           : (uint8_t)((s_tile0_nav_mode + 1U) % 2U);
    update_t0_target_label();
    return s_tile0_nav_mode;
}

static bool apply_tile0_anchor_mode_locked(int mode_arg)
{
    double cur_lat = s_has_last_ui_data ? s_last_ui_data.tip_lat : 0.0;
    double cur_lon = s_has_last_ui_data ? s_last_ui_data.tip_lon : 0.0;
    if (mode_arg == 0) {
        waypoint_guidance_set_direct_mode(false, cur_lat, cur_lon);
    } else if (g_waypoint_count <= 1) {
        waypoint_guidance_reanchor_here(cur_lat, cur_lon);
    } else if (mode_arg == 1) {
        waypoint_guidance_set_direct_mode(true, cur_lat, cur_lon);
    } else {
        waypoint_guidance_set_direct_mode(!waypoint_guidance_is_direct_mode(), cur_lat, cur_lon);
    }
    update_t0_target_label();
    return waypoint_guidance_is_direct_mode();
}

void ui_tile0_drain_pending_actions(void)
{
    int8_t nav_req = s_pending_nav_mode;
    if (nav_req >= -1) {
        (void)apply_tile0_nav_mode_locked((int)nav_req);
        s_pending_nav_mode = -2;
    }
    int8_t anc_req = s_pending_anchor_mode;
    if (anc_req >= -1) {
        (void)apply_tile0_anchor_mode_locked((int)anc_req);
        s_pending_anchor_mode = -2;
    }
}

uint8_t rover_set_tile0_nav_mode(int mode_arg)
{
    if (rover_lvgl_lock(30)) {
        uint8_t out_mode = apply_tile0_nav_mode_locked(mode_arg);
        rover_lvgl_unlock();
        return out_mode;
    }
    s_pending_nav_mode = (mode_arg == 0 || mode_arg == 1) ? (int8_t)mode_arg : (int8_t)-1;
    for (int i = 0; i < 20 && s_pending_nav_mode >= -1; i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return s_tile0_nav_mode;
}

bool rover_set_tile0_anchor_mode(int mode_arg)
{
    if (rover_lvgl_lock(30)) {
        bool direct = apply_tile0_anchor_mode_locked(mode_arg);
        rover_lvgl_unlock();
        return direct;
    }
    s_pending_anchor_mode = (mode_arg == 0 || mode_arg == 1) ? (int8_t)mode_arg : (int8_t)-1;
    for (int i = 0; i < 20 && s_pending_anchor_mode >= -1; i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return waypoint_guidance_is_direct_mode();
}

void update_t0_target_label(void)
{
    sync_anchor_button_visuals();

    double cur_lat = s_has_last_ui_data ? s_last_ui_data.tip_lat : 0.0;
    double cur_lon = s_has_last_ui_data ? s_last_ui_data.tip_lon : 0.0;
    ActiveGuidanceSegment_t seg;
    bool has_seg = waypoint_guidance_get_segment(cur_lat, cur_lon, &seg);

    if (has_seg) {
        if (t0_target_lbl) {
            char buf[96];
            snprintf(buf, sizeof(buf), "%s -> %s [%s]",
                     seg.label_a, seg.label_b, seg.is_direct_here ? "SET A" : "SWAP");
            const char *cur = lv_label_get_text(t0_target_lbl);
            if (!cur || strcmp(cur, buf) != 0) {
                lv_label_set_text(t0_target_lbl, buf);
            }
        }
        if (t0_notes_lbl) {
            char nbuf[160];
            if (s_tile0_nav_mode == 1) {
                snprintf(nbuf, sizeof(nbuf), "SEG: %s -> %s | Pts: %d",
                         seg.label_a, seg.label_b, g_waypoint_count);
            } else {
                NavLineStakeout_t stakeout;
                nav_compute_line_stakeout(0, 0, seg.lat_a, seg.lon_a, seg.lat_b, seg.lon_b, &stakeout);
                char qbrg[32], len_str[24], log_span_str[24];
                nav_format_quadrant_bearing(stakeout.line_bearing_deg, qbrg, sizeof(qbrg));
                nav_format_distance(stakeout.total_length_m, len_str, sizeof(len_str));
                float d_max = current_settings.line_log_max_m;
                if (d_max < 2.0f) d_max = 50.0f;
                nav_format_distance((double)d_max, log_span_str, sizeof(log_span_str));
                snprintf(nbuf, sizeof(nbuf), "%s: %s (%.1f deg) | %s | Log: %s",
                         seg.is_direct_here ? "Direct" : "Deed",
                         qbrg, stakeout.line_bearing_deg, len_str, log_span_str);
            }
            rover_label_set_text_if_changed(t0_notes_lbl, nbuf);
        }
    } else if (seg.label_b[0] != '\0') {
        if (t0_target_lbl) {
            char buf[96];
            snprintf(buf, sizeof(buf), "HERE -> %s [SET A]", seg.label_b);
            rover_label_set_text_if_changed(t0_target_lbl, buf);
        }
        if (t0_notes_lbl) {
            const char *new_notes = seg.notes_b[0] ? seg.notes_b : "Waiting for GNSS Fix to Anchor A...";
            rover_label_set_text_if_changed(t0_notes_lbl, new_notes);
        }
    } else {
        if (t0_target_lbl) {
            rover_label_set_text_if_changed(t0_target_lbl, "No Target (0/0)");
        }
        if (t0_notes_lbl) {
            rover_label_set_text_if_changed(t0_notes_lbl, "---");
        }
    }

    refresh_t0_guidance_readout_immediately();
}

// Recompute and update Tile 0 guidance readouts on the exact same LVGL frame as a button tap
// so distance, bearing, steering, and station/offset snap simultaneously with the segment change.
void refresh_t0_guidance_readout_immediately(void)
{
    if (!s_has_last_ui_data) return;

    char buf[128];
    ActiveGuidanceSegment_t seg;
    bool has_seg = waypoint_guidance_get_segment(s_last_ui_data.tip_lat, s_last_ui_data.tip_lon, &seg);

    WaypointRecord_t active_wp;
    bool has_wp = waypoint_get_active(&active_wp);

    double dist_b_m = 0.0;
    float brg_b_deg = 0.0f, rel_b_deg = 0.0f, dn_b_m = 0.0f, de_b_m = 0.0f;
    if (has_seg) {
        nav_compute_target_guidance(s_last_ui_data.tip_lat,
                                    s_last_ui_data.tip_lon,
                                    s_last_ui_data.heading_valid ? s_last_ui_data.true_heading_deg : 0.0f,
                                    seg.lat_b,
                                    seg.lon_b,
                                    &dist_b_m, &brg_b_deg, &rel_b_deg, &dn_b_m, &de_b_m);
    } else if (has_wp) {
        nav_compute_target_guidance(s_last_ui_data.tip_lat,
                                    s_last_ui_data.tip_lon,
                                    s_last_ui_data.heading_valid ? s_last_ui_data.true_heading_deg : 0.0f,
                                    active_wp.latitude,
                                    active_wp.longitude,
                                    &dist_b_m, &brg_b_deg, &rel_b_deg, &dn_b_m, &de_b_m);
    }

    if (t0_tgt_hdg_lbl) {
        if (has_seg || has_wp) {
            snprintf(buf, sizeof(buf), "B: %05.1f", brg_b_deg);
            rover_label_set_text_if_changed(t0_tgt_hdg_lbl, buf);
            if ((s_last_ui_data.heading_valid && fabsf(rel_b_deg) <= current_settings.line_arrow_green_deg) ||
                (dist_b_m <= 0.05)) {
                lv_obj_set_style_text_color(t0_tgt_hdg_lbl, lv_color_hex(0x00FF88), 0);
            } else if (s_last_ui_data.heading_valid && fabsf(rel_b_deg) <= current_settings.line_arrow_amber_deg) {
                lv_obj_set_style_text_color(t0_tgt_hdg_lbl, lv_color_hex(0xFFB800), 0);
            } else {
                lv_obj_set_style_text_color(t0_tgt_hdg_lbl, lv_color_hex(0xFFFFFF), 0);
            }
        } else {
            rover_label_set_text_if_changed(t0_tgt_hdg_lbl, "B: ---.-");
            lv_obj_set_style_text_color(t0_tgt_hdg_lbl, lv_color_hex(0xFFFFFF), 0);
        }
    }

    if (s_tile0_nav_mode == 1) {
        char dist_str[24];
        nav_format_distance(dist_b_m, dist_str, sizeof(dist_str));
        if (t0_dist_lbl) {
            lv_obj_set_style_text_font(t0_dist_lbl, &lv_font_montserrat_16, 0);
            if (has_seg || has_wp) {
                snprintf(buf, sizeof(buf), "%s @ %05.1f deg", dist_str, brg_b_deg);
            } else {
                snprintf(buf, sizeof(buf), "--- m @ --- deg");
            }
            rover_label_set_text_if_changed(t0_dist_lbl, buf);
            lv_obj_set_style_text_color(t0_dist_lbl, lv_color_hex(0x10B981), 0);
        }
    } else if (has_seg) {
        NavLineStakeout_t stakeout;
        nav_compute_line_stakeout(s_last_ui_data.tip_lat, s_last_ui_data.tip_lon,
                                  seg.lat_a, seg.lon_a,
                                  seg.lat_b, seg.lon_b,
                                  &stakeout);
        bool on_line = (fabs(stakeout.offset_m) <= 0.02);
        char off_val_str[24], dist_b_str[24];
        nav_format_distance(fabs(stakeout.offset_m), off_val_str, sizeof(off_val_str));
        nav_format_distance(dist_b_m, dist_b_str, sizeof(dist_b_str));

        if (t0_dist_lbl) {
            lv_obj_set_style_text_font(t0_dist_lbl, &lv_font_montserrat_16, 0);
            if (on_line) {
                snprintf(buf, sizeof(buf), "[OK] ON LINE | B: %s", dist_b_str);
                lv_obj_set_style_text_color(t0_dist_lbl, lv_color_hex(0x00FF88), 0);
            } else if (stakeout.offset_m < 0.0) {
                snprintf(buf, sizeof(buf), "%s LEFT | B: %s", off_val_str, dist_b_str);
                lv_obj_set_style_text_color(t0_dist_lbl, lv_color_hex(0xF59E0B), 0);
            } else {
                snprintf(buf, sizeof(buf), "%s RIGHT | B: %s", off_val_str, dist_b_str);
                lv_obj_set_style_text_color(t0_dist_lbl, lv_color_hex(0xF59E0B), 0);
            }
            rover_label_set_text_if_changed(t0_dist_lbl, buf);
        }
        if (t0_offsets_lbl) {
            nav_format_along_line(stakeout.station_m, stakeout.pct_complete, stakeout.remaining_m, buf, sizeof(buf));
            rover_label_set_text_if_changed(t0_offsets_lbl, buf);
        }
    }
}

static void prev_wp_btn_cb(lv_event_t *e)
{
    (void)e;
    play_rover_beep(1500, 20);
    waypoint_select_prev();
    update_t0_target_label();
    if (current_settings.enable_touch_logging) {
        rover_printf("[TOUCH BTN] Waypoint '<' clicked -> Target idx: %d/%d\n",
                     g_active_waypoint_idx + 1, g_waypoint_count);
    }
}

static void next_wp_btn_cb(lv_event_t *e)
{
    (void)e;
    play_rover_beep(1500, 20);
    waypoint_select_next();
    update_t0_target_label();
    if (current_settings.enable_touch_logging) {
        rover_printf("[TOUCH BTN] Waypoint '>' clicked -> Target idx: %d/%d\n",
                     g_active_waypoint_idx + 1, g_waypoint_count);
    }
}

static void route_toggle_btn_cb(lv_event_t *e)
{
    (void)e;
    if (route_logger_is_active()) {
        route_logger_stop();
        play_rover_beep(1200, 30);
    } else {
        route_logger_start();
        play_rover_beep(1800, 40);
    }
    update_all_control_buttons();
    if (current_settings.enable_touch_logging) {
        rover_printf("[TOUCH BTN] Route REC clicked -> %s\n",
                     route_logger_is_active() ? "RECORDING (ON)" : "STOPPED (OFF)");
    }
}

void ui_tile0_create(lv_obj_t *parent)
{
    lv_obj_set_style_pad_all(parent, 0, 0);
    lv_obj_set_scrollable(parent, false);

    // =====================================================================
    // TILE 0: Pin Seeker & Guidance (Hybrid Navigation Canvas)
    // =====================================================================
    // Target selector row (compacted to y = 3 since coordinates are now in persistent header)
    lv_obj_t *btn_prev = lv_button_create(parent);
    lv_obj_set_size(btn_prev, 44, 28);
    lv_obj_align(btn_prev, LV_ALIGN_TOP_LEFT, 6, 3);
    lv_obj_set_ext_click_area(btn_prev, 12);
    lv_obj_add_event_cb(btn_prev, prev_wp_btn_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_t *lbl_prev = lv_label_create(btn_prev);
    lv_label_set_text(lbl_prev, LV_SYMBOL_LEFT);
    lv_obj_center(lbl_prev);

    t0_target_lbl = lv_label_create(parent);
    lv_obj_set_style_text_color(t0_target_lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(t0_target_lbl, &lv_font_montserrat_16, 0);
    lv_obj_set_width(t0_target_lbl, 216);
    lv_label_set_long_mode(t0_target_lbl, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(t0_target_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(t0_target_lbl, LV_ALIGN_TOP_MID, 0, 6);
    lv_obj_set_clickable(t0_target_lbl, true);
    lv_obj_set_ext_click_area(t0_target_lbl, 8);
    lv_obj_add_event_cb(t0_target_lbl, t0_target_lbl_cb, LV_EVENT_PRESSED, NULL);

    WaypointRecord_t init_wp;
    if (waypoint_get_active(&init_wp)) {
        char buf[64];
        snprintf(buf, sizeof(buf), "%s (%d/%d)",
                 init_wp.label, g_active_waypoint_idx + 1, g_waypoint_count);
        lv_label_set_text(t0_target_lbl, buf);
    } else {
        lv_label_set_text(t0_target_lbl, "No Target (0/0)");
    }

    lv_obj_t *btn_next = lv_button_create(parent);
    lv_obj_set_size(btn_next, 44, 28);
    lv_obj_align(btn_next, LV_ALIGN_TOP_RIGHT, -6, 3);
    lv_obj_set_ext_click_area(btn_next, 12);
    lv_obj_add_event_cb(btn_next, next_wp_btn_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_t *lbl_next = lv_label_create(btn_next);
    lv_label_set_text(lbl_next, LV_SYMBOL_RIGHT);
    lv_obj_center(lbl_next);

    // Consolidated Deed / Line marquee row (circular marquee autoscroll when text exceeds width)
    t0_notes_lbl = lv_label_create(parent);
    lv_label_set_long_mode(t0_notes_lbl, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_obj_set_width(t0_notes_lbl, 308);
    lv_obj_set_style_text_align(t0_notes_lbl, LV_TEXT_ALIGN_CENTER, 0);
    if (waypoint_get_active(&init_wp)) {
        lv_label_set_text(t0_notes_lbl, init_wp.notes[0] ? init_wp.notes : "---");
    } else {
        lv_label_set_text(t0_notes_lbl, "---");
    }
    lv_obj_set_style_text_color(t0_notes_lbl, lv_color_hex(0x94A3B8), 0);
    lv_obj_set_style_text_font(t0_notes_lbl, &lv_font_montserrat_12, 0);
    lv_obj_align(t0_notes_lbl, LV_ALIGN_TOP_MID, 0, 33);

    // Expanded Navigation Canvas (304x276)
    t0_nav_canvas = lv_obj_create(parent);
    lv_obj_set_size(t0_nav_canvas, T0_CANVAS_W, T0_CANVAS_H);
    lv_obj_align(t0_nav_canvas, LV_ALIGN_TOP_MID, 0, 50);
    lv_obj_set_style_radius(t0_nav_canvas, 8, 0);
    lv_obj_set_style_bg_color(t0_nav_canvas, lv_color_hex(0x13191E), 0);
    lv_obj_set_style_border_color(t0_nav_canvas, lv_color_hex(0x283B47), 0);
    lv_obj_set_style_border_width(t0_nav_canvas, 2, 0);
    lv_obj_set_scrollbar_mode(t0_nav_canvas, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(t0_nav_canvas, false);
    lv_obj_set_style_pad_all(t0_nav_canvas, 0, 0);
    lv_obj_set_clickable(t0_nav_canvas, true);
    lv_obj_add_event_cb(t0_nav_canvas, t0_canvas_drag_cb, LV_EVENT_ALL, NULL);

    // Single-Row Top HUD: [GUIDANCE] flush-left | H: P: centered | B: flush-right
    t0_mode_badge = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_mode_badge, "GUIDANCE");
    lv_obj_set_style_text_font(t0_mode_badge, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_mode_badge, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_color(t0_mode_badge, COLOR_UNIT_SI_TEAL, 0);
    lv_obj_set_style_bg_opa(t0_mode_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_hor(t0_mode_badge, 5, 0);
    lv_obj_set_style_pad_ver(t0_mode_badge, 2, 0);
    lv_obj_set_style_radius(t0_mode_badge, 4, 0);
    lv_obj_align(t0_mode_badge, LV_ALIGN_TOP_LEFT, 6, 6);
    lv_obj_set_clickable(t0_mode_badge, true);
    lv_obj_set_ext_click_area(t0_mode_badge, 8);
    lv_obj_add_event_cb(t0_mode_badge, t0_mode_toggle_cb, LV_EVENT_PRESSED, NULL);

    t0_hdg_hud_lbl = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_hdg_hud_lbl, "H:---.- P:--.-");
    lv_obj_set_style_text_font(t0_hdg_hud_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_hdg_hud_lbl, lv_color_hex(0x38BDF8), 0);
    lv_obj_align(t0_hdg_hud_lbl, LV_ALIGN_TOP_MID, 12, 8);

    t0_tgt_hdg_lbl = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_tgt_hdg_lbl, "B: ---.-");
    lv_obj_set_style_text_font(t0_tgt_hdg_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_tgt_hdg_lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(t0_tgt_hdg_lbl, LV_ALIGN_TOP_RIGHT, -6, 8);

    // 1. Symmetric Log-X Reference Grid Ticks & Labels
    int16_t v_positions[T0_GRID_V_LINES] = {79, 120, 184, 225};
    for (int i = 0; i < T0_GRID_V_LINES; i++) {
        t0_grid_v[i] = lv_obj_create(t0_nav_canvas);
        lv_obj_set_size(t0_grid_v[i], 1, 184);
        lv_obj_set_style_bg_color(t0_grid_v[i], lv_color_hex(0x385266), 0);
        lv_obj_set_style_border_width(t0_grid_v[i], 0, 0);
        lv_obj_align(t0_grid_v[i], LV_ALIGN_TOP_LEFT, v_positions[i], 36);
    }

    t0_log_lbl_inner = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_log_lbl_inner, "1m");
    lv_obj_set_width(t0_log_lbl_inner, 28);
    lv_obj_set_style_text_align(t0_log_lbl_inner, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(t0_log_lbl_inner, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_log_lbl_inner, lv_color_hex(0x94A3B8), 0);
    lv_obj_align(t0_log_lbl_inner, LV_ALIGN_TOP_LEFT, 184 - 14, 222);

    t0_log_lbl_outer = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_log_lbl_outer, "10m");
    lv_obj_set_width(t0_log_lbl_outer, 32);
    lv_obj_set_style_text_align(t0_log_lbl_outer, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(t0_log_lbl_outer, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_log_lbl_outer, lv_color_hex(0x94A3B8), 0);
    lv_obj_align(t0_log_lbl_outer, LV_ALIGN_TOP_LEFT, 225 - 16, 222);

    // 2. Bullseye Crosshairs, Concentric Rings & Property Chord (Sub-view A < 5m)
    t0_cross_h = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_cross_h, 210, 1);
    lv_obj_set_style_bg_color(t0_cross_h, lv_color_hex(0x324B5E), 0);
    lv_obj_set_style_border_width(t0_cross_h, 0, 0);
    lv_obj_center(t0_cross_h);

    t0_cross_v = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_cross_v, 1, 180);
    lv_obj_set_style_bg_color(t0_cross_v, lv_color_hex(0x324B5E), 0);
    lv_obj_set_style_border_width(t0_cross_v, 0, 0);
    lv_obj_center(t0_cross_v);

    t0_bullseye_ring1 = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_bullseye_ring1, 180, 180);
    lv_obj_center(t0_bullseye_ring1);
    lv_obj_set_style_radius(t0_bullseye_ring1, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(t0_bullseye_ring1, 0, 0);
    lv_obj_set_style_border_color(t0_bullseye_ring1, lv_color_hex(0x385266), 0);
    lv_obj_set_style_border_width(t0_bullseye_ring1, 1, 0);

    t0_bullseye_ring2 = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_bullseye_ring2, 54, 54);
    lv_obj_center(t0_bullseye_ring2);
    lv_obj_set_style_radius(t0_bullseye_ring2, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(t0_bullseye_ring2, 0, 0);
    lv_obj_set_style_border_color(t0_bullseye_ring2, lv_color_hex(0x486980), 0);
    lv_obj_set_style_border_width(t0_bullseye_ring2, 1, 0);

    t0_bullseye_center = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_bullseye_center, 14, 14);
    lv_obj_center(t0_bullseye_center);
    lv_obj_set_style_radius(t0_bullseye_center, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(t0_bullseye_center, lv_color_hex(0xFF0055), 0);
    lv_obj_set_style_border_color(t0_bullseye_center, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(t0_bullseye_center, 2, 0);

    t0_line_chord = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_line_chord, lv_color_hex(0x00D8FF), 0);
    lv_obj_set_style_line_width(t0_line_chord, 2, 0);
    lv_obj_set_hidden(t0_line_chord, true);

    // 3. Guidance Baseline A -> B, Dynamic Dashed Extensions & Direction Chevron
    t0_line_ext_top = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_line_ext_top, lv_color_hex(0x3898B8), 0);
    lv_obj_set_style_line_width(t0_line_ext_top, 2, 0);
    lv_obj_set_style_line_dash_width(t0_line_ext_top, 5, 0);
    lv_obj_set_style_line_dash_gap(t0_line_ext_top, 4, 0);
    lv_obj_set_hidden(t0_line_ext_top, true);

    t0_line_ext_bot = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_line_ext_bot, lv_color_hex(0x3898B8), 0);
    lv_obj_set_style_line_width(t0_line_ext_bot, 2, 0);
    lv_obj_set_style_line_dash_width(t0_line_ext_bot, 5, 0);
    lv_obj_set_style_line_dash_gap(t0_line_ext_bot, 4, 0);
    lv_obj_set_hidden(t0_line_ext_bot, true);

    t0_line_baseline = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_line_baseline, lv_color_hex(0x00D8FF), 0);
    lv_obj_set_style_line_width(t0_line_baseline, 2, 0);
    static const lv_point_precise_t pts_baseline[2] = {{T0_CANVAS_CX, T0_GUIDE_Y_BOT}, {T0_CANVAS_CX, T0_GUIDE_Y_TOP}};
    lv_line_set_points(t0_line_baseline, pts_baseline, 2);

    t0_line_arrow = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_line_arrow, lv_color_hex(0x00D8FF), 0);
    lv_obj_set_style_line_width(t0_line_arrow, 3, 0);
    static const lv_point_precise_t pts_line_arrow[3] = {{146, T0_GUIDE_Y_TOP + 14}, {152, T0_GUIDE_Y_TOP + 6}, {158, T0_GUIDE_Y_TOP + 14}};
    lv_line_set_points(t0_line_arrow, pts_line_arrow, 3);

    // 4. Triangle Legs: Hypotenuse (Rover -> B) and Perpendicular Tie (Rover -> Baseline)
    t0_line_hyp = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_line_hyp, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_line_width(t0_line_hyp, 2, 0);
    lv_obj_set_hidden(t0_line_hyp, true);

    t0_line_tie = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_line_tie, lv_color_hex(0xF59E0B), 0);
    lv_obj_set_style_line_width(t0_line_tie, 2, 0);
    lv_obj_set_hidden(t0_line_tie, true);

    // 4b. Vector Graphic Steering Chevrons (>>> center-left / <<< center-right) & On-Track Bars
    static const lv_point_precise_t kChevLeftPts[3][3] = {
        {{10, 117}, {17, 128}, {10, 139}},
        {{18, 117}, {25, 128}, {18, 139}},
        {{26, 117}, {33, 128}, {26, 139}}
    };
    static const lv_point_precise_t kChevRightPts[3][3] = {
        {{294, 117}, {287, 128}, {294, 139}},
        {{286, 117}, {279, 128}, {286, 139}},
        {{278, 117}, {271, 128}, {278, 139}}
    };
    for (int i = 0; i < 3; i++) {
        t0_chev_left[i] = lv_line_create(t0_nav_canvas);
        lv_line_set_points(t0_chev_left[i], kChevLeftPts[i], 3);
        lv_obj_set_style_line_width(t0_chev_left[i], 3, 0);
        lv_obj_set_style_line_rounded(t0_chev_left[i], true, 0);
        lv_obj_set_style_line_color(t0_chev_left[i], lv_color_hex(0xF59E0B), 0);
        lv_obj_set_hidden(t0_chev_left[i], true);

        t0_chev_right[i] = lv_line_create(t0_nav_canvas);
        lv_line_set_points(t0_chev_right[i], kChevRightPts[i], 3);
        lv_obj_set_style_line_width(t0_chev_right[i], 3, 0);
        lv_obj_set_style_line_rounded(t0_chev_right[i], true, 0);
        lv_obj_set_style_line_color(t0_chev_right[i], lv_color_hex(0xF59E0B), 0);
        lv_obj_set_hidden(t0_chev_right[i], true);
    }

    t0_ontrack_bar_l = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_ontrack_bar_l, 4, 34);
    lv_obj_align(t0_ontrack_bar_l, LV_ALIGN_TOP_LEFT, 18, 111);
    lv_obj_set_style_radius(t0_ontrack_bar_l, 2, 0);
    lv_obj_set_style_border_width(t0_ontrack_bar_l, 0, 0);
    lv_obj_set_style_bg_color(t0_ontrack_bar_l, lv_color_hex(0x00FF88), 0);
    lv_obj_set_style_bg_opa(t0_ontrack_bar_l, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(t0_ontrack_bar_l, false);
    lv_obj_set_clickable(t0_ontrack_bar_l, false);
    lv_obj_set_hidden(t0_ontrack_bar_l, true);

    t0_ontrack_bar_r = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_ontrack_bar_r, 4, 34);
    lv_obj_align(t0_ontrack_bar_r, LV_ALIGN_TOP_LEFT, 282, 111);
    lv_obj_set_style_radius(t0_ontrack_bar_r, 2, 0);
    lv_obj_set_style_border_width(t0_ontrack_bar_r, 0, 0);
    lv_obj_set_style_bg_color(t0_ontrack_bar_r, lv_color_hex(0x00FF88), 0);
    lv_obj_set_style_bg_opa(t0_ontrack_bar_r, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(t0_ontrack_bar_r, false);
    lv_obj_set_clickable(t0_ontrack_bar_r, false);
    lv_obj_set_hidden(t0_ontrack_bar_r, true);

    // 5. Map View Layers & HUD Controls (behind primary markers A / B / R)
    ui_tile0_map_create(t0_nav_canvas);

    // 6. Distinct Circles: Start A (12px Amber/Violet), Target B (16px Green), Rover R (14px Sky Blue)
    t0_line_pt_a = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_line_pt_a, 12, 12);
    lv_obj_set_style_radius(t0_line_pt_a, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(t0_line_pt_a, lv_color_hex(0xF59E0B), 0);
    lv_obj_set_style_border_color(t0_line_pt_a, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(t0_line_pt_a, 2, 0);
    lv_obj_align(t0_line_pt_a, LV_ALIGN_TOP_LEFT, T0_CANVAS_CX - 6, T0_GUIDE_Y_BOT - 6);

    t0_target_icon = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_target_icon, 16, 16);
    lv_obj_set_style_radius(t0_target_icon, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(t0_target_icon, lv_color_hex(0x00FF88), 0);
    lv_obj_set_style_border_color(t0_target_icon, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(t0_target_icon, 2, 0);

    t0_rover_icon = lv_obj_create(t0_nav_canvas);
    lv_obj_set_size(t0_rover_icon, 14, 14);
    lv_obj_set_style_radius(t0_rover_icon, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(t0_rover_icon, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_border_color(t0_rover_icon, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(t0_rover_icon, 2, 0);

    // 7. Barbed Heading Arrow on top of Rover marker
    t0_beam_arrow = lv_line_create(t0_nav_canvas);
    lv_obj_set_style_line_color(t0_beam_arrow, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_line_width(t0_beam_arrow, 3, 0);
    lv_obj_set_hidden(t0_beam_arrow, true);

    // 7b. Dynamic Point Labels (A, B, R) placed above arrow/dots and behind bottom toolbar buttons
    t0_lbl_pt_a = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_lbl_pt_a, "A");
    lv_obj_set_size(t0_lbl_pt_a, 14, 14);
    lv_obj_set_style_text_align(t0_lbl_pt_a, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(t0_lbl_pt_a, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_lbl_pt_a, lv_color_hex(0xF59E0B), 0);
    lv_obj_set_clickable(t0_lbl_pt_a, false);
    lv_obj_set_hidden(t0_lbl_pt_a, true);

    t0_lbl_pt_b = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_lbl_pt_b, "B");
    lv_obj_set_size(t0_lbl_pt_b, 14, 14);
    lv_obj_set_style_text_align(t0_lbl_pt_b, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(t0_lbl_pt_b, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_lbl_pt_b, lv_color_hex(0x00FF88), 0);
    lv_obj_set_clickable(t0_lbl_pt_b, false);
    lv_obj_set_hidden(t0_lbl_pt_b, true);

    t0_lbl_pt_r = lv_label_create(t0_nav_canvas);
    lv_label_set_text(t0_lbl_pt_r, "R");
    lv_obj_set_size(t0_lbl_pt_r, 14, 14);
    lv_obj_set_style_text_align(t0_lbl_pt_r, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(t0_lbl_pt_r, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t0_lbl_pt_r, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_clickable(t0_lbl_pt_r, false);
    lv_obj_set_hidden(t0_lbl_pt_r, true);

    // 8. Corner Buttons (Bottom-Left Start Anchor toggle + Bottom-Right Route REC + Forefront Map HUD)
    t0_anchor_btn = lv_button_create(t0_nav_canvas);
    lv_obj_set_size(t0_anchor_btn, 80, 26);
    lv_obj_align(t0_anchor_btn, LV_ALIGN_BOTTOM_LEFT, 6, -6);
    lv_obj_set_style_bg_color(t0_anchor_btn, COLOR_UNIT_SI_TEAL, 0);
    lv_obj_set_style_radius(t0_anchor_btn, 4, 0);
    lv_obj_set_ext_click_area(t0_anchor_btn, 6);
    lv_obj_add_event_cb(t0_anchor_btn, t0_anchor_toggle_cb, LV_EVENT_PRESSED, NULL);
    t0_anchor_btn_lbl = lv_label_create(t0_anchor_btn);
    lv_label_set_text(t0_anchor_btn_lbl, "A: DEED");
    lv_obj_set_style_text_font(t0_anchor_btn_lbl, &lv_font_montserrat_12, 0);
    lv_obj_center(t0_anchor_btn_lbl);

    t0_rec_btn = lv_button_create(t0_nav_canvas);
    lv_obj_set_size(t0_rec_btn, 80, 26);
    lv_obj_align(t0_rec_btn, LV_ALIGN_BOTTOM_RIGHT, -6, -6);
    lv_obj_set_style_bg_color(t0_rec_btn, COLOR_BTN_INACTIVE_BLUE, 0);
    lv_obj_set_style_radius(t0_rec_btn, 4, 0);
    lv_obj_set_ext_click_area(t0_rec_btn, 2);
    lv_obj_add_event_cb(t0_rec_btn, route_toggle_btn_cb, LV_EVENT_PRESSED, NULL);
    t0_rec_btn_lbl = lv_label_create(t0_rec_btn);
    lv_label_set_text(t0_rec_btn_lbl, "REC OFF");
    lv_obj_set_style_text_font(t0_rec_btn_lbl, &lv_font_montserrat_12, 0);
    lv_obj_center(t0_rec_btn_lbl);

    if (t0_map_btn_zin)  lv_obj_move_foreground(t0_map_btn_zin);
    if (t0_map_btn_zout) lv_obj_move_foreground(t0_map_btn_zout);
    if (t0_map_btn_fit)  lv_obj_move_foreground(t0_map_btn_fit);
    if (t0_map_btn_ctr)  lv_obj_move_foreground(t0_map_btn_ctr);

    // Compact 2-Row Readout section below canvas (clamped width + auto-scroll circular marquee)
    t0_dist_lbl = lv_label_create(parent);
    lv_label_set_text(t0_dist_lbl, "0.00 m");
    lv_obj_set_width(t0_dist_lbl, 308);
    lv_label_set_long_mode(t0_dist_lbl, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(t0_dist_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(t0_dist_lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(t0_dist_lbl, &lv_font_montserrat_16, 0);
    lv_obj_align(t0_dist_lbl, LV_ALIGN_TOP_MID, 0, 330);

    t0_offsets_lbl = lv_label_create(parent);
    lv_label_set_text(t0_offsets_lbl, "A: --- | Line->B: ---");
    lv_obj_set_width(t0_offsets_lbl, 308);
    lv_label_set_long_mode(t0_offsets_lbl, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(t0_offsets_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(t0_offsets_lbl, lv_color_hex(0x38BDF8), 0);
    lv_obj_set_style_text_font(t0_offsets_lbl, &lv_font_montserrat_12, 0);
    lv_obj_align(t0_offsets_lbl, LV_ALIGN_TOP_MID, 0, 355);
}

void ui_tile0_update(const RoverUIData_t *d, char *buf, size_t buf_sz)
{
    ui_tile0_views_update_hud(d);
    if (s_tile0_nav_mode == 1) {
        ui_tile0_map_update(d, buf, buf_sz);
    } else {
        ui_tile0_views_update_guidance(d, buf, buf_sz);
    }
}
