#include "lvgl_ui_internal.h"

// =========================================================================
// Tile 3: Dual-Antenna Compass & Pole Bubble Level Widgets
// =========================================================================
static lv_obj_t *t3_hdg_lbl         = NULL;
static lv_obj_t *t3_base_lbl        = NULL;
static lv_obj_t *t3_pose_lbl        = NULL;
static lv_obj_t *t3_level_circle    = NULL;
static lv_obj_t *t3_bezel_lbls[12]  = {NULL};
static lv_obj_t *t3_tilt_lbl        = NULL;
static lv_obj_t *t3_cal_btn         = NULL;
static lv_obj_t *t3_cal_lbl         = NULL;
static lv_obj_t *t3_north_pill      = NULL;
static lv_obj_t *t3_north_lbl       = NULL;
lv_obj_t        *t3_tare_btn        = NULL;
lv_obj_t        *t3_tare_lbl        = NULL;

static float s_compass_hdg_deg      = 0.0f;
static float s_bubble_x_deg         = 0.0f;
static float s_bubble_y_deg         = 0.0f;
static bool  s_compass_drawn_once   = false;
static int8_t s_north_pill_state    = -1;

static const char *kBezelNames[12]  = {"N", "30", "60", "E", "120", "150", "S", "210", "240", "W", "300", "330"};
static const float kBezelAngles[12] = {0.0f, 30.0f, 60.0f, 90.0f, 120.0f, 150.0f, 180.0f, 210.0f, 240.0f, 270.0f, 300.0f, 330.0f};

static void t3_compass_draw_cb(lv_event_t *e)
{
    lv_layer_t *layer = lv_event_get_layer(e);
    if (!layer) return;

    lv_area_t coords;
    lv_obj_get_coords(lv_event_get_target_obj(e), &coords);

    const int32_t cx = (coords.x1 + coords.x2) / 2;
    const int32_t cy = coords.y1 + 124;
    const int32_t outer_r = 110;
    const int32_t track_r = 96;
    const int32_t inner_r = 60;
    const float deg_to_rad = 0.0174532925f;

    // 1. Outer metallic bezel disc
    lv_draw_rect_dsc_t bezel_dsc;
    lv_draw_rect_dsc_init(&bezel_dsc);
    bezel_dsc.radius = LV_RADIUS_CIRCLE;
    bezel_dsc.bg_color = lv_color_hex(0x0B131E);
    bezel_dsc.bg_opa = LV_OPA_COVER;
    bezel_dsc.border_color = lv_color_hex(0x475569);
    bezel_dsc.border_width = 2;
    bezel_dsc.border_opa = LV_OPA_COVER;
    lv_area_t outer_area = {cx - outer_r, cy - outer_r, cx + outer_r, cy + outer_r};
    lv_draw_rect(layer, &bezel_dsc, &outer_area);

    // 2. Inner tick track ring
    lv_draw_rect_dsc_t track_dsc;
    lv_draw_rect_dsc_init(&track_dsc);
    track_dsc.radius = LV_RADIUS_CIRCLE;
    track_dsc.bg_opa = LV_OPA_TRANSP;
    track_dsc.border_color = lv_color_hex(0x334155);
    track_dsc.border_width = 1;
    track_dsc.border_opa = LV_OPA_COVER;
    lv_area_t track_area = {cx - track_r, cy - track_r, cx + track_r, cy + track_r};
    lv_draw_rect(layer, &track_dsc, &track_area);

    // 3. Fixed 12 o'clock lubber triangle (course-up heading index)
    lv_draw_triangle_dsc_t tri_dsc;
    lv_draw_triangle_dsc_init(&tri_dsc);
    tri_dsc.color = lv_color_hex(0x00FF88);
    tri_dsc.opa = LV_OPA_COVER;
    tri_dsc.p[0].x = cx;
    tri_dsc.p[0].y = cy - outer_r + 3;
    tri_dsc.p[1].x = cx - 6;
    tri_dsc.p[1].y = cy - outer_r - 9;
    tri_dsc.p[2].x = cx + 6;
    tri_dsc.p[2].y = cy - outer_r - 9;
    lv_draw_triangle(layer, &tri_dsc);

    // 4. Rotating 8-point shaded compass rose rays behind inner glass well
    for (int k = 0; k < 8; k++) {
        float ang = ((float)k * 45.0f - s_compass_hdg_deg) * deg_to_rad;
        float d_ang = (k % 2 == 0) ? 0.15f : 0.14f;
        float tip_len = (k % 2 == 0) ? 90.0f : 74.0f;
        float mid_len = 63.0f;

        int32_t tip_x = cx + (int32_t)lroundf(sinf(ang) * tip_len);
        int32_t tip_y = cy - (int32_t)lroundf(cosf(ang) * tip_len);
        int32_t sh_lx = cx + (int32_t)lroundf(sinf(ang - d_ang) * mid_len);
        int32_t sh_ly = cy - (int32_t)lroundf(cosf(ang - d_ang) * mid_len);
        int32_t sh_rx = cx + (int32_t)lroundf(sinf(ang + d_ang) * mid_len);
        int32_t sh_ry = cy - (int32_t)lroundf(cosf(ang + d_ang) * mid_len);

        lv_color_t col_left;
        lv_color_t col_right;
        if (k == 0) {
            col_left = lv_color_hex(0xEF4444);
            col_right = lv_color_hex(0x991B1B);
        } else if (k % 2 == 0) {
            col_left = lv_color_hex(0x64748B);
            col_right = lv_color_hex(0x334155);
        } else {
            col_left = lv_color_hex(0x334155);
            col_right = lv_color_hex(0x1E293B);
        }

        tri_dsc.color = col_left;
        tri_dsc.p[0].x = cx;
        tri_dsc.p[0].y = cy;
        tri_dsc.p[1].x = sh_lx;
        tri_dsc.p[1].y = sh_ly;
        tri_dsc.p[2].x = tip_x;
        tri_dsc.p[2].y = tip_y;
        lv_draw_triangle(layer, &tri_dsc);

        tri_dsc.color = col_right;
        tri_dsc.p[0].x = cx;
        tri_dsc.p[0].y = cy;
        tri_dsc.p[1].x = tip_x;
        tri_dsc.p[1].y = tip_y;
        tri_dsc.p[2].x = sh_rx;
        tri_dsc.p[2].y = sh_ry;
        lv_draw_triangle(layer, &tri_dsc);
    }

    // 5. Rotating 5-deg / 15-deg / 30-deg bezel graduation ticks
    lv_draw_line_dsc_t line_dsc;
    lv_draw_line_dsc_init(&line_dsc);
    line_dsc.opa = LV_OPA_COVER;
    line_dsc.round_start = 0;
    line_dsc.round_end = 0;
    for (int deg = 0; deg < 360; deg += 5) {
        float rel_rad = ((float)deg - s_compass_hdg_deg) * deg_to_rad;
        float ux = sinf(rel_rad);
        float uy = -cosf(rel_rad);
        bool is_major = (deg % 30 == 0);
        bool is_med = (deg % 15 == 0);
        float r_in = is_major ? 97.0f : (is_med ? 100.0f : 104.0f);

        line_dsc.color = (deg == 0) ? lv_color_hex(0xEF4444) :
                         is_major   ? lv_color_hex(0xE2E8F0) :
                         is_med     ? lv_color_hex(0x94A3B8) :
                                      lv_color_hex(0x475569);
        line_dsc.width = is_major ? 2 : 1;
        line_dsc.p1.x = cx + (int32_t)lroundf(ux * r_in);
        line_dsc.p1.y = cy + (int32_t)lroundf(uy * r_in);
        line_dsc.p2.x = cx + (int32_t)lroundf(ux * (float)outer_r);
        line_dsc.p2.y = cy + (int32_t)lroundf(uy * (float)outer_r);
        lv_draw_line(layer, &line_dsc);
    }

    // 6. Inner recessed dark-emerald glass plumb well (10 deg full radius)
    lv_draw_rect_dsc_t well_dsc;
    lv_draw_rect_dsc_init(&well_dsc);
    well_dsc.radius = LV_RADIUS_CIRCLE;
    well_dsc.bg_color = lv_color_hex(0x16211E);
    well_dsc.bg_opa = LV_OPA_COVER;
    well_dsc.border_color = lv_color_hex(0x3B6E5C);
    well_dsc.border_width = 2;
    well_dsc.border_opa = LV_OPA_COVER;
    lv_area_t well_area = {cx - inner_r, cy - inner_r, cx + inner_r, cy + inner_r};
    lv_draw_rect(layer, &well_dsc, &well_area);

    // 5-deg intermediate well ring
    lv_draw_rect_dsc_init(&track_dsc);
    track_dsc.radius = LV_RADIUS_CIRCLE;
    track_dsc.bg_opa = LV_OPA_TRANSP;
    track_dsc.border_color = lv_color_hex(0x2B4C40);
    track_dsc.border_width = 1;
    track_dsc.border_opa = LV_OPA_COVER;
    lv_area_t mid_area = {cx - 30, cy - 30, cx + 30, cy + 30};
    lv_draw_rect(layer, &track_dsc, &mid_area);

    // Subtle internal crosshairs
    line_dsc.color = lv_color_hex(0x284339);
    line_dsc.width = 1;
    line_dsc.p1.x = cx - 58; line_dsc.p1.y = cy;
    line_dsc.p2.x = cx + 58; line_dsc.p2.y = cy;
    lv_draw_line(layer, &line_dsc);
    line_dsc.p1.x = cx; line_dsc.p1.y = cy - 58;
    line_dsc.p2.x = cx; line_dsc.p2.y = cy + 58;
    lv_draw_line(layer, &line_dsc);

    // 2-deg center target bullseye ring
    track_dsc.border_color = lv_color_hex(0xFFFFFF);
    track_dsc.border_width = 2;
    lv_area_t bulls_area = {cx - 14, cy - 14, cx + 14, cy + 14};
    lv_draw_rect(layer, &track_dsc, &bulls_area);

    // 7. 3-layer live plumb bubble (clamped smoothly inside well)
    const float px_per_deg = 6.0f;
    float raw_dx = s_bubble_x_deg * px_per_deg;
    float raw_dy = s_bubble_y_deg * px_per_deg;
    float mag_px = hypotf(raw_dx, raw_dy);
    const float max_travel = 49.0f;
    if (mag_px > max_travel && mag_px > 0.001f) {
        float scale = max_travel / mag_px;
        raw_dx *= scale;
        raw_dy *= scale;
    }
    const int32_t bx = cx + (int32_t)lroundf(raw_dx);
    const int32_t by = cy + (int32_t)lroundf(raw_dy);

    float tilt_mag = hypotf(s_bubble_x_deg, s_bubble_y_deg);
    lv_color_t bubble_col = (tilt_mag < 1.5f) ? lv_color_hex(0x00FF66) :
                            (tilt_mag < 4.0f) ? lv_color_hex(0xFBBF24) :
                                                lv_color_hex(0xEF4444);

    lv_draw_rect_dsc_t b_dsc;
    lv_draw_rect_dsc_init(&b_dsc);
    b_dsc.radius = LV_RADIUS_CIRCLE;
    b_dsc.bg_opa = LV_OPA_COVER;
    b_dsc.border_width = 0;

    b_dsc.bg_color = lv_color_hex(0x000000);
    lv_area_t b_halo = {bx - 11, by - 11, bx + 11, by + 11};
    lv_draw_rect(layer, &b_dsc, &b_halo);

    b_dsc.bg_color = bubble_col;
    lv_area_t b_body = {bx - 9, by - 9, bx + 9, by + 9};
    lv_draw_rect(layer, &b_dsc, &b_body);

    b_dsc.bg_color = lv_color_hex(0xFFFFFF);
    b_dsc.bg_opa = LV_OPA_70;
    lv_area_t b_spec = {bx - 6, by - 6, bx, by};
    lv_draw_rect(layer, &b_dsc, &b_spec);
}

static void cal_mag_btn_cb(lv_event_t *e)
{
    (void)e;
    trigger_mag_cal_start_or_finish();
    play_rover_beep(1600, 40);
    if (current_settings.enable_touch_logging) {
        rover_printf("[TOUCH BTN] CAL MAG clicked on Tile 3\n");
    }
}

static void tare_level_btn_cb(lv_event_t *e)
{
    (void)e;
    bool has_tare = (fabsf(current_settings.pole_tilt_tare_pitch_deg) > 0.05f ||
                     fabsf(current_settings.pole_tilt_tare_roll_deg)  > 0.05f);
    if (has_tare) {
        current_settings.pole_tilt_tare_pitch_deg = 0.0f;
        current_settings.pole_tilt_tare_roll_deg  = 0.0f;
        mark_settings_dirty();
        play_rover_beep(1200, 80);
    } else {
        trigger_tare_pole_level();
        play_rover_beep(1800, 40);
    }
    update_all_control_buttons();
    if (current_settings.enable_touch_logging) {
        rover_printf("[TOUCH BTN] Tare clicked -> %s\n", has_tare ? "RESET" : "TARE");
    }
}

void ui_tile3_compass_create(lv_obj_t *parent)
{
    // =====================================================================
    // TILE 3: Dual-Antenna Compass & Pole Bubble Level
    // =====================================================================
    t3_hdg_lbl = lv_label_create(parent);
    lv_label_set_text(t3_hdg_lbl, "Heading: ---.-");
    lv_obj_set_style_text_color(t3_hdg_lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(t3_hdg_lbl, &lv_font_montserrat_24, 0);
    lv_obj_align(t3_hdg_lbl, LV_ALIGN_TOP_MID, 0, 8);

    t3_base_lbl = lv_label_create(parent);
    lv_label_set_text(t3_base_lbl, "Baseline: 0.555 m | Pitch: 0.0 deg");
    lv_obj_set_style_text_color(t3_base_lbl, lv_color_hex(0x00FFAA), 0);
    lv_obj_set_style_text_font(t3_base_lbl, &lv_font_montserrat_12, 0);
    lv_obj_align(t3_base_lbl, LV_ALIGN_TOP_MID, 0, 38);

    t3_pose_lbl = lv_label_create(parent);
    lv_label_set_text(t3_pose_lbl, "Display Pose: Held Flat");
    lv_obj_set_style_text_color(t3_pose_lbl, lv_color_hex(0x00D8FF), 0);
    lv_obj_set_style_text_font(t3_pose_lbl, &lv_font_montserrat_12, 0);
    lv_obj_align(t3_pose_lbl, LV_ALIGN_TOP_MID, 0, 56);

    // Precision Course-Up Surveying Compass Bezel & Integrated Bubble Level (236x244 host)
    t3_level_circle = lv_obj_create(parent);
    lv_obj_set_size(t3_level_circle, 236, 244);
    lv_obj_align(t3_level_circle, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_opa(t3_level_circle, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(t3_level_circle, 0, 0);
    lv_obj_set_style_pad_all(t3_level_circle, 0, 0);
    lv_obj_set_scrollbar_mode(t3_level_circle, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(t3_level_circle, false);
    lv_obj_add_event_cb(t3_level_circle, t3_compass_draw_cb, LV_EVENT_DRAW_MAIN, NULL);

    // Cardinals (N, E, S, W) + 30-deg Azimuth Bezel Labels on Rotating Track
    for (int i = 0; i < 12; i++) {
        t3_bezel_lbls[i] = lv_label_create(t3_level_circle);
        lv_label_set_text(t3_bezel_lbls[i], kBezelNames[i]);
        if (i == 0) {
            lv_obj_set_style_text_color(t3_bezel_lbls[i], lv_color_hex(0xEF4444), 0); // Bold Red North
            lv_obj_set_style_text_font(t3_bezel_lbls[i], &lv_font_montserrat_14, 0);
        } else if (i % 3 == 0) {
            lv_obj_set_style_text_color(t3_bezel_lbls[i], lv_color_hex(0xFFFFFF), 0); // White Cardinal
            lv_obj_set_style_text_font(t3_bezel_lbls[i], &lv_font_montserrat_14, 0);
        } else {
            lv_obj_set_style_text_color(t3_bezel_lbls[i], lv_color_hex(0xCBD5E1), 0); // Cool-Gray Degree Tick
            lv_obj_set_style_text_font(t3_bezel_lbls[i], &lv_font_montserrat_12, 0);
        }
        float rad = kBezelAngles[i] * 0.0174532925f;
        int16_t cx_off = (int16_t)lroundf(sinf(rad) * 80.0f);
        int16_t cy_off = (int16_t)lroundf(-cosf(rad) * 80.0f) + 2;
        lv_obj_align(t3_bezel_lbls[i], LV_ALIGN_CENTER, cx_off, cy_off);
    }

    // CAL MAG Ellipsoid Calibration Button on left edge, opposite TARE on right
    t3_cal_btn = lv_button_create(parent);
    lv_obj_set_size(t3_cal_btn, 80, 28);
    lv_obj_align(t3_cal_btn, LV_ALIGN_TOP_LEFT, 10, 290);
    lv_obj_set_style_bg_color(t3_cal_btn, lv_color_hex(0x2563EB), 0);
    lv_obj_add_event_cb(t3_cal_btn, cal_mag_btn_cb, LV_EVENT_CLICKED, NULL);
    t3_cal_lbl = lv_label_create(t3_cal_btn);
    lv_label_set_text(t3_cal_lbl, "CAL MAG");
    lv_obj_set_style_text_font(t3_cal_lbl, &lv_font_montserrat_12, 0);
    lv_obj_center(t3_cal_lbl);

    // True North (TN) / Magnetic North (MN) Reference Pill in Top-Right Dial Corner
    t3_north_pill = lv_obj_create(parent);
    lv_obj_set_size(t3_north_pill, 38, 22);
    lv_obj_align(t3_north_pill, LV_ALIGN_TOP_RIGHT, -10, 78);
    lv_obj_set_style_radius(t3_north_pill, 6, 0);
    lv_obj_set_style_border_width(t3_north_pill, 1, 0);
    lv_obj_set_style_pad_all(t3_north_pill, 0, 0);
    lv_obj_set_style_bg_opa(t3_north_pill, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(t3_north_pill, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_color(t3_north_pill, lv_color_hex(0x475569), 0);
    lv_obj_set_scrollbar_mode(t3_north_pill, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollable(t3_north_pill, false);
    t3_north_lbl = lv_label_create(t3_north_pill);
    lv_label_set_text(t3_north_lbl, "--");
    lv_obj_set_style_text_font(t3_north_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(t3_north_lbl, lv_color_hex(0x94A3B8), 0);
    lv_obj_center(t3_north_lbl);

    // Compact Tare Button shifted to the right edge of the screen
    t3_tare_btn = lv_button_create(parent);
    lv_obj_set_size(t3_tare_btn, 64, 28);
    lv_obj_align(t3_tare_btn, LV_ALIGN_TOP_RIGHT, -10, 290);
    lv_obj_set_style_bg_color(t3_tare_btn, lv_color_hex(0x2563EB), 0); // Default Blue
    lv_obj_add_event_cb(t3_tare_btn, tare_level_btn_cb, LV_EVENT_CLICKED, NULL);
    t3_tare_lbl = lv_label_create(t3_tare_btn);
    lv_label_set_text(t3_tare_lbl, "TARE");
    lv_obj_set_style_text_font(t3_tare_lbl, &lv_font_montserrat_12, 0);
    lv_obj_center(t3_tare_lbl);

    t3_tilt_lbl = lv_label_create(parent);
    lv_label_set_text(t3_tilt_lbl, "Pole Tilt: dX: 0.0 deg | dY: 0.0 deg");
    lv_obj_set_style_text_color(t3_tilt_lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(t3_tilt_lbl, &lv_font_montserrat_12, 0);
    lv_obj_align(t3_tilt_lbl, LV_ALIGN_TOP_MID, 0, 336);
}

void ui_tile3_compass_update(const RoverUIData_t *d, char *buf, size_t buf_sz)
{
    // 4. Update Tile 3: Dual-Antenna / Beam 9-DOF Compass, Baro & Bubble Level
    if (d->heading_valid) {
        const char *src_tag = (d->heading_source == HDG_SRC_DUAL_FIX) ? "DUAL FIX" :
                              (d->heading_source == HDG_SRC_DUAL_FLT) ? "DUAL FLT" :
                              (d->heading_source == HDG_SRC_DISP)     ? "WALK" :
                              (d->heading_source == HDG_SRC_COMP)     ? (d->beam_10dof_valid ? "BEAM 9DOF" : "CMP") :
                              (d->heading_source == HDG_SRC_GYRO)     ? "GYRO COAST" :
                              (d->heading_source == HDG_SRC_COG)      ? "COG" :
                              (d->heading_source == HDG_SRC_HOLD)     ? "HOLD" :
                              (d->heading_is_fixed ? "DUAL FIX" : "DUAL FLT");
        snprintf(buf, buf_sz, "%05.1f deg [%s]", d->true_heading_deg, src_tag);
        lv_label_set_text(t3_hdg_lbl, buf);
    } else {
        lv_label_set_text(t3_hdg_lbl, "WALK TO ALIGN");
    }

    if (t3_north_pill && t3_north_lbl) {
        int8_t north_state = 0; // "--"
        if (d->heading_valid && d->heading_source != HDG_SRC_NONE) {
            bool is_true_north = (d->heading_source == HDG_SRC_DUAL_FIX ||
                                  d->heading_source == HDG_SRC_DUAL_FLT ||
                                  d->heading_source == HDG_SRC_DISP ||
                                  d->heading_source == HDG_SRC_COG ||
                                  d->mag_cal_valid);
            north_state = is_true_north ? 1 : 2;
        }
        if (north_state != s_north_pill_state) {
            s_north_pill_state = north_state;
            if (north_state == 1) {
                lv_obj_set_style_bg_color(t3_north_pill, lv_color_hex(0x0F5132), 0);
                lv_obj_set_style_border_color(t3_north_pill, lv_color_hex(0x10B981), 0);
                lv_obj_set_style_text_color(t3_north_lbl, lv_color_hex(0x00FF88), 0);
                lv_label_set_text(t3_north_lbl, "TN");
            } else if (north_state == 2) {
                lv_obj_set_style_bg_color(t3_north_pill, lv_color_hex(0x92400E), 0);
                lv_obj_set_style_border_color(t3_north_pill, lv_color_hex(0xF59E0B), 0);
                lv_obj_set_style_text_color(t3_north_lbl, lv_color_hex(0xFDE68A), 0);
                lv_label_set_text(t3_north_lbl, "MN");
            } else {
                lv_obj_set_style_bg_color(t3_north_pill, lv_color_hex(0x1E293B), 0);
                lv_obj_set_style_border_color(t3_north_pill, lv_color_hex(0x475569), 0);
                lv_obj_set_style_text_color(t3_north_lbl, lv_color_hex(0x94A3B8), 0);
                lv_label_set_text(t3_north_lbl, "--");
            }
        }
    }

    float bl_m = (d->baseline_length_m > 0.01f) ? d->baseline_length_m : current_settings.antenna_spacing_m;
    if (d->mag_present) {
        if (d->mag_anomaly) {
            snprintf(buf, buf_sz, "BL: %.2fm | Mag: %.1fuT [IRON ANOMALY]", bl_m, d->mag_total_uT);
            lv_obj_set_style_text_color(t3_base_lbl, lv_color_hex(0xF97316), 0);
        } else {
            snprintf(buf, buf_sz, "BL: %.2fm | Mag: %.1fuT (Tare:%+.1f%s%s)",
                     bl_m,
                     d->mag_total_uT,
                     d->mag_tare_offset_deg,
                     d->mag_cal_valid ? "*" : "",
                     d->mag_ellipsoid_cal_valid ? "E" : "");
            lv_obj_set_style_text_color(t3_base_lbl, lv_color_hex(0x00FFAA), 0);
        }
    } else {
        snprintf(buf, buf_sz, "Baseline: %.3f m | Pitch: %+.1f deg", bl_m, d->baseline_pitch_deg);
        lv_obj_set_style_text_color(t3_base_lbl, lv_color_hex(0x00FFAA), 0);
    }
    lv_label_set_text(t3_base_lbl, buf);

    if (d->beam_10dof_present) {
        const char *bus_tag = (d->beam_10dof_bus == 1U) ? "I2C1" : "I2C0";
        if (d->beam_baro_bias_valid) {
            char elev_str[24];
            nav_format_height(d->beam_baro_rel_elev_m, elev_str, sizeof(elev_str));
            snprintf(buf, buf_sz, "[BEAM 10DOF %s] %.1fhPa | Baro:%s",
                     bus_tag, d->beam_pressure_hpa, elev_str);
        } else if (d->beam_pressure_hpa > 100.0f) {
            snprintf(buf, buf_sz, "[BEAM 10DOF %s] Baro: %.1f hPa | %s",
                     bus_tag, d->beam_pressure_hpa, d->beam_gyro_foc_locked ? "FOC OK" : "FOC...");
        } else {
            snprintf(buf, buf_sz, "[BEAM 10DOF %s] Sensor Initializing...", bus_tag);
        }
    } else {
        const char *pose_str = "Held Flat";
        if (d->display_pose == DISPLAY_POSE_ANGLED) pose_str = "Handheld Angle";
        else if (d->display_pose == DISPLAY_POSE_VERTICAL) pose_str = "Pole Vertical";
        snprintf(buf, buf_sz, "[%s] Display Pose: %s",
                 d->mag_present ? "MMC5983MA" : "LCD FALLBACK", pose_str);
    }
    lv_label_set_text(t3_pose_lbl, buf);

    if (t3_cal_btn && t3_cal_lbl) {
        if (d->mag_cal_status == MAG_CAL_COLLECTING) {
            snprintf(buf, buf_sz, "DONE %u%%", (unsigned)d->mag_cal_progress_pct);
            lv_label_set_text(t3_cal_lbl, buf);
            lv_obj_set_style_bg_color(t3_cal_btn, lv_color_hex(0xD97706), 0);
        } else if (d->mag_ellipsoid_cal_valid) {
            lv_label_set_text(t3_cal_lbl, "CAL MAG*");
            lv_obj_set_style_bg_color(t3_cal_btn, COLOR_BTN_ACTIVE_GREEN, 0);
        } else {
            lv_label_set_text(t3_cal_lbl, "CAL MAG");
            lv_obj_set_style_bg_color(t3_cal_btn, lv_color_hex(0x2563EB), 0);
        }
    }

    // Dynamic rotation of surveying compass dial, bezel labels & plumb bubble (Course-Up)
    float cur_hdg = d->heading_valid ? d->true_heading_deg : 0.0f;
    float d_hdg = fabsf(cur_hdg - s_compass_hdg_deg);
    if (d_hdg > 180.0f) d_hdg = 360.0f - d_hdg;
    bool dial_changed = !s_compass_drawn_once ||
                        (d_hdg > 0.25f) ||
                        (fabsf(d->pole_bubble_x_deg - s_bubble_x_deg) > 0.15f) ||
                        (fabsf(d->pole_bubble_y_deg - s_bubble_y_deg) > 0.15f);

    if (dial_changed) {
        s_compass_hdg_deg = cur_hdg;
        s_bubble_x_deg = d->pole_bubble_x_deg;
        s_bubble_y_deg = d->pole_bubble_y_deg;
        s_compass_drawn_once = true;

        for (int i = 0; i < 12; i++) {
            if (t3_bezel_lbls[i]) {
                float rel_deg = kBezelAngles[i] - cur_hdg;
                float rad = rel_deg * 0.0174532925f;
                int16_t cx_off = (int16_t)lroundf(sinf(rad) * 80.0f);
                int16_t cy_off = (int16_t)lroundf(-cosf(rad) * 80.0f) + 2;
                lv_obj_align(t3_bezel_lbls[i], LV_ALIGN_CENTER, cx_off, cy_off);
            }
        }
        if (t3_level_circle) {
            lv_obj_invalidate(t3_level_circle);
        }
    }

    if (d->mag_cal_status == MAG_CAL_COLLECTING) {
        snprintf(buf, buf_sz, "SPIN 360+TILT: %u pts (%u%%)",
                 (unsigned)d->mag_cal_samples, (unsigned)d->mag_cal_progress_pct);
        lv_obj_set_style_text_color(t3_tilt_lbl, lv_color_hex(0xFBBF24), 0);
    } else if (d->mag_cal_status == MAG_CAL_SUCCESS) {
        snprintf(buf, buf_sz, "CAL OK! RMS %.1f%% (%u pts)",
                 d->mag_cal_rms_pct, (unsigned)d->mag_cal_samples);
        lv_obj_set_style_text_color(t3_tilt_lbl, lv_color_hex(0x00FF88), 0);
    } else if (d->mag_cal_status == MAG_CAL_FAILED) {
        snprintf(buf, buf_sz, "CAL FAILED (spin slower w/ tilt)");
        lv_obj_set_style_text_color(t3_tilt_lbl, lv_palette_main(LV_PALETTE_RED), 0);
    } else {
        snprintf(buf, buf_sz, "Pole Tilt: dX: %+.1f deg | dY: %+.1f deg [%s]",
                 d->pole_bubble_x_deg, d->pole_bubble_y_deg,
                 d->beam_10dof_valid ? "BEAM" : "LCD");
        lv_obj_set_style_text_color(t3_tilt_lbl, lv_color_hex(0xFFFFFF), 0);
    }
    lv_label_set_text(t3_tilt_lbl, buf);
}
