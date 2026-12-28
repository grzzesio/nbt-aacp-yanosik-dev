/* SPDX-License-Identifier: GPL-3.0-only OR MIT
 *
 * nbt_waze_alert.h: Waze (CarPlay) alert card & badge classifier (Police, Speed
 * Camera, Section Control, Accident, Stopped Vehicle, Roadworks, Hazard) for
 * BMW NBT (nbt_decoder -> /fs/ram3/nbt-aa-yanosik -> nbt_cluster).
 *
 * Detects:
 *   1. Waze Report Card ("Still there" / "Nadal tam jest" vivid-blue button on
 *      left half, or right half for RHD) -> locates card header above button ->
 *      classifies via Polish/English/German title OCR (reusing nbt_yanosik.h's
 *      font templates & distance parser) with HSV/RGB icon-colour fallback.
 *   2. Waze top-left amber camera/hazard badge (from nbt_sli.h's sli_detect_alert)
 *      when no report card is shown.
 *
 * Pure C99 (QNX GCC 4.4 compatible), zero extra heap/static buffers (reuses
 * nbt_yanosik.h's g_yan_wk workspace).
 */
#ifndef NBT_WAZE_ALERT_H
#define NBT_WAZE_ALERT_H

#include "nbt_yanosik.h"

/* Default lead distance (m) when a Waze report card has no numeric distance line. */
#define WAZE_DEFAULT_ALERT_DIST_M 400

struct waze_rect {
    int valid;
    int x0, y0, x1, y1;
};

static const char* waze_match_norm(const char* norm)
{
    if (!norm || !norm[0]) return "";

    /* Section control / average speed check */
    if (strstr(norm, "odcink") || strstr(norm, "averagespeed") || strstr(norm, "average speed") ||
        strstr(norm, "sredni") || strstr(norm, "streckenkontr"))
        return "section_control";

    /* Speed camera / red light camera */
    if (strstr(norm, "fotoradar") || strstr(norm, "speedcamera") || strstr(norm, "speed camera") ||
        strstr(norm, "redlight") || strstr(norm, "red light") || strstr(norm, "kamera") ||
        strstr(norm, "radar") || strstr(norm, "swiatl") ||
        strstr(norm, "camera") || strstr(norm, "blitzer"))
        return "speed_camera";

    /* Police (visible, hidden, patrol) */
    if (strstr(norm, "polic") || strstr(norm, "polizei") ||
        strstr(norm, "patrol") || strstr(norm, "ukryt") ||
        strstr(norm, "hidden") || strstr(norm, "kontrola"))
        return "police";

    /* Accident / crash */
    if (strstr(norm, "wypad") || strstr(norm, "crash") ||
        strstr(norm, "acciden") || strstr(norm, "unfall") ||
        strstr(norm, "kolizj") || strstr(norm, "stluczk"))
        return "accident";

    /* Stopped vehicle / shoulder */
    if (strstr(norm, "zatrzyman") || strstr(norm, "stopped") ||
        strstr(norm, "pobocz") || strstr(norm, "shoulder") ||
        strstr(norm, "zepsut") || strstr(norm, "broken") ||
        strstr(norm, "pannen"))
        return "stopped_vehicle";

    /* Roadworks / construction */
    if (strstr(norm, "roboty") || strstr(norm, "prace") ||
        strstr(norm, "roadwork") || strstr(norm, "construct") ||
        strstr(norm, "baustell") || strstr(norm, "remont"))
        return "roadworks";

    /* Traffic jam */
    if (strstr(norm, "korek") || strstr(norm, "zator") ||
        strstr(norm, "traffic") || strstr(norm, "jam") ||
        strstr(norm, "stau") || strstr(norm, "standstill"))
        return "traffic_jam";

    /* General road hazard / pothole / object / animal / weather */
    if (strstr(norm, "zagroz") || strstr(norm, "hazard") ||
        strstr(norm, "gefahr") || strstr(norm, "dziur") ||
        strstr(norm, "pothole") || strstr(norm, "obiekt") ||
        strstr(norm, "object") || strstr(norm, "zwierz") ||
        strstr(norm, "animal") || strstr(norm, "mgla") ||
        strstr(norm, "fog") || strstr(norm, "przeszkod") ||
        strstr(norm, "weather") || strstr(norm, "pogod") ||
        strstr(norm, "zablokow") || strstr(norm, "blocked"))
        return "hazard";

    return "";
}

/* Match normalized Waze CarPlay alert titles (Polish, English, German) -> unified category id.
 * Also retries with spaces stripped to tolerate wide kerning in CarPlay fonts. */
static const char* waze_match_category_by_title(const char* raw_title)
{
    char norm[YAN_MAX_TEXT_LEN + 1];
    yan_normalize_title(raw_title, norm, sizeof(norm));
    if (!norm[0]) return "";
    const char* hit = waze_match_norm(norm);
    if (hit[0]) return hit;
    char compact[YAN_MAX_TEXT_LEN + 1];
    size_t j = 0;
    for (size_t i = 0; norm[i] && j + 1 < sizeof(compact); ++i) {
        if (norm[i] != ' ') compact[j++] = norm[i];
    }
    compact[j] = '\0';
    return waze_match_norm(compact);
}

/* Parse distance including imperial units (ft / mi) in addition to m / km. */
static int waze_parse_distance_m(const char* raw_text, int* meters_out)
{
    if (!raw_text || !meters_out) return 0;
    if (yan_read_distance(raw_text, meters_out)) return 1;
    char norm[YAN_MAX_TEXT_LEN + 1];
    yan_normalize_title(raw_text, norm, sizeof(norm));
    for (int i = 0; norm[i]; ++i) {
        if (!yan_is_digit((unsigned char)norm[i])) continue;
        char* endp = NULL;
        double val = strtod(norm + i, &endp);
        if (!endp || endp == norm + i || val <= 0.0) continue;
        while (*endp == ' ') ++endp;
        if (endp[0] == 'f' && endp[1] == 't') {
            int m = (int)(val * 0.3048 + 0.5);
            if (m >= 10 && m <= 20000) { *meters_out = m; return 1; }
        } else if (endp[0] == 'm' && endp[1] == 'i') {
            int m = (int)(val * 1609.34 + 0.5);
            if (m >= 10 && m <= 20000) { *meters_out = m; return 1; }
        }
    }
    return 0;
}

/* Find Waze's vivid cyan-blue "Still there" / "Nadal tam jest" button bounding box
 * in a horizontal half [scan_x0 .. scan_x1). Matches nbt_sli.h's proven YUV signature:
 * Y in [60..170], U >= 180, V <= 90, contiguous width >= w/5, >= 10 sampled rows (20 px). */
static struct waze_rect waze_find_btn_in_band(const uint8_t* yp, int ystride,
                                              const uint8_t* up, const uint8_t* vp, int uvstride,
                                              int w, int h, int scan_x0, int scan_x1)
{
    struct waze_rect r;
    memset(&r, 0, sizeof(r));
    const int min_w = w / 5;
    int rows = 0;
    int bx0 = w, bx1 = 0, by0 = h, by1 = 0;
    for (int y = h * 3 / 10; y < h - 4; y += 2) {
        int run = 0, best = 0, run_x0 = 0, best_x0 = 0, best_x1 = 0;
        for (int x = scan_x0; x < scan_x1; x += 2) {
            const int yv = yp[y * ystride + x];
            const int uv = up[(y >> 1) * uvstride + (x >> 1)];
            const int vv = vp[(y >> 1) * uvstride + (x >> 1)];
            if (yv >= 60 && yv <= 170 && uv >= 180 && vv <= 90) {
                if (run == 0) run_x0 = x;
                run += 2;
                if (run > best) {
                    best = run;
                    best_x0 = run_x0;
                    best_x1 = x;
                }
            } else {
                run = 0;
            }
        }
        if (best >= min_w) {
            ++rows;
            if (best_x0 < bx0) bx0 = best_x0;
            if (best_x1 > bx1) bx1 = best_x1;
            if (y < by0) by0 = y;
            if (y > by1) by1 = y;
        }
    }
    if (rows >= 10 && bx1 > bx0 && by1 > by0) {
        r.valid = 1;
        r.x0 = bx0; r.y0 = by0; r.x1 = bx1; r.y1 = by1;
    }
    return r;
}

static struct waze_rect waze_find_still_there_btn_yuv(const uint8_t* yp, int ystride,
                                                      const uint8_t* up, const uint8_t* vp, int uvstride,
                                                      int w, int h)
{
    /* LHD default: left half of screen; fallback to right half for RHD CarPlay */
    struct waze_rect r = waze_find_btn_in_band(yp, ystride, up, vp, uvstride, w, h, 4, (w * 55) / 100);
    if (!r.valid)
        r = waze_find_btn_in_band(yp, ystride, up, vp, uvstride, w, h, (w * 45) / 100, w - 4);
    return r;
}

/* Classify Waze icon colour inside the card header's icon region (strictly above button!).
 * Also outputs the rightmost x (relative to ix0) of icon pixels if out_right_x != NULL. */
static int waze_classify_card_icon_yuv(const uint8_t* yp, int ystride,
                                       const uint8_t* up, const uint8_t* vp, int uvstride,
                                       int ix0, int iy0, int ix1, int iy1,
                                       int* out_right_x)
{
    int cnt_blue = 0, cnt_red = 0, cnt_yellow = 0, cnt_orange = 0, cnt_total = 0;
    int max_x_blue = -1, max_x_red = -1, max_x_yellow = -1, max_x_orange = -1;
    for (int y = iy0; y < iy1; ++y) {
        for (int x = ix0; x < ix1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, x, y, &r, &g, &b);
            ++cnt_total;
            const int rx = x - ix0;
            const int c = yan_classify_icon_color(r, g, b);
            if (c == YAN_COLOR_BLUE) {
                if (b >= 130) { ++cnt_blue; if (rx > max_x_blue) max_x_blue = rx; }
            } else if (c == YAN_COLOR_RED) {
                ++cnt_red; if (rx > max_x_red) max_x_red = rx;
            } else if (c == YAN_COLOR_YELLOW) {
                ++cnt_yellow; if (rx > max_x_yellow) max_x_yellow = rx;
            } else if (c == YAN_COLOR_ORANGE) {
                ++cnt_orange; if (rx > max_x_orange) max_x_orange = rx;
            } else if (b >= 150 && b - r >= 48 && g >= 95 && g <= 235) {
                /* Waze police sky-cyan badge tint */
                ++cnt_blue; if (rx > max_x_blue) max_x_blue = rx;
            }
        }
    }
    const int min_hits = (cnt_total / 45 > 12) ? (cnt_total / 45) : 12;
    int best_c = YAN_COLOR_UNKNOWN, best_n = min_hits - 1, best_rx = -1;
    if (cnt_blue > best_n)   { best_n = cnt_blue;   best_c = YAN_COLOR_BLUE;   best_rx = max_x_blue; }
    if (cnt_red > best_n)    { best_n = cnt_red;    best_c = YAN_COLOR_RED;    best_rx = max_x_red; }
    if (cnt_yellow > best_n) { best_n = cnt_yellow; best_c = YAN_COLOR_YELLOW; best_rx = max_x_yellow; }
    if (cnt_orange > best_n) { best_n = cnt_orange; best_c = YAN_COLOR_ORANGE; best_rx = max_x_orange; }
    if (out_right_x) *out_right_x = best_rx;
    return best_c;
}

static const char* waze_category_from_color(int icon_color)
{
    switch (icon_color) {
    case YAN_COLOR_BLUE:   return "police";
    case YAN_COLOR_RED:    return "accident";
    case YAN_COLOR_YELLOW: return "speed_camera";
    case YAN_COLOR_ORANGE: return "hazard";
    default:               return "hazard";
    }
}

/* Detect and classify a Waze CarPlay alert (Report Card or top-left camera badge) into
 * struct yan_popup_reading so it plugs directly into yan_state_feed -> nbt_cluster HUD. */
static void waze_read_alert_yuv(const uint8_t* yp, int ystride,
                                const uint8_t* up, const uint8_t* vp, int uvstride,
                                int w, int h, int sli_amber_badge,
                                struct yan_popup_reading* out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->dist_m = -1;
    if (!yp || !up || !vp || w < 640 || h < 240) return;

    const struct waze_rect btn = waze_find_still_there_btn_yuv(yp, ystride, up, vp, uvstride, w, h);
    if (!btn.valid) {
        /* Fallback: Waze compact top-left amber speed-camera / hazard badge without report card */
        if (sli_amber_badge > 0) {
            out->valid = 1;
            out->layout = 5;
            out->icon_color = YAN_COLOR_YELLOW;
            out->dist_m = WAZE_DEFAULT_ALERT_DIST_M;
            snprintf(out->category, sizeof(out->category), "speed_camera");
            snprintf(out->title_raw, sizeof(out->title_raw), "Waze camera badge");
        }
        return;
    }

    /* Card horizontal span: "Still there" sits in the left (or right) half of the card bottom. */
    const int btn_w = btn.x1 - btn.x0 + 1;
    int card_x0 = btn.x0 - (w / 32);
    int card_x1 = btn.x0 + (btn_w * 21) / 10;
    if (btn.x0 > w / 2) {
        /* RHD mirror: button may sit near the right edge */
        card_x0 = btn.x1 - (btn_w * 21) / 10;
        card_x1 = btn.x1 + (w / 32);
    }
    card_x0 = yan_clamp_int(card_x0, 4, w - 64);
    card_x1 = yan_clamp_int(card_x1, card_x0 + 64, w - 4);
    if (card_x1 - card_x0 > (w * 56) / 100)
        card_x1 = card_x0 + (w * 56) / 100;

    /* Sample background luma just above the blue button to detect night vs day card */
    int bg_sum = 0, bg_n = 0;
    const int sample_y0 = yan_clamp_int(btn.y0 - 10, 4, btn.y0 - 2);
    const int sample_y1 = yan_clamp_int(btn.y0 - 4, sample_y0 + 1, btn.y0);
    for (int y = sample_y0; y < sample_y1; ++y) {
        for (int x = btn.x0 + 8; x < btn.x1 - 8; x += 6) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, x, y, &r, &g, &b);
            if (yan_rgb_chroma(r, g, b) <= 45) {
                bg_sum += yan_rgb_luma(r, g, b);
                ++bg_n;
            }
        }
    }
    const int bg_l = bg_n > 0 ? (bg_sum / bg_n) : 45;
    const int night = (bg_l < 135) ? 1 : 0;

    /* Walk upward from btn.y0 - 4 to find the top edge of the report card */
    const int max_hdr_h = (h * 34 / 100 < YAN_ROI_MAX_H) ? (h * 34 / 100) : YAN_ROI_MAX_H;
    const int min_hdr_h = h * 12 / 100;
    int card_y1 = yan_clamp_int(btn.y0 - 4, 8, h - 1);
    int card_y0 = yan_clamp_int(card_y1 - max_hdr_h, 4, card_y1 - 1);
    {
        int found_top = card_y1 - min_hdr_h;
        int miss_streak = 0;
        for (int y = card_y1 - 2; y >= card_y0; y -= 2) {
            int match = 0, tot = 0;
            for (int x = card_x0 + 6; x < card_x1 - 6; x += 8) {
                int r, g, b;
                yan_sample_rgb(yp, ystride, up, vp, uvstride, x, y, &r, &g, &b);
                ++tot;
                if (abs(yan_rgb_luma(r, g, b) - bg_l) <= 42 && yan_rgb_chroma(r, g, b) <= 50)
                    ++match;
            }
            if (tot > 0 && match * 100 >= tot * 35) {
                found_top = y;
                miss_streak = 0;
            } else if (++miss_streak >= 3 && (card_y1 - found_top) >= min_hdr_h) {
                break;
            }
        }
        card_y0 = yan_clamp_int(found_top, 4, card_y1 - 16);
    }

    const int roi_w = card_x1 - card_x0;
    const int roi_h = card_y1 - card_y0;
    if (roi_w < 100 || roi_h < 24 || roi_w > YAN_ROI_MAX_W || roi_h > YAN_ROI_MAX_H) {
        out->valid = 1;
        out->night = night;
        out->layout = 4;
        out->dist_m = WAZE_DEFAULT_ALERT_DIST_M;
        snprintf(out->category, sizeof(out->category), "hazard");
        return;
    }

    /* 1. Classify icon colour in the left ~26% of the card header */
    const int icon_scan_w = (roi_w * 26) / 100;
    int icon_right_rx = -1;
    const int icon_color = waze_classify_card_icon_yuv(yp, ystride, up, vp, uvstride,
                                                       card_x0 + 4, card_y0 + 2,
                                                       card_x0 + icon_scan_w, card_y1 - 2,
                                                       &icon_right_rx);
    out->icon_color = icon_color;
    out->night = night;
    out->layout = 4;
    out->valid = 1;

    /* 2. OCR title & distance to the right of the icon inside the card header */
    const char* ocr_cat = "";
    int parsed_dist_m = -1;
    if (yan_wk_ensure()) {
        const int tx0 = (icon_right_rx > 0)
            ? yan_clamp_int(4 + icon_right_rx + 6, (roi_w * 12) / 100, (roi_w * 30) / 100)
            : (roi_w * 18) / 100;
        const int tx1 = roi_w - 4;
        yan_mask_clear_rect(g_yan_wk->norm, roi_w, tx0, 0, tx1, roi_h);

        int row_hits[YAN_ROI_MAX_H];
        memset(row_hits, 0, sizeof(row_hits));
        const int span = night ? ((235 - (bg_l + 25) > 55) ? (235 - (bg_l + 25)) : 55)
                               : (((bg_l - 25) - 20 > 55) ? ((bg_l - 25) - 20) : 55);
        for (int y = 0; y < roi_h; ++y) {
            for (int x = tx0; x < tx1; ++x) {
                int r, g, b;
                yan_sample_rgb(yp, ystride, up, vp, uvstride, card_x0 + x, card_y0 + y, &r, &g, &b);
                if (yan_rgb_chroma(r, g, b) > 55) continue;
                const int lum = yan_rgb_luma(r, g, b);
                const int raw = night ? (lum - (bg_l + 25)) : ((bg_l - 25) - lum);
                const int v = yan_clamp_int(raw * 255 / span, 0, 255);
                g_yan_wk->norm[y * roi_w + x] = (uint8_t)v;
                if (v >= 120) ++row_hits[y];
            }
        }

        int band_y0[4], band_y1[4], nbands = 0;
        {
            int s = -1, gap = 0;
            const int min_bh = (h >= 600) ? 10 : 7;
            for (int y = 0; y <= roi_h; ++y) {
                const int on = (y < roi_h && row_hits[y] >= 2);
                if (on) {
                    if (s < 0) s = y;
                    gap = 0;
                } else if (s >= 0 && (++gap >= 2 || y == roi_h)) {
                    const int e = y - gap + 1;
                    if (e - s >= min_bh && nbands < 4) {
                        band_y0[nbands] = s;
                        band_y1[nbands] = e;
                        ++nbands;
                    }
                    s = -1;
                    gap = 0;
                }
            }
        }

        for (int b = 0; b < nbands; ++b) {
            char line_buf[YAN_MAX_TEXT_LEN + 1];
            const int ok = yan_ocr_text_row(roi_w, tx0, tx1, band_y0[b], band_y1[b],
                                            line_buf, sizeof(line_buf));
            int band_is_title = 0, band_has_digit = 0;
            if (ok) {
                if (!out->title_raw[0])
                    snprintf(out->title_raw, sizeof(out->title_raw), "%s", line_buf);
                else if (!out->detail_raw[0])
                    snprintf(out->detail_raw, sizeof(out->detail_raw), "%s", line_buf);

                const char* matched = waze_match_category_by_title(line_buf);
                if (matched[0]) {
                    band_is_title = 1;
                    if (!ocr_cat[0]) ocr_cat = matched;
                }
                for (int k = 0; line_buf[k]; ++k)
                    if (yan_is_digit((unsigned char)line_buf[k])) { band_has_digit = 1; break; }
                if (parsed_dist_m <= 0) {
                    int dm = -1;
                    if (waze_parse_distance_m(line_buf, &dm))
                        parsed_dist_m = dm;
                }
            }
            if (parsed_dist_m <= 0 && !band_is_title && (!ok || band_has_digit)) {
                int dm = -1;
                float sc = 0.0f;
                if (yan_ocr_distance_row(roi_w, tx0, tx1, band_y0[b], band_y1[b], &dm, &sc) && sc >= 0.65f)
                    parsed_dist_m = dm;
            }
        }
    }

    const char* final_cat = ocr_cat[0] ? ocr_cat : waze_category_from_color(icon_color);
    snprintf(out->category, sizeof(out->category), "%s", final_cat);
    out->dist_m = (parsed_dist_m > 0) ? parsed_dist_m : WAZE_DEFAULT_ALERT_DIST_M;
}

#endif /* NBT_WAZE_ALERT_H */
