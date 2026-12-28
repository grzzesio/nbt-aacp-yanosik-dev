/* SPDX-License-Identifier: GPL-3.0-only OR MIT
 *
 * Host unit tests for nbt_waze_alert.h (Waze CarPlay alert card & badge classifier):
 *   cc -O2 -Wall -Wextra -Isrc/android_auto/decoder src/android_auto/decoder/test_waze_alert_host.c -lm -o /tmp/test_waze_alert_host && /tmp/test_waze_alert_host
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nbt_waze_alert.h"

static void rgb_to_yuv_bt601(int r, int g, int b, uint8_t* y, uint8_t* u, uint8_t* v)
{
    int yv = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
    int uv = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
    int vv = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
    *y = (uint8_t)(yv < 16 ? 16 : (yv > 235 ? 235 : yv));
    *u = (uint8_t)(uv < 16 ? 16 : (uv > 240 ? 240 : uv));
    *v = (uint8_t)(vv < 16 ? 16 : (vv > 240 ? 240 : vv));
}

struct yuv_frame {
    int w, h;
    uint8_t* y;
    uint8_t* u;
    uint8_t* v;
};

static struct yuv_frame frame_alloc(int w, int h, int r, int g, int b)
{
    struct yuv_frame f;
    f.w = w; f.h = h;
    f.y = (uint8_t*)malloc((size_t)w * (size_t)h);
    f.u = (uint8_t*)malloc((size_t)(w / 2) * (size_t)(h / 2));
    f.v = (uint8_t*)malloc((size_t)(w / 2) * (size_t)(h / 2));
    uint8_t yv, uv, vv;
    rgb_to_yuv_bt601(r, g, b, &yv, &uv, &vv);
    memset(f.y, yv, (size_t)w * (size_t)h);
    memset(f.u, uv, (size_t)(w / 2) * (size_t)(h / 2));
    memset(f.v, vv, (size_t)(w / 2) * (size_t)(h / 2));
    return f;
}

static void frame_free(struct yuv_frame* f)
{
    free(f->y); free(f->u); free(f->v);
    memset(f, 0, sizeof(*f));
}

static void fill_rect(struct yuv_frame* f, int x0, int y0, int x1, int y1, int r, int g, int b)
{
    uint8_t yv, uv, vv;
    rgb_to_yuv_bt601(r, g, b, &yv, &uv, &vv);
    for (int y = y0; y < y1; ++y) {
        if (y < 0 || y >= f->h) continue;
        for (int x = x0; x < x1; ++x) {
            if (x < 0 || x >= f->w) continue;
            f->y[y * f->w + x] = yv;
            f->u[(y >> 1) * (f->w / 2) + (x >> 1)] = uv;
            f->v[(y >> 1) * (f->w / 2) + (x >> 1)] = vv;
        }
    }
}

static void draw_glyph(struct yuv_frame* f, int x0, int y0, char ch, int scale, int r, int g, int b)
{
    int idx = -1;
    for (int i = 0; i < 62; ++i) {
        if (yan_font_ch[i] == ch) { idx = i; break; }
    }
    if (idx < 0) return;
    uint8_t yv, uv, vv;
    rgb_to_yuv_bt601(r, g, b, &yv, &uv, &vv);
    for (int gy = 0; gy < 12; ++gy) {
        for (int gx = 0; gx < 8; ++gx) {
            if (yan_font_tpl[idx][gy * 8 + gx] <= 10) continue;
            for (int sy = 0; sy < scale; ++sy) {
                for (int sx = 0; sx < scale; ++sx) {
                    const int px = x0 + gx * scale + sx;
                    const int py = y0 + gy * scale + sy;
                    if (px >= 0 && px < f->w && py >= 0 && py < f->h) {
                        f->y[py * f->w + px] = yv;
                        f->u[(py >> 1) * (f->w / 2) + (px >> 1)] = uv;
                        f->v[(py >> 1) * (f->w / 2) + (px >> 1)] = vv;
                    }
                }
            }
        }
    }
}

static void draw_text(struct yuv_frame* f, int x, int y, const char* s, int scale, int r, int g, int b)
{
    for (; *s; ++s) {
        if (*s == ' ') { x += 5 * scale; continue; }
        draw_glyph(f, x, y, *s, scale, r, g, b);
        x += 8 * scale + scale;
    }
}

/* Draw a realistic Waze CarPlay report card at 1280x480:
 *   Card body: x=100..640, y=230..440
 *   "Still there" vivid cyan-blue button: x=120..400, y=380..428 (w=280 >= 1280/5=256)
 *   "Not there" dark-blue button: x=416..620, y=380..428
 *   Icon circle: x=130..210, y=260..340
 *   Title + distance: x=240..620, y=250..360 */
static void draw_waze_card(struct yuv_frame* f, int night,
                           int icon_r, int icon_g, int icon_b,
                           const char* title, const char* dist)
{
    const int bg = night ? 34 : 242;
    const int fg = night ? 245 : 22;
    /* Card background */
    fill_rect(f, 100, 230, 640, 440, bg, bg, night ? 44 : bg);
    /* Vivid Waze "Still there" blue button (Y~110, U~202, V~62) */
    fill_rect(f, 120, 380, 400, 428, 12, 138, 248);
    /* Dark "Not there" button */
    fill_rect(f, 416, 380, 620, 428, night ? 52 : 210, night ? 62 : 215, night ? 82 : 225);
    /* Alert icon blob */
    if (icon_r >= 0)
        fill_rect(f, 136, 268, 204, 336, icon_r, icon_g, icon_b);
    /* Title and optional distance (2x scale -> 24 px cap height, matching real CarPlay 1280x480) */
    if (title && title[0])
        draw_text(f, 246, 256, title, 2, fg, fg, fg);
    if (dist && dist[0])
        draw_text(f, 246, 316, dist, 2, fg, fg, fg);
}

int main(void)
{
    /* 1. Title dictionary tests (Polish, English, German) */
    assert(strcmp(waze_match_category_by_title("Policja"), "police") == 0);
    assert(strcmp(waze_match_category_by_title("Policja (ukryta)"), "police") == 0);
    assert(strcmp(waze_match_category_by_title("Police ahead"), "police") == 0);
    assert(strcmp(waze_match_category_by_title("Fotoradar"), "speed_camera") == 0);
    assert(strcmp(waze_match_category_by_title("Speed camera"), "speed_camera") == 0);
    assert(strcmp(waze_match_category_by_title("Red light camera"), "speed_camera") == 0);
    assert(strcmp(waze_match_category_by_title("Odcinkowy pomiar"), "section_control") == 0);
    assert(strcmp(waze_match_category_by_title("Average speed"), "section_control") == 0);
    assert(strcmp(waze_match_category_by_title("Wypadek"), "accident") == 0);
    assert(strcmp(waze_match_category_by_title("Crash ahead"), "accident") == 0);
    assert(strcmp(waze_match_category_by_title("Zatrzymany pojazd"), "stopped_vehicle") == 0);
    assert(strcmp(waze_match_category_by_title("Vehicle stopped on shoulder"), "stopped_vehicle") == 0);
    assert(strcmp(waze_match_category_by_title("Roboty drogowe"), "roadworks") == 0);
    assert(strcmp(waze_match_category_by_title("Pothole"), "hazard") == 0);
    assert(strcmp(waze_match_category_by_title("Zagro\xC5\xBC" "enie na drodze"), "hazard") == 0);

    int dm = 0;
    assert(waze_parse_distance_m("450 m", &dm) && dm == 450);
    assert(waze_parse_distance_m("1.2 km", &dm) && dm == 1200);
    assert(waze_parse_distance_m("500 ft", &dm) && dm == 152);
    assert(waze_parse_distance_m("0.5 mi", &dm) && dm == 805);

    struct yan_popup_reading r;

    /* 2. Waze Night Police card (OCR + blue icon + distance) */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 20, 24, 34);
        draw_waze_card(&f, 1, 30, 145, 250, "Policja", "450 m");
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 1 && r.night == 1 && r.layout == 4);
        assert(strcmp(r.category, "police") == 0);
        assert(r.dist_m == 450);
        frame_free(&f);
    }

    /* 3. Waze Day Police card (white card + black text + blue icon) */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 225, 232, 220);
        draw_waze_card(&f, 0, 25, 130, 245, "Police", "500 m");
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 1 && r.night == 0 && r.layout == 4);
        assert(strcmp(r.category, "police") == 0);
        assert(r.dist_m == 500);
        frame_free(&f);
    }

    /* 4. Waze Night Speed Camera card ("Fotoradar", "300 m") */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 18, 22, 30);
        draw_waze_card(&f, 1, 245, 220, 30, "Fotoradar", "300 m");
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 1 && strcmp(r.category, "speed_camera") == 0);
        assert(r.dist_m == 300);
        frame_free(&f);
    }

    /* 5. Waze Night Accident card without distance -> defaults to WAZE_DEFAULT_ALERT_DIST_M */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 18, 22, 30);
        draw_waze_card(&f, 1, 235, 40, 40, "Wypadek", NULL);
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 1 && strcmp(r.category, "accident") == 0);
        assert(r.dist_m == WAZE_DEFAULT_ALERT_DIST_M);
        frame_free(&f);
    }

    /* 6. Waze Night Stopped Vehicle card */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 18, 22, 30);
        draw_waze_card(&f, 1, 245, 130, 20, "Zatrzymany", "600 m");
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 1 && strcmp(r.category, "stopped_vehicle") == 0);
        assert(r.dist_m == 600);
        frame_free(&f);
    }

    /* 7. Icon-colour-only fallback (no readable text: blue -> police, orange -> hazard) */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 18, 22, 30);
        draw_waze_card(&f, 1, 30, 145, 250, NULL, NULL);
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 1 && strcmp(r.category, "police") == 0);
        frame_free(&f);

        f = frame_alloc(1280, 480, 18, 22, 30);
        draw_waze_card(&f, 1, 245, 125, 20, NULL, NULL);
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 1 && strcmp(r.category, "hazard") == 0);
        frame_free(&f);
    }

    /* 8. Compact top-left amber speed-camera badge without report card */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 18, 22, 30);
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 1, &r);
        assert(r.valid == 1 && r.layout == 5 && strcmp(r.category, "speed_camera") == 0);
        frame_free(&f);
    }

    /* 9. Negative control: night map with cyan route ribbon + blue water -> NO alert */
    {
        struct yuv_frame f = frame_alloc(1280, 480, 18, 24, 38);
        /* Waze route cyan (U~157) and water (U~158) must NOT trigger button detection */
        fill_rect(&f, 200, 160, 450, 450, 70, 165, 195);
        waze_read_alert_yuv(f.y, f.w, f.u, f.v, f.w / 2, f.w, f.h, 0, &r);
        assert(r.valid == 0);
        frame_free(&f);
    }

    printf("test_waze_alert_host: all 9 suites passed\n");
    return 0;
}
