/* SPDX-License-Identifier: GPL-3.0-only OR MIT
 *
 * nbt_yanosik.h: Yanosik (iPhone / CarPlay) popup detector, HSV icon classifier,
 * Polish category dictionary, 2-frame debounce, and vehicle-speed dead-reckoning
 * tracker for BMW NBT (nbt_decoder -> /fs/ram3/nbt-aa-yanosik -> nbt_cluster).
 *
 * Ported from cockpit-plus-pl (waze_nav_vision.cpp, yanosik_catalog.js,
 * yanosik_format.js, yanosik_tracker.js) to pure C99 over YUV 4:2:0 frames
 * scaled proportionally from the 1920x720 CarPlay reference geometry to NBT's
 * 1280x480 / 800x480 (or 1920x720 in host fixture tests).
 */
#ifndef NBT_YANOSIK_H
#define NBT_YANOSIK_H

#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "nbt_yanosik_font.h"

#define YAN_OUT_FILE "/fs/ram3/nbt-aa-yanosik"
#define YAN_TMP_FILE "/fs/ram3/nbt-aa-yanosik.new"
#define YAN_SIM_FILE "/fs/ram3/nbt-aa-yanosik-sim"
#define YAN_DIAG_FILE "/fs/ram3/nbt-aa-yanosik-diag"
#define YAN_DIAG_TMP_FILE "/fs/ram3/nbt-aa-yanosik-diag.new"
#define YAN_BEEP_REQ_FILE "/fs/ram3/nbt-aa-yanosik-beep"
#define YAN_GRAB_REQ_FILE "/fs/ram3/nbt-aa-yanosik-grab-req"
#define YAN_FRAME_BMP_FILE "/fs/ram3/nbt-aa-yanosik-frame.bmp"
#define YAN_FRAME_TMP_FILE "/fs/ram3/nbt-aa-yanosik-frame.bmp.new"
#define YAN_FLAG_FILE "/var/opt/hmi/data/rw/NbtAndroidAutoRT/decoder.yanosik"
#define YAN_BEEP_FLAG_FILE "/var/opt/hmi/data/rw/NbtAndroidAutoRT/yanosik-beep"

#define YAN_MAX_TEXT_LEN 96
#define YAN_MAX_INPUT_BYTES 512
#define YAN_WITHDRAW_MS 2000
#define YAN_STEP_INTERVAL_M 100
#define YAN_MAX_STEP_SEC 5.0
#define YAN_DIST_EPSILON_M 1e-6

enum yan_icon_color {
    YAN_COLOR_UNKNOWN = 0,
    YAN_COLOR_YELLOW = 1,
    YAN_COLOR_BLUE = 2,
    YAN_COLOR_GREEN = 3,
    YAN_COLOR_ORANGE = 4,
    YAN_COLOR_RED = 5,
    YAN_COLOR_WHITE = 6
};

struct yan_category_def {
    const char* id;
    const char* label_pl;
    int icon_color;
    const char* titles[4]; /* NULL-terminated */
};

static const struct yan_category_def kYanCategories[] = {
    {"speed_camera", "Fotoradar", YAN_COLOR_YELLOW,
     {"Fotoradar", "Fotoradar na \xC5\x9B" "wiat\xC5\x82" "ach", "Fotoradar mobilny", NULL}},
    {"section_control", "Pomiar odcinkowy", YAN_COLOR_YELLOW,
     {"Odcinkowy pomiar pr\xC4\x99" "dko\xC5\x9B" "ci", NULL, NULL, NULL}},
    {"speed_check", "Kontrola", YAN_COLOR_BLUE,
     {"Kontrola", "Kontrola pr\xC4\x99" "dko\xC5\x9B" "ci", NULL, NULL}},
    {"police", "Policja", YAN_COLOR_BLUE,
     {"Policja", "Patrol policji", NULL, NULL}},
    {"unmarked_police", "Nieoznakowani", YAN_COLOR_WHITE,
     {"Nieoznakowany radiow\xC3\xB3" "z", "Nieoznakowani", NULL, NULL}},
    {"inspection", "Inspekcja", YAN_COLOR_GREEN,
     {"Inspekcja", "Inspekcja Transportu Drogowego", NULL, NULL}},
    {"stopped_vehicle", "Zatrzymany pojazd", YAN_COLOR_ORANGE,
     {"Zatrzymany pojazd", NULL, NULL, NULL}},
    {"accident", "Wypadek", YAN_COLOR_RED,
     {"Wypadek", NULL, NULL, NULL}},
    {"roadworks", "Roboty drogowe", YAN_COLOR_ORANGE,
     {"Roboty drogowe", NULL, NULL, NULL}},
    {"traffic_jam", "Korek", YAN_COLOR_RED,
     {"Korek", NULL, NULL, NULL}},
    {"hazard", "Utrudnienie", YAN_COLOR_ORANGE,
     {"Utrudnienie", "Niebezpiecze\xC5\x84" "stwo", "Przeszkoda", NULL}},
    {"other", "Ostrze\xC5\xBC" "enie", YAN_COLOR_UNKNOWN,
     {NULL, NULL, NULL, NULL}}
};

#define YAN_NUM_CATEGORIES ((int)(sizeof(kYanCategories) / sizeof(kYanCategories[0])))

static inline int yan_clamp_int(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int yan_is_space(unsigned char c)
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
}

static inline int yan_is_ascii_letter(unsigned char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}

static inline int yan_is_digit(unsigned char c)
{
    return c >= '0' && c <= '9';
}

static inline char yan_polish_base(unsigned char b0, unsigned char b1)
{
    switch (b0) {
    case 0xC3:
        if (b1 == 0x93 || b1 == 0xB3) return 'o'; /* Ó ó */
        break;
    case 0xC4:
        switch (b1) {
        case 0x84: case 0x85: return 'a'; /* Ą ą */
        case 0x86: case 0x87: return 'c'; /* Ć ć */
        case 0x98: case 0x99: return 'e'; /* Ę ę */
        default: break;
        }
        break;
    case 0xC5:
        switch (b1) {
        case 0x81: case 0x82: return 'l'; /* Ł ł */
        case 0x83: case 0x84: return 'n'; /* Ń ń */
        case 0x9A: case 0x9B: return 's'; /* Ś ś */
        case 0xB9: case 0xBA: return 'z'; /* Ź ź */
        case 0xBB: case 0xBC: return 'z'; /* Ż ż */
        default: break;
        }
        break;
    default:
        break;
    }
    return 0;
}

static size_t yan_normalize_title(const char* utf8, char* out, size_t out_sz)
{
    if (!utf8 || !out || out_sz == 0) return 0;
    const size_t raw_len = strlen(utf8);
    const size_t n = raw_len < YAN_MAX_INPUT_BYTES ? raw_len : YAN_MAX_INPUT_BYTES;
    const size_t cap = (out_sz - 1 < YAN_MAX_TEXT_LEN) ? (out_sz - 1) : (size_t)YAN_MAX_TEXT_LEN;
    size_t len = 0;
    int pending_space = 0;
    for (size_t i = 0; i < n; ++i) {
        const unsigned char c = (unsigned char)utf8[i];
        char emit = 0;
        if (c < 0x80) {
            if (yan_is_space(c)) {
                pending_space = 1;
                continue;
            }
            if (c < 0x20 || c == 0x7F) continue;
            emit = (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : (char)c;
        } else {
            const unsigned char c1 = (i + 1 < n) ? (unsigned char)utf8[i + 1] : 0;
            if (c == 0xC2 && c1 == 0xA0) {
                pending_space = 1;
                ++i;
                continue;
            }
            emit = yan_polish_base(c, c1);
            if (!emit) continue;
            ++i;
        }
        const size_t need = (pending_space && len > 0) ? 2 : 1;
        if (len + need > cap) break;
        if (need == 2) out[len++] = ' ';
        pending_space = 0;
        out[len++] = emit;
    }
    out[len] = '\0';
    return len;
}

static int yan_edit_distance(const char* a, int na, const char* b, int nb, int limit)
{
    if (na > YAN_MAX_TEXT_LEN) na = YAN_MAX_TEXT_LEN;
    if (nb > YAN_MAX_TEXT_LEN) nb = YAN_MAX_TEXT_LEN;
    if (abs(na - nb) > limit) return limit + 1;
    int prev[YAN_MAX_TEXT_LEN + 1];
    int cur[YAN_MAX_TEXT_LEN + 1];
    for (int j = 0; j <= nb; ++j) prev[j] = j;
    for (int i = 1; i <= na; ++i) {
        cur[0] = i;
        int row_min = cur[0];
        for (int j = 1; j <= nb; ++j) {
            const int cost = (a[i - 1] == b[j - 1]) ? 0 : 1;
            int v = prev[j] + 1;
            if (cur[j - 1] + 1 < v) v = cur[j - 1] + 1;
            if (prev[j - 1] + cost < v) v = prev[j - 1] + cost;
            cur[j] = v;
            if (v < row_min) row_min = v;
        }
        if (row_min > limit) return limit + 1;
        memcpy(prev, cur, sizeof(int) * (size_t)(nb + 1));
    }
    return prev[nb] <= limit ? prev[nb] : limit + 1;
}

static int yan_substring_distance(const char* pat, int np, const char* txt, int nt)
{
    if (np > YAN_MAX_TEXT_LEN) np = YAN_MAX_TEXT_LEN;
    if (nt > YAN_MAX_TEXT_LEN) nt = YAN_MAX_TEXT_LEN;
    int prev[YAN_MAX_TEXT_LEN + 1];
    int cur[YAN_MAX_TEXT_LEN + 1];
    for (int j = 0; j <= nt; ++j) prev[j] = 0;
    for (int i = 1; i <= np; ++i) {
        cur[0] = i;
        for (int j = 1; j <= nt; ++j) {
            const int cost = (pat[i - 1] == txt[j - 1]) ? 0 : 1;
            int v = prev[j] + 1;
            if (cur[j - 1] + 1 < v) v = cur[j - 1] + 1;
            if (prev[j - 1] + cost < v) v = prev[j - 1] + cost;
            cur[j] = v;
        }
        memcpy(prev, cur, sizeof(int) * (size_t)(nt + 1));
    }
    int best = np;
    for (int j = 0; j <= nt; ++j)
        if (prev[j] < best) best = prev[j];
    return best;
}

static const char* yan_match_category_by_title(const char* title)
{
    char norm[YAN_MAX_TEXT_LEN + 1];
    const int nt = (int)yan_normalize_title(title, norm, sizeof(norm));
    if (nt == 0) return "";
    const char* best_cat = "";
    int best_len = 0;
    for (int ci = 0; ci < YAN_NUM_CATEGORIES; ++ci) {
        for (int ti = 0; ti < 4 && kYanCategories[ci].titles[ti]; ++ti) {
            char tnorm[YAN_MAX_TEXT_LEN + 1];
            const int len = (int)yan_normalize_title(kYanCategories[ci].titles[ti], tnorm, sizeof(tnorm));
            if (len == 0 || len <= best_len) continue;
            const int tol = len / 5;
            const int prefix = len < nt ? len : nt;
            if (yan_edit_distance(tnorm, len, norm, prefix, tol) <= tol) {
                best_cat = kYanCategories[ci].id;
                best_len = len;
            }
        }
    }
    return best_cat;
}

static int yan_detail_is_section_control(const char* detail)
{
    static const char* const kWords[2] = {"ograniczenie", "dlugosc"};
    char norm[YAN_MAX_TEXT_LEN + 1];
    const int nt = (int)yan_normalize_title(detail, norm, sizeof(norm));
    if (nt == 0) return 0;
    for (int i = 0; i < 2; ++i) {
        const int nw = (int)strlen(kWords[i]);
        if (yan_substring_distance(kWords[i], nw, norm, nt) <= 1) return 1;
    }
    return 0;
}

static int yan_is_valid_speed_limit(int v)
{
    static const int kValid[] = {5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140};
    for (size_t i = 0; i < sizeof(kValid) / sizeof(kValid[0]); ++i)
        if (kValid[i] == v) return 1;
    return 0;
}

/* Parse a 1..3 char speed token (allowing trailing 'O'/'o' as '0' after a leading digit, e.g. "7O" -> 70). */
static int yan_parse_speed_tok(const char* s, int len)
{
    if (len < 1 || len > 3) return 0;
    int val = 0, has_digit = 0;
    for (int i = 0; i < len; ++i) {
        const char c = s[i];
        if (c >= '0' && c <= '9') {
            val = val * 10 + (c - '0');
            has_digit = 1;
        } else if ((c == 'O' || c == 'o') && i > 0 && has_digit) {
            val = val * 10;
        } else {
            return 0;
        }
    }
    return (has_digit && yan_is_valid_speed_limit(val)) ? val : 0;
}

/* Extract enforced speed limit (km/h) from a section-control detail row such as
 * "Ograniczenie: 120 km/h Długość: 3,2 km" (including OCR forms like
 * "0graniczenieI 120 kmfhDIugodI 3,,,"). Returns 0 when absent or ambiguous. */
static int yan_detail_read_speed_limit(const char* detail)
{
    if (!detail || !detail[0]) return 0;
    const int n = (int)strlen(detail);

    /* Pass 1: integer immediately followed by km/h (or OCR slips kmfh, kmlh, kmIh, km1h, kmh). */
    for (int i = 0; i < n; ++i) {
        if (!(detail[i] >= '1' && detail[i] <= '9')) continue;
        if (i > 0 && (yan_is_ascii_letter((unsigned char)detail[i - 1]) ||
                      yan_is_digit((unsigned char)detail[i - 1]) ||
                      detail[i - 1] == ',' || detail[i - 1] == '.'))
            continue;
        int tl = 0;
        while (i + tl < n && tl < 4 &&
               (yan_is_digit((unsigned char)detail[i + tl]) ||
                detail[i + tl] == 'O' || detail[i + tl] == 'o'))
            ++tl;
        if (i + tl < n && (detail[i + tl] == ',' || detail[i + tl] == '.' ||
                           yan_is_ascii_letter((unsigned char)detail[i + tl]))) {
            /* Glued unit like "120km/h" is allowed if next chars are k/K */
            if (!(detail[i + tl] == 'k' || detail[i + tl] == 'K')) continue;
        }
        const int sp = yan_parse_speed_tok(detail + i, tl);
        if (!sp) continue;
        int k = i + tl;
        while (k < n && (detail[k] == ' ' || detail[k] == '\t')) ++k;
        if (k + 2 < n && (detail[k] == 'k' || detail[k] == 'K') &&
            (detail[k + 1] == 'm' || detail[k + 1] == 'M' || detail[k + 1] == 'n' || detail[k + 1] == 'N')) {
            const char s2 = detail[k + 2];
            if (s2 == '/' || s2 == 'f' || s2 == 'l' || s2 == 'I' || s2 == '1' || s2 == 'h' || s2 == 'H')
                return sp;
        }
    }

    /* Pass 2: after "ograniczenie" (with leading '0' folded to 'o') and strictly before "dlugosc". */
    char norm[YAN_MAX_TEXT_LEN + 1];
    const int nt = (int)yan_normalize_title(detail, norm, sizeof(norm));
    if (nt < 10) return 0;
    if (norm[0] == '0' && norm[1] == 'g') norm[0] = 'o';
    for (int i = 1; i + 1 < nt; ++i)
        if (norm[i - 1] == ' ' && norm[i] == '0' && norm[i + 1] == 'g') norm[i] = 'o';

    int ogr_end = -1;
    for (int i = 0; i + 10 <= nt; ++i) {
        const int wlen = (nt - i < 12) ? (nt - i) : 12;
        if (yan_edit_distance("ograniczenie", 12, norm + i, wlen, 2) <= 2) {
            ogr_end = i + wlen;
            break;
        }
    }
    if (ogr_end < 0) return 0;

    int dlu_pos = nt;
    for (int i = ogr_end; i + 6 <= nt; ++i) {
        const int wlen = (nt - i < 7) ? (nt - i) : 7;
        if (yan_edit_distance("dlugosc", 7, norm + i, wlen, 2) <= 2) {
            dlu_pos = i;
            break;
        }
    }

    for (int i = ogr_end; i < dlu_pos; ++i) {
        if (!(norm[i] >= '1' && norm[i] <= '9')) continue;
        if (i > 0 && (yan_is_ascii_letter((unsigned char)norm[i - 1]) ||
                      yan_is_digit((unsigned char)norm[i - 1]) ||
                      norm[i - 1] == ',' || norm[i - 1] == '.'))
            continue;
        int tl = 0;
        while (i + tl < dlu_pos && tl < 4 &&
               (yan_is_digit((unsigned char)norm[i + tl]) || norm[i + tl] == 'o'))
            ++tl;
        if (i + tl < nt && (norm[i + tl] == ',' || norm[i + tl] == '.')) continue;
        const int sp = yan_parse_speed_tok(norm + i, tl);
        if (sp > 0) return sp;
    }
    return 0;
}

/* Extract OPP section length in meters (100..50000) from a section-control detail row such as
 * "Ograniczenie: 120 km/h Długość: 3,2 km", "Długość: 850 m", or truncated OCR forms like
 * "0graniczenieI 120 kmfhDIugodI 3,,," -> 3000 m. Returns 0 when absent or ambiguous. */
static int yan_detail_read_section_length_m(const char* detail)
{
    if (!detail || !detail[0]) return 0;
    char norm[YAN_MAX_TEXT_LEN + 1];
    const int nt = (int)yan_normalize_title(detail, norm, sizeof(norm));
    if (nt < 6) return 0;

    int dlu_pos = -1;
    for (int i = 0; i + 5 <= nt; ++i) {
        if (norm[i] != 'd') continue;
        if (i > 0 && yan_is_ascii_letter((unsigned char)norm[i - 1]) &&
            !(i >= 2 && (norm[i - 2] == 'm' || norm[i - 2] == 'f' || norm[i - 2] == '/' || norm[i - 2] == 'l') &&
              norm[i - 1] == 'h'))
            continue;
        if (yan_edit_distance("dlugo", 5, norm + i, 5, 1) <= 1) {
            dlu_pos = i;
            break;
        }
    }
    if (dlu_pos < 0) return 0;

    int k = dlu_pos;
    while (k < nt && yan_is_ascii_letter((unsigned char)norm[k])) ++k;
    while (k < nt && (norm[k] == ':' || norm[k] == ' ' || norm[k] == '\t')) ++k;
    while (k < nt && !yan_is_digit((unsigned char)norm[k])) {
        if (yan_is_ascii_letter((unsigned char)norm[k])) return 0;
        ++k;
    }
    if (k >= nt || !yan_is_digit((unsigned char)norm[k])) return 0;

    int whole = 0, wlen = 0;
    while (k < nt && wlen < 4) {
        const char c = norm[k];
        if (yan_is_digit((unsigned char)c)) {
            whole = whole * 10 + (c - '0');
            ++wlen;
            ++k;
        } else if (c == 'o' && wlen > 0) {
            whole = whole * 10;
            ++wlen;
            ++k;
        } else {
            break;
        }
    }
    if (wlen == 0) return 0;

    int has_frac = 0, frac_m = 0;
    if (k + 1 < nt && (norm[k] == ',' || norm[k] == '.') &&
        (yan_is_digit((unsigned char)norm[k + 1]) ||
         (norm[k + 1] == 'o' && (k + 2 >= nt || !yan_is_ascii_letter((unsigned char)norm[k + 2]))))) {
        has_frac = 1;
        const int d1 = (norm[k + 1] == 'o') ? 0 : (norm[k + 1] - '0');
        k += 2;
        if (k < nt && yan_is_digit((unsigned char)norm[k])) {
            const int d2 = norm[k] - '0';
            frac_m = d1 * 100 + d2 * 10;
            ++k;
            while (k < nt && yan_is_digit((unsigned char)norm[k])) ++k;
        } else {
            frac_m = d1 * 100;
        }
    }

    /* Skip trailing commas/dots from OCR'd ellipsis "3,,," */
    while (k < nt && (norm[k] == ',' || norm[k] == '.' || norm[k] == ' ' || norm[k] == '\t')) ++k;

    char unit[8];
    int ulen = 0;
    while (k < nt && yan_is_ascii_letter((unsigned char)norm[k]) && ulen < 4)
        unit[ulen++] = norm[k++];
    unit[ulen] = '\0';
    if (k < nt && norm[k] == '/') return 0; /* reject km/h */

    int meters = 0;
    if (strcmp(unit, "km") == 0 || strcmp(unit, "kn") == 0 || strcmp(unit, "k") == 0) {
        meters = whole * 1000 + frac_m;
    } else if (!has_frac && (strcmp(unit, "m") == 0 || strcmp(unit, "rn") == 0 || strcmp(unit, "n") == 0)) {
        meters = whole;
    } else if (ulen == 0) {
        /* Truncated unit after "Długość: 3,…": >= 100 without fraction is meters, else kilometers */
        meters = (!has_frac && whole >= 100) ? whole : (whole * 1000 + frac_m);
    } else {
        return 0;
    }
    return (meters >= 100 && meters <= 50000) ? meters : 0;
}

static int yan_classify_icon_color(int r, int g, int b)
{
    r = yan_clamp_int(r, 0, 255);
    g = yan_clamp_int(g, 0, 255);
    b = yan_clamp_int(b, 0, 255);
    const int luma = (r * 77 + g * 150 + b * 29) >> 8;
    int mx = r > g ? r : g;
    if (b > mx) mx = b;
    int mn = r < g ? r : g;
    if (b < mn) mn = b;
    const int d = mx - mn;
    if (luma >= 165 && d <= 30) return YAN_COLOR_WHITE;
    if (mx < 90) return YAN_COLOR_UNKNOWN;
    if ((float)d < 0.40f * (float)mx) return YAN_COLOR_UNKNOWN;
    float h;
    if (mx == r) h = 60.0f * (float)(g - b) / (float)d;
    else if (mx == g) h = 60.0f * ((float)(b - r) / (float)d + 2.0f);
    else h = 60.0f * ((float)(r - g) / (float)d + 4.0f);
    if (h < 0.0f) h += 360.0f;
    if (h < 12.0f || h >= 330.0f) return YAN_COLOR_RED;
    if (h < 42.0f) return YAN_COLOR_ORANGE;
    if (h < 72.0f) return YAN_COLOR_YELLOW;
    if (h >= 80.0f && h < 175.0f) return YAN_COLOR_GREEN;
    if (h >= 190.0f && h < 255.0f) return YAN_COLOR_BLUE;
    return YAN_COLOR_UNKNOWN;
}

static const char* yan_category_from_color(int icon_color)
{
    switch (icon_color) {
    case YAN_COLOR_YELLOW: return "speed_camera";
    case YAN_COLOR_BLUE: return "speed_check";
    case YAN_COLOR_GREEN: return "inspection";
    case YAN_COLOR_ORANGE: return "hazard";
    case YAN_COLOR_WHITE: return "unmarked_police";
    default: return "";
    }
}

static const char* yan_label_pl(const char* category)
{
    if (category && category[0]) {
        for (int i = 0; i < YAN_NUM_CATEGORIES; ++i)
            if (strcmp(kYanCategories[i].id, category) == 0)
                return kYanCategories[i].label_pl;
    }
    return kYanCategories[YAN_NUM_CATEGORIES - 1].label_pl;
}

static int yan_color_of_category(const char* category)
{
    if (category && category[0]) {
        for (int i = 0; i < YAN_NUM_CATEGORIES; ++i)
            if (strcmp(kYanCategories[i].id, category) == 0)
                return kYanCategories[i].icon_color;
    }
    return YAN_COLOR_UNKNOWN;
}

static int yan_read_distance(const char* row_text, int* meters_out)
{
    if (!row_text) return 0;
    const size_t raw_len = strlen(row_text);
    const size_t n = raw_len < YAN_MAX_INPUT_BYTES ? raw_len : YAN_MAX_INPUT_BYTES;
    size_t i = 0;
    while (i < n && yan_is_space((unsigned char)row_text[i])) ++i;

    char int_part[8];
    int int_len = 0;
    while (i < n && yan_is_digit((unsigned char)row_text[i])) {
        if (int_len >= 4) return 0;
        int_part[int_len++] = row_text[i++];
    }
    int_part[int_len] = '\0';
    if (int_len == 0) return 0;
    /* reject leading zero on multi-digit integer like "05 m" */
    if (int_len > 1 && int_part[0] == '0') return 0;

    char frac_part[4];
    int frac_len = 0;
    int has_sep = 0;
    if (i < n && (row_text[i] == ',' || row_text[i] == '.')) {
        if (i + 1 >= n || !yan_is_digit((unsigned char)row_text[i + 1])) return 0;
        has_sep = 1;
        ++i;
        while (i < n && yan_is_digit((unsigned char)row_text[i])) {
            if (frac_len >= 2) return 0;
            frac_part[frac_len++] = row_text[i++];
        }
    }
    frac_part[frac_len] = '\0';

    while (i < n && (row_text[i] == ' ' || row_text[i] == '\t')) ++i;
    char unit[8];
    int unit_len = 0;
    while (i < n && yan_is_ascii_letter((unsigned char)row_text[i])) {
        if (unit_len >= 3) return 0;
        unsigned char c = (unsigned char)row_text[i++];
        unit[unit_len++] = (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : (char)c;
    }
    unit[unit_len] = '\0';
    if (i < n) {
        unsigned char c0 = (unsigned char)row_text[i];
        unsigned char c1 = (i + 1 < n) ? (unsigned char)row_text[i + 1] : 0;
        if (yan_polish_base(c0, c1) || c0 == '/') return 0;
    }

    int km = 0;
    if (strcmp(unit, "m") == 0 || strcmp(unit, "rn") == 0 || strcmp(unit, "n") == 0) km = 0;
    else if (strcmp(unit, "km") == 0 || strcmp(unit, "kn") == 0) km = 1;
    else return 0;

    const int whole = atoi(int_part);
    int meters = -1;
    if (km) {
        if (int_len > 2 || frac_len > 1) return 0;
        const int tenths = whole * 10 + (has_sep ? (frac_part[0] - '0') : 0);
        if (tenths < 1 || tenths > 999) return 0;
        meters = tenths * 100;
    } else {
        if (has_sep) return 0;
        if (whole < 1 || whole > 9999) return 0;
        meters = whole;
    }
    if (meters <= 0) return 0;
    if (meters_out) *meters_out = meters;
    return 1;
}

static inline void yan_format_distance(int meters, int comma, char* out, size_t out_sz)
{
    if (!out || out_sz == 0) return;
    if (meters < 0) {
        out[0] = '\0';
        return;
    }
    if (meters < 1000) {
        snprintf(out, out_sz, "%d m", meters);
        return;
    }
    const int tenths = (meters + 50) / 100;
    snprintf(out, out_sz, "%d%c%d km", tenths / 10, comma ? ',' : '.', tenths % 10);
}

/* ---- YUV 4:2:0 helpers & popup vision ----------------------------------------------- */

static inline void yan_yuv_to_rgb(int y, int u, int v, int* r, int* g, int* b)
{
    const int d = u - 128;
    const int e = v - 128;
    *r = yan_clamp_int(y + ((359 * e) >> 8), 0, 255);
    *g = yan_clamp_int(y - ((88 * d + 183 * e) >> 8), 0, 255);
    *b = yan_clamp_int(y + ((454 * d) >> 8), 0, 255);
}

static inline void yan_sample_rgb(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                                  int uvstride, int x, int y, int* r, int* g, int* b)
{
    const int yv = yp[y * ystride + x];
    const int u = up[(y >> 1) * uvstride + (x >> 1)];
    const int v = vp[(y >> 1) * uvstride + (x >> 1)];
    yan_yuv_to_rgb(yv, u, v, r, g, b);
}

static inline int yan_rgb_luma(int r, int g, int b)
{
    return (r * 77 + g * 150 + b * 29) >> 8;
}

static inline int yan_rgb_chroma(int r, int g, int b)
{
    int mx = r > g ? r : g;
    if (b > mx) mx = b;
    int mn = r < g ? r : g;
    if (b < mn) mn = b;
    return mx - mn;
}

/* CarPlay dock visibility on the left column (scaled from 160x720 on 1920x720). */
static int yan_carplay_visible_yuv(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                                   int uvstride, int w, int h)
{
    if (!yp || !up || !vp || w < 400 || h < 240) return 0;
    const float sx = (float)w / 1920.0f;
    const float sy = (float)h / 720.0f;
    const int dock_w = (int)(160.0f * sx + 0.5f);
    if (dock_w < 30) return 0;

    int hist[256];
    memset(hist, 0, sizeof(hist));
    int n = 0;
    const int dy0 = (int)(90.0f * sy), dy1 = (int)(600.0f * sy);
    const int dx0 = (int)(15.0f * sx), dx1 = (int)(135.0f * sx);
    const int step = sy < 0.75f ? 2 : 3;
    for (int y = dy0; y < dy1; y += step) {
        for (int x = dx0; x < dx1; x += step) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, x, y, &r, &g, &b);
            ++hist[yan_rgb_luma(r, g, b)];
            ++n;
        }
    }
    int med = 0, acc = 0;
    for (int i = 0; i < 256; ++i) {
        acc += hist[i];
        if (acc * 2 >= n) { med = i; break; }
    }
    if (med > 120) return 0;

    /* White status-bar clock near top of dock */
    int clock_px = 0, cx0 = dock_w, cx1 = -1;
    const int cy0 = (int)(15.0f * sy), cy1 = (int)(95.0f * sy);
    const int clx0 = (int)(8.0f * sx), clx1 = (int)(150.0f * sx);
    for (int y = cy0; y < cy1; ++y) {
        for (int x = clx0; x < clx1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, x, y, &r, &g, &b);
            if (yan_rgb_luma(r, g, b) >= 200 && yan_rgb_chroma(r, g, b) <= 40) {
                ++clock_px;
                if (x < cx0) cx0 = x;
                if (x > cx1) cx1 = x;
            }
        }
    }
    const float area_s = sx * sy;
    if (clock_px < (int)(60.0f * area_s) || clock_px > (int)(4000.0f * area_s) ||
        cx1 - cx0 < (int)(28.0f * sx))
        return 0;

    /* At least one saturated or bright app icon tile in the dock */
    int icon_px = 0;
    const int iy0 = (int)(140.0f * sy), iy1 = (int)(560.0f * sy);
    const int ix0 = (int)(10.0f * sx), ix1 = (int)(150.0f * sx);
    const int istep = sy < 0.75f ? 1 : 2;
    for (int y = iy0; y < iy1; y += istep) {
        for (int x = ix0; x < ix1; x += istep) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, x, y, &r, &g, &b);
            const int lu = yan_rgb_luma(r, g, b), ch = yan_rgb_chroma(r, g, b);
            if ((ch >= 80 && lu >= 60) || lu >= 215) ++icon_px;
        }
    }
    const float icon_scale = (istep == 1) ? (4.0f * area_s) : area_s;
    return icon_px >= (int)(150.0f * icon_scale);
}

struct yan_popup_reading {
    int valid;
    int night;
    int layout; /* 0 none, 1 Standard_Layout, 2 Distance_First_Layout */
    char category[32];
    char title_raw[YAN_MAX_TEXT_LEN + 1];
    char detail_raw[YAN_MAX_TEXT_LEN + 1];
    int dist_m;
    int limit_kmh;     /* enforced speed limit read from section-control detail row, 0 when none */
    int section_len_m; /* OPP section length in meters read from detail row, 0 when none */
    int icon_color;
    float score;
};

struct yan_blob {
    int n;
    int x0, y0, x1, y1;
};

static inline int yan_blob_w(const struct yan_blob* b) { return b->x1 - b->x0 + 1; }
static inline int yan_blob_h(const struct yan_blob* b) { return b->y1 - b->y0 + 1; }
static inline float yan_blob_cx(const struct yan_blob* b) { return 0.5f * (float)(b->x0 + b->x1); }
static inline float yan_blob_cy(const struct yan_blob* b) { return 0.5f * (float)(b->y0 + b->y1); }
static inline float yan_blob_r(const struct yan_blob* b) { return 0.25f * (float)(yan_blob_w(b) + yan_blob_h(b)); }

/* Lazily allocated work buffers for popup ROI (max 1300 x 170 = 221,000 px, ~2.2 MB) — single reader thread. */
#define YAN_ROI_MAX_W 1300
#define YAN_ROI_MAX_H 170
#define YAN_ROI_MAX_PX (YAN_ROI_MAX_W * YAN_ROI_MAX_H)

struct yan_work {
    uint8_t mask[YAN_ROI_MAX_PX];
    int queue[YAN_ROI_MAX_PX];
    int best_px[YAN_ROI_MAX_PX];
    uint8_t norm[YAN_ROI_MAX_PX];
};

static struct yan_work* g_yan_wk = NULL;

static int yan_wk_ensure(void)
{
    if (!g_yan_wk)
        g_yan_wk = (struct yan_work*)calloc(1, sizeof(*g_yan_wk));
    return g_yan_wk != NULL;
}

static inline void yan_wk_free(void)
{
    free(g_yan_wk);
    g_yan_wk = NULL;
}

static void yan_mask_clear_rect(uint8_t* buf, int stride, int x0, int y0, int x1, int y1)
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > stride) x1 = stride;
    if (x1 <= x0 || y1 <= y0) return;
    const size_t row_len = (size_t)(x1 - x0);
    for (int y = y0; y < y1; ++y)
        memset(buf + y * stride + x0, 0, row_len);
}

static struct yan_blob yan_largest_blob(int roi_w, int roi_h, int x0, int y0, int x1, int y1,
                                        int save_pixels, int* out_n_px)
{
    struct yan_blob best = {0, 0, 0, -1, -1};
    if (out_n_px) *out_n_px = 0;
    if (!g_yan_wk) return best;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > roi_w) x1 = roi_w;
    if (y1 > roi_h) y1 = roi_h;
    if (x1 <= x0 || y1 <= y0) return best;

    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            const int start = y * roi_w + x;
            if (g_yan_wk->mask[start] != 1) continue;
            struct yan_blob b = {0, x1, y1, -1, -1};
            int qn = 0;
            g_yan_wk->queue[qn++] = start;
            g_yan_wk->mask[start] = 2;
            for (int qi = 0; qi < qn; ++qi) {
                const int cur = g_yan_wk->queue[qi];
                const int cx = cur % roi_w, cy = cur / roi_w;
                ++b.n;
                if (cx < b.x0) b.x0 = cx;
                if (cx > b.x1) b.x1 = cx;
                if (cy < b.y0) b.y0 = cy;
                if (cy > b.y1) b.y1 = cy;
                for (int dy = -1; dy <= 1; ++dy) {
                    const int ny = cy + dy;
                    if (ny < y0 || ny >= y1) continue;
                    for (int dx = -1; dx <= 1; ++dx) {
                        const int nx = cx + dx;
                        if (nx < x0 || nx >= x1) continue;
                        const int ni = ny * roi_w + nx;
                        if (g_yan_wk->mask[ni] == 1) {
                            g_yan_wk->mask[ni] = 2;
                            g_yan_wk->queue[qn++] = ni;
                        }
                    }
                }
            }
            if (b.n > best.n) {
                best = b;
                if (save_pixels && out_n_px) {
                    memcpy(g_yan_wk->best_px, g_yan_wk->queue, sizeof(int) * (size_t)qn);
                    *out_n_px = qn;
                }
            }
        }
    }
    return best;
}

static float yan_ring_share_mask(int roi_w, int roi_h, float cx, float cy, float r_in, float r_out)
{
    int hit = 0, tot = 0;
    const float r_in2 = r_in * r_in, r_out2 = r_out * r_out;
    const int x0 = yan_clamp_int((int)(cx - r_out), 0, roi_w - 1);
    const int x1 = yan_clamp_int((int)(cx + r_out) + 1, 0, roi_w - 1);
    const int y0 = yan_clamp_int((int)(cy - r_out), 0, roi_h - 1);
    const int y1 = yan_clamp_int((int)(cy + r_out) + 1, 0, roi_h - 1);
    for (int y = y0; y <= y1; ++y) {
        const float dy = (float)y - cy;
        const float dy2 = dy * dy;
        for (int x = x0; x <= x1; ++x) {
            const float dx = (float)x - cx;
            const float d2 = dx * dx + dy2;
            if (d2 < r_in2 || d2 > r_out2) continue;
            ++tot;
            if (g_yan_wk->mask[y * roi_w + x] != 0) ++hit;
        }
    }
    return tot > 0 ? (float)hit / (float)tot : 1.0f;
}

static int yan_round_blob_ok(const struct yan_blob* b, int dmin, int dmax, float min_fill)
{
    if (b->n <= 0) return 0;
    const int bw = yan_blob_w(b), bh = yan_blob_h(b);
    if (bw < dmin || bw > dmax || bh < dmin || bh > dmax) return 0;
    const int diff_lim = (bw / 6 > 6) ? (bw / 6) : 6;
    if (abs(bw - bh) > diff_lim) return 0;
    const float r = yan_blob_r(b);
    return (float)b->n >= min_fill * 3.14159265f * r * r;
}

/* Match a glyph box in g_yan_wk->norm against yan_font_tpl (8x12 zero-mean cosine). */
static char yan_match_glyph(int roi_w, int x0, int y0, int x1, int y1,
                            const char* allowed, float cap_ratio, float* out_score)
{
    static float g_yan_tpl_inv_norm[YAN_NFONT_GLYPHS];
    static int g_yan_tpl_ready = 0;
    if (!g_yan_tpl_ready) {
        for (int t = 0; t < YAN_NFONT_GLYPHS; ++t) {
            float tss = 0.0f;
            const signed char* tp = yan_font_tpl[t];
            for (int i = 0; i < 96; ++i) {
                const float tv = (float)tp[i];
                tss += tv * tv;
            }
            g_yan_tpl_inv_norm[t] = tss > 1e-6f ? (1.0f / sqrtf(tss)) : 0.0f;
        }
        g_yan_tpl_ready = 1;
    }

    const int bw_raw = x1 - x0 + 1;
    const int bh = y1 - y0 + 1;
    if (bw_raw <= 0 || bh <= 0) {
        if (out_score) *out_score = 0.0f;
        return '?';
    }
    const float pad_bw = (bw_raw * 100 < bh * 55) ? (bh * 0.55f) : (float)bw_raw;
    const float bx0 = 0.5f * (float)(x0 + x1) - 0.5f * pad_bw;
    const float by0 = (float)y0;
    float g[96];
    float mean = 0.0f;
    for (int cy = 0; cy < 12; ++cy) {
        for (int cx = 0; cx < 8; ++cx) {
            float acc = 0.0f;
            for (int sy = 0; sy < 3; ++sy) {
                const int iy = yan_clamp_int((int)(by0 + ((cy * 3 + sy) * 2 + 1) * (float)bh / 72.0f), y0, y1);
                for (int sx = 0; sx < 3; ++sx) {
                    const float fx = bx0 + ((cx * 3 + sx) * 2 + 1) * pad_bw / 48.0f;
                    if (fx < (float)x0 - 0.5f || fx > (float)x1 + 0.5f) {
                        acc += 0.0f;
                    } else {
                        const int ix = yan_clamp_int((int)(fx + 0.5f), x0, x1);
                        acc += (float)g_yan_wk->norm[iy * roi_w + ix] / 255.0f;
                    }
                }
            }
            const float cell = acc * (1.0f / 9.0f);
            g[cy * 8 + cx] = cell;
            mean += cell;
        }
    }
    mean *= (1.0f / 96.0f);
    float ss = 0.0f;
    for (int i = 0; i < 96; ++i) {
        g[i] -= mean;
        ss += g[i] * g[i];
    }
    if (ss < 1e-4f) {
        if (out_score) *out_score = 0.0f;
        return '?';
    }
    const float inv_n = 1.0f / sqrtf(ss);
    const int obs_asp = (bw_raw * 1000) / bh;
    const int obs_relh = (int)(cap_ratio * 1000.0f + 0.5f);

    char best_ch = '?';
    float best_sc = -1.0f;
    for (int t = 0; t < YAN_NFONT_GLYPHS; ++t) {
        const char ch = yan_font_ch[t];
        if (allowed && !strchr(allowed, ch)) continue;
        float dot = 0.0f;
        const signed char* tp = yan_font_tpl[t];
        for (int i = 0; i < 96; ++i)
            dot += g[i] * (float)tp[i];
        float sc = dot * inv_n * g_yan_tpl_inv_norm[t];
        /* Mild aspect and relative-height penalties to separate I/l/1 and c/C/o/O */
        const int da = abs(obs_asp - yan_font_aspect[t]);
        if (da > 220) sc -= (float)(da - 220) * 0.0005f;
        const int dh = abs(obs_relh - yan_font_relh[t]);
        if (dh > 260) sc -= (float)(dh - 260) * 0.0004f;
        if (sc > best_sc) {
            best_sc = sc;
            best_ch = ch;
        }
    }
    if (out_score) *out_score = best_sc;
    return best_sc >= 0.42f ? best_ch : '?';
}

struct yan_box {
    int x0, y0, x1, y1;
};

/* Segment horizontal glyph boxes in g_yan_wk->norm[y0..y1) x [x0..x1). */
static int yan_segment_row_boxes(int roi_w, int x0, int y0, int x1, int y1, int th,
                                 struct yan_box* out, int max_out)
{
    int nb = 0;
    int in_b = 0, bx0 = 0;
    for (int x = x0; x <= x1; ++x) {
        int hit = 0;
        if (x < x1) {
            for (int y = y0; y < y1; ++y)
                if (g_yan_wk->norm[y * roi_w + x] >= th) { hit = 1; break; }
        }
        if (hit && !in_b) {
            in_b = 1;
            bx0 = x;
        } else if (!hit && in_b) {
            in_b = 0;
            int bx1 = x - 1;
            int by0 = y1, by1 = -1;
            for (int yy = y0; yy < y1; ++yy) {
                for (int xx = bx0; xx <= bx1; ++xx) {
                    if (g_yan_wk->norm[yy * roi_w + xx] >= th) {
                        if (yy < by0) by0 = yy;
                        if (yy > by1) by1 = yy;
                    }
                }
            }
            if (by1 >= by0 && nb < max_out) {
                const int bw = bx1 - bx0 + 1, bh = by1 - by0 + 1;
                if (bw >= 2 && bh >= 2) {
                    out[nb].x0 = bx0;
                    out[nb].y0 = by0;
                    out[nb].x1 = bx1;
                    out[nb].y1 = by1;
                    ++nb;
                }
            }
        }
    }
    return nb;
}

static int yan_ocr_text_row(int roi_w, int x0, int x1, int y0, int y1, char* out_txt, size_t out_sz)
{
    out_txt[0] = '\0';
    if (x1 - x0 < 8 || y1 - y0 < 8) return 0;
    struct yan_box boxes[80];
    const int nb = yan_segment_row_boxes(roi_w, x0, y0, x1, y1, 120, boxes, 80);
    if (nb < 2) return 0;

    int max_bh = 0;
    for (int i = 0; i < nb; ++i) {
        const int bh = boxes[i].y1 - boxes[i].y0 + 1;
        if (bh > max_bh) max_bh = bh;
    }
    if (max_bh < 7) return 0;

    size_t len = 0;
    int prev_r = -1, matched = 0, total = 0;
    const int space_gap = (max_bh * 34 / 100 > 3) ? (max_bh * 34 / 100) : 3;
    for (int i = 0; i < nb && len + 2 < out_sz; ++i) {
        const int bw = boxes[i].x1 - boxes[i].x0 + 1;
        const int bh = boxes[i].y1 - boxes[i].y0 + 1;
        const float cap_r = (float)bh / (float)max_bh;
        if (prev_r >= 0 && boxes[i].x0 - prev_r > space_gap && len > 0 && out_txt[len - 1] != ' ')
            out_txt[len++] = ' ';
        prev_r = boxes[i].x1;
        if (cap_r < 0.34f) {
            if (boxes[i].y0 > y0 + (y1 - y0) / 2 && bw <= max_bh / 2)
                out_txt[len++] = ',';
            continue;
        }
        ++total;
        float sc = 0.0f;
        const char ch = yan_match_glyph(roi_w, boxes[i].x0, boxes[i].y0, boxes[i].x1, boxes[i].y1,
                                        NULL, cap_r, &sc);
        if (ch != '?') {
            out_txt[len++] = ch;
            ++matched;
        }
    }
    out_txt[len] = '\0';
    return matched >= 2 && matched * 2 >= total;
}

static int yan_ocr_distance_row(int roi_w, int x0, int x1, int y0, int y1,
                                int* meters_out, float* score_out)
{
    if (meters_out) *meters_out = -1;
    if (score_out) *score_out = 0.0f;
    if (x1 - x0 < 8 || y1 - y0 < 8) return 0;
    struct yan_box boxes[32];
    const int nb = yan_segment_row_boxes(roi_w, x0, y0, x1, y1, 115, boxes, 32);
    if (nb < 2) return 0;

    int max_bh = 0;
    for (int i = 0; i < nb; ++i) {
        const int bh = boxes[i].y1 - boxes[i].y0 + 1;
        if (bh > max_bh) max_bh = bh;
    }
    if (max_bh < 7) return 0;

    char txt[24];
    int len = 0, seen_space = 0, prev_r = -1, prev_was_sep = 0, n = 0, after_space_boxes = 0;
    float sc_sum = 0.0f;
    const int space_gap = (max_bh * 38 / 100 > 3) ? (max_bh * 38 / 100) : 3;
    for (int i = 0; i < nb && len < 14; ++i) {
        const int bh = boxes[i].y1 - boxes[i].y0 + 1;
        const float cap_r = (float)bh / (float)max_bh;
        const int is_sep = (!seen_space && cap_r < 0.48f && boxes[i].y0 >= y0 + (y1 - y0) / 2);
        const int gap_lim = prev_was_sep ? (max_bh * 68 / 100) : space_gap;
        if (!is_sep && prev_r >= 0 && boxes[i].x0 - prev_r > gap_lim) {
            if (seen_space) break;
            txt[len++] = ' ';
            seen_space = 1;
        }
        prev_r = boxes[i].x1;
        prev_was_sep = 0;
        if (is_sep) {
            txt[len++] = ',';
            prev_was_sep = 1;
            continue;
        }
        if (seen_space) {
            if (cap_r < 0.36f) continue;
            ++after_space_boxes;
        }
        const char* allow = !seen_space ? "0123456789" : "mk";
        float sc = 0.0f;
        const char ch = yan_match_glyph(roi_w, boxes[i].x0, boxes[i].y0, boxes[i].x1, boxes[i].y1,
                                        allow, cap_r, &sc);
        if (ch != '?') {
            txt[len++] = ch;
            sc_sum += sc;
            ++n;
        }
    }
    txt[len] = '\0';
    const float mean_sc = n > 0 ? sc_sum / (float)n : 0.0f;
    if (score_out) *score_out = mean_sc;
    if (n >= 2 && yan_read_distance(txt, meters_out)) return 1;
    /* Handle small-font 'm' split or dropped after space (e.g. "1,7 k" -> "1,7 km", "450 " -> "450 m") */
    if (n >= 2 && seen_space) {
        char norm[24];
        int nl = 0, in_u = 0, has_sep = 0;
        for (int i = 0; i < len && nl < 21; ++i) {
            if (txt[i] == ',') has_sep = 1;
            if (txt[i] == ' ') in_u = 1;
            if (in_u && nl > 0 && norm[nl - 1] == txt[i]) continue;
            norm[nl++] = txt[i];
        }
        if (nl >= 2 && norm[nl - 2] == ' ' && norm[nl - 1] == 'k') {
            norm[nl++] = 'm';
        } else if (nl >= 2 && norm[nl - 1] == ' ' && after_space_boxes >= 1) {
            if (has_sep) { norm[nl++] = 'k'; norm[nl++] = 'm'; }
            else { norm[nl++] = 'm'; }
        }
        norm[nl] = '\0';
        if (yan_read_distance(norm, meters_out)) return 1;
    }
    return 0;
}

static void yan_read_fullscreen_popup_yuv(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                                          int uvstride, int w, int h, struct yan_popup_reading* out)
{
    memset(out, 0, sizeof(*out));
    out->dist_m = -1;
    if (!yp || !up || !vp || w < 400 || h < 240) return;

    const float sx = (float)w / 1920.0f;
    const float sy = (float)h / 720.0f;
    const int crop_x = (int)(400.0f * sx + 0.5f);
    const int crop_y = (int)(541.0f * sy + 0.5f);
    int roi_w = (int)(1264.0f * sx + 0.5f);
    int roi_h = (int)(160.0f * sy + 0.5f);
    if (crop_x + roi_w > w) roi_w = w - crop_x;
    if (crop_y + roi_h > h) roi_h = h - crop_y;
    if (roi_w < 200 || roi_h < 50 || roi_w > YAN_ROI_MAX_W || roi_h > YAN_ROI_MAX_H) return;
    if (!yan_wk_ensure()) return;

    /* 1. Popup background median luma & IQR */
    int hist[256];
    memset(hist, 0, sizeof(hist));
    int bgn = 0;
    const int bgy0 = (int)(25.0f * sy), bgy1 = (int)(130.0f * sy);
    const int bgx1a = (int)(152.0f * sx), bgx1b = (int)(166.0f * sx);
    const int bgx2a = (int)(1090.0f * sx), bgx2b = (int)(1112.0f * sx);
    for (int y = bgy0; y < bgy1 && y < roi_h; y += 2) {
        for (int x = bgx1a; x < bgx1b && x < roi_w; x += 2) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            ++hist[yan_rgb_luma(r, g, b)];
            ++bgn;
        }
        for (int x = bgx2a; x < bgx2b && x < roi_w; x += 2) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            ++hist[yan_rgb_luma(r, g, b)];
            ++bgn;
        }
    }
    const int topy0 = (int)(10.0f * sy), topy1 = (int)(22.0f * sy);
    const int topx0 = (int)(300.0f * sx), topx1 = (int)(1000.0f * sx);
    for (int y = topy0; y < topy1 && y < roi_h; y += 2) {
        for (int x = topx0; x < topx1 && x < roi_w; x += 6) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            ++hist[yan_rgb_luma(r, g, b)];
            ++bgn;
        }
    }
    if (bgn < 20) return;
    int bg_q1 = 0, bg_l = 0, bg_q3 = 0, acc = 0;
    for (int i = 0; i < 256; ++i) {
        acc += hist[i];
        if (!bg_q1 && acc * 4 >= bgn) bg_q1 = i;
        if (!bg_l && acc * 2 >= bgn) bg_l = i;
        if (!bg_q3 && acc * 4 >= bgn * 3) { bg_q3 = i; break; }
    }
    if (bg_l > 160 || (bg_q3 - bg_q1) > 45) return;
    const int night = bg_l < 55;

    const int ay0 = (int)(12.0f * sy), ay1 = yan_clamp_int((int)(146.0f * sy), 1, roi_h);
    const int icon_x0 = (int)(36.0f * sx), icon_x1 = yan_clamp_int((int)(168.0f * sx), 1, roi_w);
    const int disk_x0 = (int)(150.0f * sx), disk_x1 = yan_clamp_int((int)(282.0f * sx), 1, roi_w);
    const int btn_x0 = (int)(1070.0f * sx), btn_x1 = yan_clamp_int((int)(1252.0f * sx), 1, roi_w);
    const int text_x0_min = (int)(280.0f * sx);

    /* 2. Event_Icon disk: single-pass HSV scan, fallback to bright neutral white/grey disk */
    const float ds = (sx < sy) ? sx : sy;
    const int ring_pad = (int)(16.0f * ds) + 2;
    const int dy_p0 = (ay0 - ring_pad > 0) ? (ay0 - ring_pad) : 0;
    const int dy_p1 = (ay1 + ring_pad < roi_h) ? (ay1 + ring_pad) : roi_h;
    const int dx_p0 = (disk_x0 - ring_pad > 0) ? (disk_x0 - ring_pad) : 0;
    const int dx_p1 = (disk_x1 + ring_pad < roi_w) ? (disk_x1 + ring_pad) : roi_w;
    yan_mask_clear_rect(g_yan_wk->mask, roi_w, dx_p0, dy_p0, dx_p1, dy_p1);

    int chist[6] = {0, 0, 0, 0, 0, 0};
    for (int y = ay0; y < ay1; ++y) {
        for (int x = disk_x0; x < disk_x1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            const int c = yan_classify_icon_color(r, g, b);
            if (c >= YAN_COLOR_YELLOW && c <= YAN_COLOR_RED) {
                ++chist[c];
                g_yan_wk->mask[y * roi_w + x] = (uint8_t)c;
            }
        }
    }
    int disk_c = 0;
    for (int c = 1; c < 6; ++c)
        if (chist[c] > chist[disk_c]) disk_c = c;

    const int d_min = (int)(62.0f * ds), d_max = (int)(100.0f * ds + 1.5f);
    struct yan_blob disk = {0, 0, 0, -1, -1};
    int disk_npx = 0, disk_found = 0;

    if (disk_c > 0) {
        const uint8_t target = (uint8_t)disk_c;
        for (int y = ay0; y < ay1; ++y) {
            uint8_t* row = g_yan_wk->mask + y * roi_w;
            for (int x = disk_x0; x < disk_x1; ++x)
                row[x] = (row[x] == target) ? 1 : 0;
        }
        disk = yan_largest_blob(roi_w, roi_h, disk_x0, ay0, disk_x1, ay1, 1, &disk_npx);
        if (yan_round_blob_ok(&disk, d_min, d_max, 0.50f) &&
            yan_ring_share_mask(roi_w, roi_h, yan_blob_cx(&disk), yan_blob_cy(&disk),
                                yan_blob_r(&disk) + 5.0f * ds, yan_blob_r(&disk) + 12.0f * ds) <= 0.08f)
            disk_found = 1;
    }
    if (!disk_found) {
        const int w_min = (bg_l + 50 > 165) ? (bg_l + 50) : 165;
        yan_mask_clear_rect(g_yan_wk->mask, roi_w, dx_p0, dy_p0, dx_p1, dy_p1);
        for (int y = ay0; y < ay1; ++y)
            for (int x = disk_x0; x < disk_x1; ++x) {
                int r, g, b;
                yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
                if (yan_rgb_luma(r, g, b) >= w_min && yan_rgb_chroma(r, g, b) <= 30)
                    g_yan_wk->mask[y * roi_w + x] = 1;
            }
        disk = yan_largest_blob(roi_w, roi_h, disk_x0, ay0, disk_x1, ay1, 1, &disk_npx);
        if (yan_round_blob_ok(&disk, d_min, d_max, 0.50f) &&
            yan_ring_share_mask(roi_w, roi_h, yan_blob_cx(&disk), yan_blob_cy(&disk),
                                yan_blob_r(&disk) + 5.0f * ds, yan_blob_r(&disk) + 12.0f * ds) <= 0.08f)
            disk_found = 1;
    }
    if (!disk_found) return;

    /* 3. Round light-grey button with chevron on the right */
    {
        const int bx_p0 = (btn_x0 - ring_pad > 0) ? (btn_x0 - ring_pad) : 0;
        const int bx_p1 = (btn_x1 + ring_pad < roi_w) ? (btn_x1 + ring_pad) : roi_w;
        yan_mask_clear_rect(g_yan_wk->mask, roi_w, bx_p0, dy_p0, bx_p1, dy_p1);
    }
    for (int y = ay0; y < ay1; ++y)
        for (int x = btn_x0; x < btn_x1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            if (yan_rgb_luma(r, g, b) >= 150 && yan_rgb_chroma(r, g, b) <= 30)
                g_yan_wk->mask[y * roi_w + x] = 1;
        }
    const struct yan_blob btn = yan_largest_blob(roi_w, roi_h, btn_x0, ay0, btn_x1, ay1, 0, NULL);
    if (!yan_round_blob_ok(&btn, (int)(66.0f * ds), (int)(104.0f * ds + 1.5f), 0.72f)) return;
    if (yan_ring_share_mask(roi_w, roi_h, yan_blob_cx(&btn), yan_blob_cy(&btn),
                            yan_blob_r(&btn) + 5.0f * ds, yan_blob_r(&btn) + 12.0f * ds) > 0.10f)
        return;
    if (fabsf(yan_blob_cy(&btn) - yan_blob_cy(&disk)) > 14.0f * sy) return;

    /* 4. Left Yanosik app icon: neutral rounded square clearly darker or brighter than popup */
    yan_mask_clear_rect(g_yan_wk->mask, roi_w, icon_x0, ay0, icon_x1, ay1);
    for (int y = ay0; y < ay1; ++y)
        for (int x = icon_x0; x < icon_x1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            const int l = yan_rgb_luma(r, g, b);
            /* BT.601 limited-range H.264 YUV compresses contrast by ~0.86x (219/255),
             * so allow 35 luma delta (vs 45 in full-range RGB) for the dark/white app icon. */
            if (abs(l - bg_l) >= 35 && (l <= 65 || l >= 195) && yan_rgb_chroma(r, g, b) <= 30)
                g_yan_wk->mask[y * roi_w + x] = 1;
        }
    const struct yan_blob app = yan_largest_blob(roi_w, roi_h, icon_x0, ay0, icon_x1, ay1, 0, NULL);
    const int aw = yan_blob_w(&app), ah = yan_blob_h(&app);
    if (app.n <= 0 || aw < (int)(66.0f * ds) || aw > (int)(104.0f * ds + 1.5f) ||
        ah < (int)(66.0f * ds) || ah > (int)(104.0f * ds + 1.5f) ||
        abs(aw - ah) > (int)(10.0f * ds + 2.0f) ||
        (float)app.n < 0.55f * (float)(aw * ah) ||
        fabsf(yan_blob_cy(&app) - yan_blob_cy(&disk)) > 14.0f * sy ||
        disk.x0 - app.x1 < (int)(10.0f * sx))
        return;

    /* Per-channel median RGB over disk pixels */
    {
        int rh[256], gh[256], bh[256];
        memset(rh, 0, sizeof(rh));
        memset(gh, 0, sizeof(gh));
        memset(bh, 0, sizeof(bh));
        for (int i = 0; i < disk_npx; ++i) {
            const int off = g_yan_wk->best_px[i];
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride,
                           crop_x + (off % roi_w), crop_y + (off / roi_w), &r, &g, &b);
            ++rh[r]; ++gh[g]; ++bh[b];
        }
        int med[3] = {0, 0, 0};
        const int* hs[3] = {rh, gh, bh};
        for (int k = 0; k < 3; ++k) {
            int s = 0;
            for (int v = 0; v < 256; ++v) {
                s += hs[k][v];
                if (s * 2 >= disk_npx) { med[k] = v; break; }
            }
        }
        out->icon_color = yan_classify_icon_color(med[0], med[1], med[2]);
    }

    /* 5. White text block between disk and button */
    const int tx0 = (disk.x1 + (int)(14.0f * sx) > text_x0_min) ? (disk.x1 + (int)(14.0f * sx)) : text_x0_min;
    const int tx1 = btn.x0 - (int)(10.0f * sx);
    if (tx1 - tx0 < (int)(100.0f * sx)) return;
    const int ty0 = (int)(4.0f * sy);
    const int ty1 = yan_clamp_int((int)(148.0f * sy), ty0 + 10, roi_h);

    yan_mask_clear_rect(g_yan_wk->norm, roi_w, tx0, ty0, tx1, ty1);
    const int lo = bg_l + 25;
    const int span = (235 - lo > 60) ? (235 - lo) : 60;
    int row_hits[YAN_ROI_MAX_H];
    memset(row_hits, 0, sizeof(row_hits));
    for (int y = ty0; y < ty1; ++y) {
        for (int x = tx0; x < tx1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            if (yan_rgb_chroma(r, g, b) > 40) continue;
            const int v = yan_clamp_int((yan_rgb_luma(r, g, b) - lo) * 255 / span, 0, 255);
            g_yan_wk->norm[y * roi_w + x] = (uint8_t)v;
            if (v >= 128) ++row_hits[y];
        }
    }

    int band_y0[4], band_y1[4], nbands = 0;
    {
        int s = -1, gap = 0;
        const int min_band_h = (int)(12.0f * sy) > 6 ? (int)(12.0f * sy) : 6;
        const int max_gap = sy < 0.75f ? 2 : 3;
        for (int y = ty0; y <= ty1; ++y) {
            const int on = (y < ty1 && row_hits[y] >= 2);
            if (on) {
                if (s < 0) s = y;
                gap = 0;
            } else if (s >= 0 && (++gap >= max_gap || y == ty1)) {
                const int e = y - gap + 1;
                if (e - s >= min_band_h && nbands < 4) {
                    band_y0[nbands] = s;
                    band_y1[nbands] = e;
                    ++nbands;
                }
                s = -1;
                gap = 0;
            }
        }
    }
    if (nbands == 1 && band_y1[0] - band_y0[0] >= (int)(70.0f * sy)) {
        const int b0 = band_y0[0], b1 = band_y1[0];
        int cut = (b0 + b1) / 2, best = 1 << 30;
        for (int y = b0 + (b1 - b0) / 3; y < b1 - (b1 - b0) / 3; ++y) {
            if (row_hits[y] < best) { best = row_hits[y]; cut = y; }
        }
        band_y0[0] = b0; band_y1[0] = cut;
        band_y0[1] = cut + 1; band_y1[1] = b1;
        nbands = 2;
    }
    if (nbands == 0) return;

    out->valid = 1;
    out->night = night;
    out->layout = 1;
    if (nbands < 2) return;

    /* Trim detail row before the first colored blob (direction-arrow emoji) */
    int detail_x1 = tx1;
    for (int x = tx0, run = 0; x < tx1; ++x) {
        int c = 0;
        for (int y = band_y0[1]; y < band_y1[1]; ++y) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            if (yan_rgb_chroma(r, g, b) > 40 && yan_rgb_luma(r, g, b) > 70) ++c;
        }
        run = (c >= (sy < 0.75f ? 3 : 4)) ? (run + 1) : 0;
        if (run >= 3) {
            detail_x1 = x - run - 3;
            if (detail_x1 < tx0) detail_x1 = tx0;
            break;
        }
    }

    char title_buf[YAN_MAX_TEXT_LEN + 1], detail_buf[YAN_MAX_TEXT_LEN + 1];
    const int title_ok = yan_ocr_text_row(roi_w, tx0, tx1, band_y0[0], band_y1[0], title_buf, sizeof(title_buf));
    const int detail_ok = yan_ocr_text_row(roi_w, tx0, detail_x1, band_y0[1], band_y1[1], detail_buf, sizeof(detail_buf));
    if (title_ok) snprintf(out->title_raw, sizeof(out->title_raw), "%s", title_buf);
    if (detail_ok) snprintf(out->detail_raw, sizeof(out->detail_raw), "%s", detail_buf);

    /* Distance_First_Layout (layout 2): title row is a distance (e.g. "1,1 km") */
    int title_m = -1;
    float title_sc = 0.0f;
    const int title_d_ok = yan_ocr_distance_row(roi_w, tx0, tx1, band_y0[0], band_y1[0], &title_m, &title_sc);
    const int title_digit = title_ok && title_buf[0] >= '0' && title_buf[0] <= '9';
    if (title_d_ok && title_sc >= 0.60f && (title_digit || title_sc >= 0.75f)) {
        out->score = title_sc;
    } else if (!(title_ok && yan_read_distance(title_buf, &title_m))) {
        title_m = -1;
    }

    if (title_m > 0) {
        out->layout = 2;
        out->dist_m = title_m;
        const char* cat = "";
        if (detail_ok && yan_detail_is_section_control(detail_buf)) cat = "section_control";
        else if (detail_ok) cat = yan_match_category_by_title(detail_buf);
        if (!cat[0]) cat = yan_category_from_color(out->icon_color);
        if (!cat[0]) cat = "other";
        snprintf(out->category, sizeof(out->category), "%s", cat);
        if (detail_ok && strcmp(cat, "section_control") == 0) {
            out->limit_kmh = yan_detail_read_speed_limit(detail_buf);
            out->section_len_m = yan_detail_read_section_length_m(detail_buf);
        }
        return;
    }

    /* Standard_Layout (layout 1): title = category, detail = distance */
    int detail_m = -1;
    float detail_sc = 0.0f;
    if (yan_ocr_distance_row(roi_w, tx0, detail_x1, band_y0[1], band_y1[1], &detail_m, &detail_sc)) {
        out->dist_m = detail_m;
        out->score = detail_sc;
    } else if (detail_ok && yan_read_distance(detail_buf, &detail_m)) {
        out->dist_m = detail_m;
    }
    if (!title_ok) {
        /* Fallback to icon color if title OCR failed on a downscaled frame */
        const char* ccat = yan_category_from_color(out->icon_color);
        if (ccat[0]) snprintf(out->category, sizeof(out->category), "%s", ccat);
        return;
    }
    const char* cat = yan_match_category_by_title(title_buf);
    if (!cat[0]) cat = yan_category_from_color(out->icon_color);
    if (!cat[0]) cat = "other";
    snprintf(out->category, sizeof(out->category), "%s", cat);
    if (detail_ok && strcmp(cat, "section_control") == 0) {
        out->limit_kmh = yan_detail_read_speed_limit(detail_buf);
        out->section_len_m = yan_detail_read_section_length_m(detail_buf);
    }
}

/* CarPlay Dashboard (split-screen) vertical alert pill on right edge of Yanosik map card:
 * Colored icon circle (x ~ 0.556..0.598, y ~ 0.392..0.508) over a dark pill body with white
 * distance text (e.g. "1.7 km" / "450 m") and direction arrow underneath. */
static void yan_read_dashboard_pill_yuv(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                                        int uvstride, int w, int h, struct yan_popup_reading* out)
{
    if (!yp || !up || !vp || w < 640 || h < 240) return;
    if (!yan_wk_ensure()) return;

    const int crop_x = yan_clamp_int((int)(w * 0.530f), 0, w - 1);
    const int crop_y = yan_clamp_int((int)(h * 0.340f), 0, h - 1);
    int roi_w = (int)(w * 0.095f);
    int roi_h = (int)(h * 0.350f);
    if (roi_h > YAN_ROI_MAX_H) roi_h = YAN_ROI_MAX_H;
    if (crop_x + roi_w > w) roi_w = w - crop_x;
    if (crop_y + roi_h > h) roi_h = h - crop_y;
    if (roi_w < 24 || roi_h < 48 || roi_w > YAN_ROI_MAX_W || roi_h > YAN_ROI_MAX_H) return;

    /* 1. Find largest connected chromatic circle in upper 70% of ROI (immune to stray map roads/red speedo) */
    const int scan_h = (int)(roi_h * 0.72f);
    const int min_cw = (int)(w * 0.028f), max_cw = (int)(w * 0.070f);
    const int min_ch = (int)(h * 0.075f), max_ch = (int)(h * 0.180f);
    int best_c = YAN_COLOR_UNKNOWN, best_n = 0;
    int cx0 = 0, cy0 = 0, cx1 = 0, cy1 = 0;

    for (int c = YAN_COLOR_YELLOW; c <= YAN_COLOR_RED; ++c) {
        yan_mask_clear_rect(g_yan_wk->mask, roi_w, 0, 0, roi_w, scan_h);
        int total_c = 0;
        for (int y = 0; y < scan_h; ++y) {
            for (int x = 0; x < roi_w; ++x) {
                int r, g, b;
                yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
                if (yan_classify_icon_color(r, g, b) == c) {
                    /* Reject dark-navy "S ...." statistical/zone badge (real Yanosik police blue is bright b >= 165) */
                    if (c == YAN_COLOR_BLUE && b < 165) continue;
                    g_yan_wk->mask[y * roi_w + x] = 1;
                    ++total_c;
                }
            }
        }
        if (total_c < (min_cw * min_ch) / 4) continue;

        /* 4-connected component BFS to isolate the actual circular icon */
        for (int sy = 0; sy < scan_h; ++sy) {
            for (int sx = 0; sx < roi_w; ++sx) {
                if (g_yan_wk->mask[sy * roi_w + sx] != 1) continue;
                int qh = 0, qt = 0;
                int bx0 = sx, bx1 = sx, by0 = sy, by1 = sy;
                g_yan_wk->mask[sy * roi_w + sx] = 2;
                g_yan_wk->queue[qt++] = sy * roi_w + sx;
                while (qh < qt) {
                    const int cur = g_yan_wk->queue[qh++];
                    const int qx = cur % roi_w, qy = cur / roi_w;
                    if (qx < bx0) bx0 = qx;
                    if (qx > bx1) bx1 = qx;
                    if (qy < by0) by0 = qy;
                    if (qy > by1) by1 = qy;
                    static const int dx[4] = {-1, 1, 0, 0};
                    static const int dy[4] = {0, 0, -1, 1};
                    for (int k = 0; k < 4; ++k) {
                        const int nx = qx + dx[k], ny = qy + dy[k];
                        if (nx >= 0 && nx < roi_w && ny >= 0 && ny < scan_h &&
                            g_yan_wk->mask[ny * roi_w + nx] == 1) {
                            g_yan_wk->mask[ny * roi_w + nx] = 2;
                            g_yan_wk->queue[qt++] = ny * roi_w + nx;
                        }
                    }
                }
                const int bw = bx1 - bx0 + 1, bh = by1 - by0 + 1;
                if (bw >= min_cw && bw <= max_cw && bh >= min_ch && bh <= max_ch &&
                    qt * 4 >= bw * bh && qt > best_n) {
                    best_n = qt;
                    best_c = c;
                    cx0 = bx0; cy0 = by0; cx1 = bx1; cy1 = by1;
                }
            }
        }
    }
    if (best_c == YAN_COLOR_UNKNOWN) return;
    const int cw = cx1 - cx0 + 1, ch = cy1 - cy0 + 1;

    /* Require crisp interior pictogram inside the colored circle:
     * white on blue/red/orange/green circles, black (or white) on yellow circles (Fotoradar / Prace drogowe) */
    int glyph_in = 0;
    for (int y = cy0; y <= cy1; ++y) {
        for (int x = cx0; x <= cx1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            const int luma = yan_rgb_luma(r, g, b);
            const int chrm = yan_rgb_chroma(r, g, b);
            if (chrm < 55 && (luma > 180 || (best_c == YAN_COLOR_YELLOW && luma < 85)))
                ++glyph_in;
        }
    }
    if (glyph_in * 25 < cw * ch) return; /* >= 4% interior pictogram inside icon */

    /* 2. Verify dark vertical pill body directly below the circle */
    const int px0 = yan_clamp_int(cx0 - 3, 0, roi_w - 1);
    const int px1 = yan_clamp_int(cx1 + 3, px0 + 1, roi_w - 1);
    const int py0 = yan_clamp_int(cy1 + 1, 0, roi_h - 1);
    const int py1 = yan_clamp_int(cy1 + (int)(h * 0.165f), py0 + 1, roi_h - 1);
    int dark_px = 0, pill_area = (px1 - px0 + 1) * (py1 - py0 + 1);
    for (int y = py0; y <= py1; ++y) {
        for (int x = px0; x <= px1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            if (yan_rgb_luma(r, g, b) < 60 && yan_rgb_chroma(r, g, b) < 40) ++dark_px;
        }
    }
    if (pill_area <= 0 || dark_px * 100 < pill_area * 45) return;

    /* 3. Extract white distance text band directly below circle */
    const int dy0 = py0;
    const int dy1 = yan_clamp_int(cy1 + (int)(h * 0.095f), dy0 + 4, roi_h);
    yan_mask_clear_rect(g_yan_wk->norm, roi_w, px0, dy0, px1 + 1, dy1);
    int row_hits[YAN_ROI_MAX_H];
    memset(row_hits, 0, sizeof(row_hits));
    for (int y = dy0; y < dy1; ++y) {
        for (int x = px0; x <= px1; ++x) {
            int r, g, b;
            yan_sample_rgb(yp, ystride, up, vp, uvstride, crop_x + x, crop_y + y, &r, &g, &b);
            if (yan_rgb_chroma(r, g, b) > 55) continue;
            const int v = yan_clamp_int((yan_rgb_luma(r, g, b) - 45) * 255 / 180, 0, 255);
            g_yan_wk->norm[y * roi_w + x] = (uint8_t)v;
            if (v >= 115) ++row_hits[y];
        }
    }

    int by0 = -1, by1 = -1;
    for (int y = dy0; y < dy1; ++y) {
        if (row_hits[y] >= 2) {
            if (by0 < 0) by0 = y;
            by1 = y + 1;
        } else if (by0 >= 0 && y - by1 >= 2) {
            break;
        }
    }
    if (by0 < 0 || by1 - by0 < 4) return;

    int dist_m = -1;
    float sc = 0.0f;
    char dbuf[YAN_MAX_TEXT_LEN + 1];
    dbuf[0] = '\0';
    if (!yan_ocr_distance_row(roi_w, px0, px1 + 1, by0, by1, &dist_m, &sc) || dist_m <= 0) {
        if (yan_ocr_text_row(roi_w, px0, px1 + 1, by0, by1, dbuf, sizeof(dbuf)))
            (void)yan_read_distance(dbuf, &dist_m);
    }
    if (dist_m <= 0) return;

    const char* cat = yan_category_from_color(best_c);
    if (!cat || !cat[0]) cat = "other";

    out->valid = 1;
    out->night = 1;
    out->layout = 3;
    out->icon_color = best_c;
    out->dist_m = dist_m;
    out->score = sc;
    snprintf(out->category, sizeof(out->category), "%s", cat);
    snprintf(out->title_raw, sizeof(out->title_raw), "%s", yan_label_pl(cat));
    if (dbuf[0]) snprintf(out->detail_raw, sizeof(out->detail_raw), "%s", dbuf);
}

static void yan_read_popup_yuv(const uint8_t* yp, int ystride, const uint8_t* up, const uint8_t* vp,
                               int uvstride, int w, int h, struct yan_popup_reading* out)
{
    yan_read_fullscreen_popup_yuv(yp, ystride, up, vp, uvstride, w, h, out);
    if (!out->valid)
        yan_read_dashboard_pill_yuv(yp, ystride, up, vp, uvstride, w, h, out);
}

/* ---- 2-frame debounce + Vehicle-speed dead-reckoning tracker ------------------------ */

static double yan_reckon_step(double dist_m, double speed_kmh, double dt_sec)
{
    if (dist_m <= 0.0 || !isfinite(dist_m)) return 0.0;
    const double v = (isfinite(speed_kmh) && speed_kmh > 0.0) ? speed_kmh : 0.0;
    const double dt = (isfinite(dt_sec) && dt_sec > 0.0) ? dt_sec : 0.0;
    const double next = dist_m - (v / 3.6) * dt;
    return next > 0.0 ? (next < dist_m ? next : dist_m) : 0.0;
}

static int yan_quantize_step(int initial_dist_m, double rem_m)
{
    if (initial_dist_m <= 0 || !isfinite(rem_m) || rem_m <= YAN_DIST_EPSILON_M) return 0;
    const double rem = rem_m < (double)initial_dist_m ? rem_m : (double)initial_dist_m;
    const double driven = (double)initial_dist_m - rem;
    const int steps = (int)floor((driven + YAN_DIST_EPSILON_M) / (double)YAN_STEP_INTERVAL_M);
    const int out = initial_dist_m - steps * YAN_STEP_INTERVAL_M;
    return out > 0 ? out : 0;
}

struct yan_state {
    /* 2-frame debounce state (YanosikReader) */
    char pending_cat[32];
    int pending_dist_m;
    int pending_limit_kmh;
    int pending_section_len_m;
    int agree;
    long long absent_since_ms;

    /* Published popup after debounce */
    char pub_cat[32];
    int pub_dist_m;
    int pub_limit_kmh;
    int pub_section_len_m;
    int pub_color;
    int popup_visible;
    int carplay_visible;

    /* Dead-reckoning active alert (YanosikTracker) */
    int active;
    char active_cat[32];
    int active_color;
    int active_limit_kmh;
    int active_section_len_m;
    int initial_dist_m;
    int entry_dist_m;
    double rem_m;
    long long last_step_ms;
    int saw_gone;

    /* OPP ("W strefie OPP") live zone countdown & average speed tracker */
    int in_zone;
    double zone_driven_m;
    double zone_elapsed_s;
    int zone_avg_kmh;

    /* Suppress re-triggering the same static popup after countdown hits 0 */
    int has_completed;
    char completed_cat[32];
    int completed_dist_m;

    /* Lazy initialization + write deduplication / heartbeat cache */
    int inited;
    long long last_write_ms;
    int last_written_active;
    char last_written_buf[352];
};

static void yan_state_reset(struct yan_state* st)
{
    memset(st, 0, sizeof(*st));
    st->inited = 1;
    st->pending_dist_m = -1;
    st->pub_dist_m = -1;
    st->absent_since_ms = -1;
    st->last_write_ms = 0;
    st->last_written_active = 0;
    st->last_written_buf[0] = '\0';
}

static void yan_tracker_step_internal(struct yan_state* st, int carplay_session, double speed_kmh, long long now_ms)
{
    if (!carplay_session) {
        st->active = 0;
        st->in_zone = 0;
        st->active_limit_kmh = 0;
        st->active_section_len_m = 0;
        st->zone_driven_m = 0.0;
        st->zone_elapsed_s = 0.0;
        st->zone_avg_kmh = 0;
        st->has_completed = 0;
        st->pub_cat[0] = '\0';
        st->pub_dist_m = -1;
        st->pub_limit_kmh = 0;
        st->pub_section_len_m = 0;
        st->pending_cat[0] = '\0';
        st->pending_dist_m = -1;
        st->pending_limit_kmh = 0;
        st->pending_section_len_m = 0;
        st->agree = 0;
        st->absent_since_ms = -1;
        return;
    }

    const int published = (st->pub_cat[0] != '\0' && st->pub_dist_m > 0);
    if (st->has_completed && (!published ||
        strcmp(st->pub_cat, st->completed_cat) != 0 || st->pub_dist_m != st->completed_dist_m)) {
        st->has_completed = 0;
    }

    const int is_suppressed_same = st->has_completed && published &&
        strcmp(st->pub_cat, st->completed_cat) == 0 && st->pub_dist_m == st->completed_dist_m;
    const int is_active_same_static = st->active && published &&
        strcmp(st->pub_cat, st->active_cat) == 0 &&
        (st->pub_dist_m == st->initial_dist_m || (st->in_zone && st->pub_dist_m == st->entry_dist_m)) &&
        !st->saw_gone;
    const int is_same_opp_in_zone = st->active && st->in_zone && published &&
        strcmp(st->pub_cat, "section_control") == 0;

    if (published && st->popup_visible && !is_suppressed_same && !is_active_same_static && !is_same_opp_in_zone) {
        st->has_completed = 0;
        st->active = 1;
        st->in_zone = 0;
        st->zone_driven_m = 0.0;
        st->zone_elapsed_s = 0.0;
        st->zone_avg_kmh = 0;
        snprintf(st->active_cat, sizeof(st->active_cat), "%s", st->pub_cat);
        st->active_color = st->pub_color;
        st->active_limit_kmh = st->pub_limit_kmh;
        st->active_section_len_m = st->pub_section_len_m;
        st->initial_dist_m = st->pub_dist_m;
        st->entry_dist_m = st->pub_dist_m;
        st->rem_m = (double)st->pub_dist_m;
        st->last_step_ms = now_ms;
        st->saw_gone = 0;
    } else if (st->active) {
        if ((is_active_same_static || is_same_opp_in_zone) && st->pub_limit_kmh > 0 && st->active_limit_kmh <= 0)
            st->active_limit_kmh = st->pub_limit_kmh;
        if ((is_active_same_static || is_same_opp_in_zone) && st->pub_section_len_m > 0 && st->active_section_len_m <= 0)
            st->active_section_len_m = st->pub_section_len_m;
        if (!published) st->saw_gone = 1;
        double dt = (double)(now_ms - st->last_step_ms) / 1000.0;
        if (dt < 0.0) dt = 0.0;
        if (dt > YAN_MAX_STEP_SEC) dt = YAN_MAX_STEP_SEC;
        st->last_step_ms = now_ms;
        if (st->in_zone) {
            const double v = (isfinite(speed_kmh) && speed_kmh > 0.0) ? speed_kmh : 0.0;
            if (dt > 0.0) {
                st->zone_driven_m += (v / 3.6) * dt;
                st->zone_elapsed_s += dt;
            }
            if (st->zone_elapsed_s >= 0.5)
                st->zone_avg_kmh = (int)floor((st->zone_driven_m / st->zone_elapsed_s) * 3.6 + 0.5);
            else if (v > 0.5)
                st->zone_avg_kmh = (int)floor(v + 0.5);
        }
        st->rem_m = yan_reckon_step(st->rem_m, speed_kmh, dt);
        if (st->rem_m <= YAN_DIST_EPSILON_M) {
            if (!st->in_zone && strcmp(st->active_cat, "section_control") == 0 && st->active_section_len_m > 0) {
                st->in_zone = 1;
                st->entry_dist_m = st->initial_dist_m;
                st->initial_dist_m = st->active_section_len_m;
                st->rem_m = (double)st->active_section_len_m;
                st->zone_driven_m = 0.0;
                st->zone_elapsed_s = 0.0;
                st->zone_avg_kmh = (isfinite(speed_kmh) && speed_kmh > 0.5) ? (int)floor(speed_kmh + 0.5) : 0;
            } else {
                if (!st->saw_gone) {
                    st->has_completed = 1;
                    snprintf(st->completed_cat, sizeof(st->completed_cat), "%s", st->active_cat);
                    st->completed_dist_m = st->in_zone ? st->entry_dist_m : st->initial_dist_m;
                }
                st->active = 0;
                st->in_zone = 0;
                st->active_limit_kmh = 0;
                st->active_section_len_m = 0;
                st->zone_driven_m = 0.0;
                st->zone_elapsed_s = 0.0;
                st->zone_avg_kmh = 0;
            }
        }
    }
}

static void yan_state_feed(struct yan_state* st, const struct yan_popup_reading* r,
                           int carplay_visible, int carplay_session, double speed_kmh, long long now_ms)
{
    if (!st->inited) yan_state_reset(st);
    if (!carplay_session) {
        yan_tracker_step_internal(st, 0, speed_kmh, now_ms);
        return;
    }

    const int popup = (r && r->valid);
    carplay_visible = carplay_visible || popup;
    st->carplay_visible = carplay_visible;
    st->popup_visible = popup;

    if (!carplay_visible) {
        st->absent_since_ms = -1;
        st->pending_cat[0] = '\0';
        st->pending_dist_m = -1;
        st->pending_limit_kmh = 0;
        st->pending_section_len_m = 0;
        st->agree = 0;
    } else if (!popup) {
        st->pending_cat[0] = '\0';
        st->pending_dist_m = -1;
        st->pending_limit_kmh = 0;
        st->pending_section_len_m = 0;
        st->agree = 0;
        if (st->absent_since_ms < 0) st->absent_since_ms = now_ms;
        if (now_ms - st->absent_since_ms >= YAN_WITHDRAW_MS) {
            st->pub_cat[0] = '\0';
            st->pub_dist_m = -1;
            st->pub_limit_kmh = 0;
            st->pub_section_len_m = 0;
        }
    } else {
        st->absent_since_ms = -1;
        if (r->category[0] && r->dist_m > 0) {
            const int tol = (st->pending_dist_m / 4 > 100) ? (st->pending_dist_m / 4) : 100;
            const int consistent = (strcmp(r->category, st->pending_cat) == 0 &&
                                    st->pending_dist_m > 0 &&
                                    abs(r->dist_m - st->pending_dist_m) <= tol);
            const int prev_lim = consistent ? st->pending_limit_kmh : 0;
            const int prev_len = consistent ? st->pending_section_len_m : 0;
            st->agree = consistent ? (st->agree + 1) : 1;
            snprintf(st->pending_cat, sizeof(st->pending_cat), "%s", r->category);
            st->pending_dist_m = r->dist_m;
            st->pending_limit_kmh = r->limit_kmh > 0 ? r->limit_kmh : prev_lim;
            st->pending_section_len_m = r->section_len_m > 0 ? r->section_len_m : prev_len;
            if (st->agree >= 2) {
                snprintf(st->pub_cat, sizeof(st->pub_cat), "%s", r->category);
                st->pub_dist_m = r->dist_m;
                st->pub_limit_kmh = st->pending_limit_kmh;
                st->pub_section_len_m = st->pending_section_len_m;
                st->pub_color = r->icon_color ? r->icon_color : yan_color_of_category(r->category);
            }
        } else {
            st->pending_cat[0] = '\0';
            st->pending_dist_m = -1;
            st->pending_limit_kmh = 0;
            st->pending_section_len_m = 0;
            st->agree = 0;
        }
    }

    yan_tracker_step_internal(st, carplay_session, speed_kmh, now_ms);
}

static void yan_state_tick(struct yan_state* st, int carplay_session, double speed_kmh, long long now_ms)
{
    if (!st->inited) yan_state_reset(st);
    yan_tracker_step_internal(st, carplay_session, speed_kmh, now_ms);
}

static int yan_active_dist_m(const struct yan_state* st)
{
    if (!st || !st->active) return 0;
    return yan_quantize_step(st->initial_dist_m, st->rem_m);
}

static inline void yan_active_label(const struct yan_state* st, char* out, size_t out_sz)
{
    if (!out || out_sz == 0) return;
    if (!st || !st->active) {
        out[0] = '\0';
        return;
    }
    if (st->in_zone) {
        if (st->zone_avg_kmh > 0)
            snprintf(out, out_sz, "OPP \xC5\x9B" "r. %d", st->zone_avg_kmh);
        else
            snprintf(out, out_sz, "W strefie OPP");
        return;
    }
    snprintf(out, out_sz, "%s", yan_label_pl(st->active_cat));
}

static inline void yan_write_state_ex(struct yan_state* st, long long now_ms)
{
    const int dist_m = yan_active_dist_m(st);
    if (!st || !st->active || dist_m <= 0) {
        if (!st || st->last_written_active) {
            unlink(YAN_OUT_FILE);
            if (st) {
                st->last_written_active = 0;
                st->last_written_buf[0] = '\0';
                st->last_write_ms = now_ms;
            }
        }
        return;
    }
    char label[64];
    yan_active_label(st, label, sizeof(label));
    char buf[352];
    const int n = snprintf(buf, sizeof(buf),
                           "active=1\ncategory=%s\nlabel=%s\ndist_m=%d\ncolor=%d\nlimit=%d\n"
                           "in_zone=%d\navg_kmh=%d\nsection_len_m=%d\n",
                           st->active_cat, label, dist_m,
                           st->active_color, st->active_limit_kmh,
                           st->in_zone, st->zone_avg_kmh, st->active_section_len_m);
    if (n <= 0 || n >= (int)sizeof(buf)) return;
    if (st->last_written_active && strcmp(buf, st->last_written_buf) == 0 &&
        now_ms > 0 && now_ms - st->last_write_ms < 4000)
        return;
    const int fd = open(YAN_TMP_FILE, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return;
    const ssize_t w = write(fd, buf, (size_t)n);
    close(fd);
    if (w == n && rename(YAN_TMP_FILE, YAN_OUT_FILE) == 0) {
        st->last_written_active = 1;
        st->last_write_ms = now_ms;
        memcpy(st->last_written_buf, buf, (size_t)n + 1);
    } else {
        unlink(YAN_TMP_FILE);
    }
}

static inline void yan_write_state(struct yan_state* st)
{
    yan_write_state_ex(st, 0);
}

#endif
