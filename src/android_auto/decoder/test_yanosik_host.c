/* SPDX-License-Identifier: GPL-3.0-only OR MIT
 * Host test for src/android_auto/decoder/nbt_yanosik.h
 * Build: cc -O2 -Wall -Wextra -Isrc/android_auto/decoder src/android_auto/decoder/test_yanosik_host.c -lm -o /tmp/test_yanosik_host
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nbt_yanosik.h"

static int g_fail = 0;

static void check(int cond, const char* msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        ++g_fail;
    }
}

static void test_text_and_catalog(void)
{
    char norm[128];
    yan_normalize_title("  Fotoradar na \xC5\x9B" "wiat\xC5\x82" "ach  \xE2\x86\x96\xEF\xB8\x8F ", norm, sizeof(norm));
    check(strcmp(norm, "fotoradar na swiatlach") == 0, "normalize Polish diacritics + strip emoji");

    yan_normalize_title("\xC4\x84\xC4\x85\xC4\x86\xC4\x87\xC4\x98\xC4\x99\xC5\x81\xC5\x82\xC5\x83\xC5\x84\xC3\x93\xC3\xB3\xC5\x9A\xC5\x9B\xC5\xB9\xC5\xBA\xC5\xBB\xC5\xBC", norm, sizeof(norm));
    check(strcmp(norm, "aacceellnnoosszzzz") == 0, "all Polish diacritics folded");

    check(strcmp(yan_match_category_by_title("Fotoradar"), "speed_camera") == 0, "match Fotoradar");
    check(strcmp(yan_match_category_by_title("Fotoradar na swiatlach"), "speed_camera") == 0, "match Fotoradar na swiatlach");
    check(strcmp(yan_match_category_by_title("Odcinkowy pomiar predkosci"), "section_control") == 0, "match section_control");
    check(strcmp(yan_match_category_by_title("Kontrola"), "speed_check") == 0, "match Kontrola");
    check(strcmp(yan_match_category_by_title("Policja"), "police") == 0, "match Policja");
    check(strcmp(yan_match_category_by_title("Nieoznakowani"), "unmarked_police") == 0, "match Nieoznakowani");
    check(strcmp(yan_match_category_by_title("Inspekcja"), "inspection") == 0, "match Inspekcja");
    check(strcmp(yan_match_category_by_title("Zatrzymany pojazd"), "stopped_vehicle") == 0, "match Zatrzymany pojazd");
    check(strcmp(yan_match_category_by_title("Wypadek"), "accident") == 0, "match Wypadek");
    check(strcmp(yan_match_category_by_title("Roboty drogowe"), "roadworks") == 0, "match Roboty drogowe");
    check(strcmp(yan_match_category_by_title("Korek"), "traffic_jam") == 0, "match Korek");
    check(strcmp(yan_match_category_by_title("Utrudnienie"), "hazard") == 0, "match Utrudnienie");
    check(strcmp(yan_match_category_by_title("Fotaradar"), "speed_camera") == 0, "match 1-edit OCR slip");
    check(strcmp(yan_match_category_by_title("Nieznany napis"), "") == 0, "no match for unrelated text");

    check(yan_detail_is_section_control("Ograniczenie: 120 km/h Dlugosc: 3 km") == 1, "section_control detail exact");
    check(yan_detail_is_section_control("Dtugosc: 4 km") == 1, "section_control detail 1-edit slip");
    check(yan_detail_is_section_control("300 m") == 0, "section_control detail negative");

    check(yan_detail_read_speed_limit("Ograniczenie: 120 km/h D\xC5\x82" "ugo\xC5\x9B\xC4\x87" ": 3,2 km") == 120,
          "section_control limit 120 UTF-8");
    check(yan_detail_read_speed_limit("0graniczenieI 120 kmfhDIugodI 3,,,") == 120,
          "section_control limit 120 OCR 720p");
    check(yan_detail_read_speed_limit("Ograniczeniel 120 kmfhDlugodl 3,,,") == 120,
          "section_control limit 120 OCR 480p");
    check(yan_detail_read_speed_limit("Ograniczeniel 7O kmfh Dlugodl 3,2 km") == 70,
          "section_control limit 7O -> 70 OCR");
    check(yan_detail_read_speed_limit("Ograniczenie: 90 km Dlugosc: 50 km") == 90,
          "section_control limit 90 before dlugosc 50");
    check(yan_detail_read_speed_limit("Dlugosc: 50 km") == 0,
          "section_control length 50 km alone must not become speed limit");
    check(yan_detail_read_speed_limit("300 m") == 0,
          "standard distance row has no speed limit");

    check(yan_detail_read_section_length_m("Ograniczenie: 120 km/h D\xC5\x82" "ugo\xC5\x9B\xC4\x87" ": 3,2 km") == 3200,
          "section_control length 3,2 km UTF-8");
    check(yan_detail_read_section_length_m("0graniczenieI 120 kmfhDIugodI 3,,,") == 3000,
          "section_control length 3 km OCR 720p ellipsis");
    check(yan_detail_read_section_length_m("Ograniczeniel 120 kmfhDlugodl 3,,,") == 3000,
          "section_control length 3 km OCR 480p ellipsis");
    check(yan_detail_read_section_length_m("Ograniczeniel 7O kmfh Dlugodl 85O m") == 850,
          "section_control length 850 m OCR");
    check(yan_detail_read_section_length_m("Ograniczenie: 90 km/h Dlugosc: 0,8 km") == 800,
          "section_control length 0,8 km");
    check(yan_detail_read_section_length_m("Ograniczenie: 120 km/h") == 0,
          "section_control without length -> 0");

    check(strcmp(yan_label_pl("section_control"), "Pomiar odcinkowy") == 0, "label PL section_control");
    check(strcmp(yan_label_pl("unknown_xyz"), "Ostrze\xC5\xBC" "enie") == 0, "label PL fallback other");
}

static void test_hsv_and_color_fallback(void)
{
    check(yan_classify_icon_color(38, 185, 127) == YAN_COLOR_GREEN, "HSV green inspekcja");
    check(yan_classify_icon_color(47, 111, 230) == YAN_COLOR_BLUE, "HSV blue kontrola");
    check(yan_classify_icon_color(254, 93, 0) == YAN_COLOR_ORANGE, "HSV orange zatrzymany");
    check(yan_classify_icon_color(248, 232, 33) == YAN_COLOR_YELLOW, "HSV yellow fotoradar");
    check(yan_classify_icon_color(255, 59, 48) == YAN_COLOR_RED, "HSV red wypadek");
    check(yan_classify_icon_color(218, 218, 218) == YAN_COLOR_WHITE, "HSV white nieoznakowani");
    check(yan_classify_icon_color(40, 40, 40) == YAN_COLOR_UNKNOWN, "HSV dark unknown");

    check(strcmp(yan_category_from_color(YAN_COLOR_YELLOW), "speed_camera") == 0, "color fallback yellow");
    check(strcmp(yan_category_from_color(YAN_COLOR_BLUE), "speed_check") == 0, "color fallback blue");
    check(strcmp(yan_category_from_color(YAN_COLOR_GREEN), "inspection") == 0, "color fallback green");
    check(strcmp(yan_category_from_color(YAN_COLOR_ORANGE), "hazard") == 0, "color fallback orange");
    check(strcmp(yan_category_from_color(YAN_COLOR_WHITE), "unmarked_police") == 0, "color fallback white");
    check(strcmp(yan_category_from_color(YAN_COLOR_RED), "") == 0, "color fallback red skipped");
    check(strcmp(yan_category_from_color(YAN_COLOR_UNKNOWN), "") == 0, "color fallback unknown skipped");
}

static void test_distance_parse_and_format(void)
{
    int m = -1;
    check(yan_read_distance("300 m \xE2\x86\x96\xEF\xB8\x8F", &m) && m == 300, "parse 300 m + emoji");
    check(yan_read_distance("1,1 km", &m) && m == 1100, "parse 1,1 km");
    check(yan_read_distance("2.9 km", &m) && m == 2900, "parse 2.9 km");
    check(yan_read_distance("650 rn", &m) && m == 650, "parse OCR slip rn");
    check(yan_read_distance("2 kn", &m) && m == 2000, "parse OCR slip kn");
    check(!yan_read_distance("120 km/h", &m), "reject speed km/h");
    check(!yan_read_distance("500 ft", &m), "reject ft");
    check(!yan_read_distance("05 m", &m), "reject leading zero");
    check(!yan_read_distance("300, m", &m), "reject trailing comma");

    char buf[32];
    yan_format_distance(650, 1, buf, sizeof(buf));
    check(strcmp(buf, "650 m") == 0, "format 650 m");
    yan_format_distance(1100, 1, buf, sizeof(buf));
    check(strcmp(buf, "1,1 km") == 0, "format 1,1 km");
    yan_format_distance(1100, 0, buf, sizeof(buf));
    check(strcmp(buf, "1.1 km") == 0, "format 1.1 km");
}

static void test_debounce_and_dead_reckoning(void)
{
    struct yan_state st;
    yan_state_reset(&st);

    struct yan_popup_reading r;
    memset(&r, 0, sizeof(r));
    r.valid = 1;
    r.layout = 1;
    snprintf(r.category, sizeof(r.category), "speed_camera");
    r.dist_m = 650;
    r.icon_color = YAN_COLOR_YELLOW;

    /* Frame 1: not published yet (2-frame debounce) */
    yan_state_feed(&st, &r, 1, 1, 72.0, 1000);
    check(st.active == 0, "debounce: 1 frame does not publish");

    /* Frame 2: published -> active at 650 m */
    yan_state_feed(&st, &r, 1, 1, 72.0, 1500);
    check(st.active == 1 && yan_active_dist_m(&st) == 650, "debounce: 2 frames publish 650 m");

    /* Driving at 72 km/h (20 m/s) for 5 s = 100 m driven -> 550 m, even with CarPlay hidden! */
    yan_state_tick(&st, 1, 72.0, 6500);
    check(st.active == 1 && yan_active_dist_m(&st) == 550, "dead-reckoning: 650 -> 550 m");

    /* Popup disappears on CarPlay, keep driving 25 s = 500 m more -> 50 m */
    struct yan_popup_reading empty;
    memset(&empty, 0, sizeof(empty));
    empty.dist_m = -1;
    yan_state_feed(&st, &empty, 1, 1, 72.0, 11500); /* +100 m -> 450 m */
    check(st.active == 1 && yan_active_dist_m(&st) == 450, "dead-reckoning: 550 -> 450 m");
    yan_state_tick(&st, 1, 72.0, 16500); /* 350 m */
    yan_state_tick(&st, 1, 72.0, 21500); /* 250 m */
    yan_state_tick(&st, 1, 72.0, 26500); /* 150 m */
    yan_state_tick(&st, 1, 72.0, 31500); /* 50 m */
    check(st.active == 1 && yan_active_dist_m(&st) == 50, "dead-reckoning: reaches 50 m step");

    /* Drive final 50 m (2.5 s at 20 m/s) -> completes and hides */
    yan_state_tick(&st, 1, 72.0, 34100);
    check(st.active == 0 && yan_active_dist_m(&st) == 0, "dead-reckoning: clears at 0 m");

    /* Static popup completion suppression test */
    yan_state_reset(&st);
    r.dist_m = 200;
    yan_state_feed(&st, &r, 1, 1, 72.0, 1000);
    yan_state_feed(&st, &r, 1, 1, 72.0, 1500);
    check(st.active == 1 && yan_active_dist_m(&st) == 200, "static popup starts at 200 m");
    yan_state_feed(&st, &r, 1, 1, 72.0, 6500);  /* +100 m -> 100 m */
    check(st.active == 1 && yan_active_dist_m(&st) == 100, "static popup counts down to 100 m");
    yan_state_feed(&st, &r, 1, 1, 72.0, 11600); /* +102 m -> 0 m, completedPopup set */
    check(st.active == 0, "static popup completes at 0 m");
    yan_state_feed(&st, &r, 1, 1, 72.0, 12000); /* same static popup still on screen -> suppressed */
    check(st.active == 0, "completed static popup does not re-trigger");

    /* CarPlay disconnect clears immediately */
    yan_state_reset(&st);
    r.dist_m = 650;
    r.limit_kmh = 120;
    yan_state_feed(&st, &r, 1, 1, 72.0, 1000);
    r.limit_kmh = 0; /* even if frame 2 missed the limit text, frame 1's limit is preserved */
    yan_state_feed(&st, &r, 1, 1, 72.0, 1500);
    check(st.active == 1 && st.active_limit_kmh == 120, "active with preserved section limit 120");
    yan_state_tick(&st, 0, 72.0, 2000);
    check(st.active == 0 && st.active_limit_kmh == 0, "disconnect clears alert and limit immediately");

    /* OPP ("W strefie OPP") section countdown + average speed integration test */
    yan_state_reset(&st);
    memset(&r, 0, sizeof(r));
    r.valid = 1;
    r.layout = 2;
    snprintf(r.category, sizeof(r.category), "section_control");
    r.dist_m = 200;
    r.limit_kmh = 120;
    r.section_len_m = 1000;
    r.icon_color = YAN_COLOR_YELLOW;
    yan_state_feed(&st, &r, 1, 1, 108.0, 1000);
    yan_state_feed(&st, &r, 1, 1, 108.0, 1500);
    check(st.active == 1 && !st.in_zone && yan_active_dist_m(&st) == 200 && st.active_section_len_m == 1000,
          "OPP pre-zone starts at 200 m with 1000 m section length");
    /* 108 km/h = 30 m/s -> 4 s = 120 m, 4 s = 120 m -> crosses 0 m into OPP zone */
    yan_state_feed(&st, &empty, 1, 1, 108.0, 5500);
    check(st.active == 1 && !st.in_zone && yan_active_dist_m(&st) == 100, "OPP pre-zone 100 m");
    yan_state_tick(&st, 1, 108.0, 9500);
    check(st.active == 1 && st.in_zone == 1 && yan_active_dist_m(&st) == 1000,
          "OPP transitions into zone at 1000 m remaining");
    /* Drive 5 s at 108 km/h (150 m) then 5 s at 126 km/h (175 m): avg = 117 km/h, 325 m driven -> 700 m quantized */
    yan_state_tick(&st, 1, 108.0, 14500);
    yan_state_tick(&st, 1, 126.0, 19500);
    char lbl[64];
    yan_active_label(&st, lbl, sizeof(lbl));
    check(st.in_zone == 1 && st.zone_avg_kmh == 117 && yan_active_dist_m(&st) == 700 &&
          strcmp(lbl, "OPP \xC5\x9B" "r. 117") == 0,
          "OPP in-zone average speed 117 km/h and label");
    /* Finish remaining 675 m: 5 ticks of 5 s at 108 km/h (150 m each = 750 m) */
    for (int k = 1; k <= 5; ++k)
        yan_state_tick(&st, 1, 108.0, 19500 + k * 5000);
    check(st.active == 0 && st.in_zone == 0, "OPP zone finishes and clears at exit gantry");
}

static int run_yuv_probe(const char* path, int w, int h)
{
    FILE* f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "cannot open %s\n", path);
        return 2;
    }
    const size_t y_sz = (size_t)w * (size_t)h;
    const size_t uv_sz = (size_t)(w / 2) * (size_t)(h / 2);
    uint8_t* buf = (uint8_t*)malloc(y_sz + 2 * uv_sz);
    if (!buf || fread(buf, 1, y_sz + 2 * uv_sz, f) != y_sz + 2 * uv_sz) {
        fprintf(stderr, "short read %s\n", path);
        free(buf);
        fclose(f);
        return 2;
    }
    fclose(f);

    const uint8_t* yp = buf;
    const uint8_t* up = buf + y_sz;
    const uint8_t* vp = buf + y_sz + uv_sz;
    const int cp = yan_carplay_visible_yuv(yp, w, up, vp, w / 2, w, h);
    struct yan_popup_reading r;
    yan_read_popup_yuv(yp, w, up, vp, w / 2, w, h, &r);
    printf("cp=%d valid=%d night=%d layout=%d color=%d cat=%s dist=%d limit=%d len=%d title=\"%s\" detail=\"%s\"\n",
           cp, r.valid, r.night, r.layout, r.icon_color, r.category, r.dist_m, r.limit_kmh, r.section_len_m, r.title_raw, r.detail_raw);
    free(buf);
    return 0;
}

int main(int argc, char** argv)
{
    if (argc == 5 && strcmp(argv[1], "--yuv") == 0)
        return run_yuv_probe(argv[2], atoi(argv[3]), atoi(argv[4]));

    test_text_and_catalog();
    test_hsv_and_color_fallback();
    test_distance_parse_and_format();
    test_debounce_and_dead_reckoning();
    if (g_fail) {
        fprintf(stderr, "FAILED %d checks\n", g_fail);
        return 1;
    }
    printf("test_yanosik_host: all checks passed\n");
    return 0;
}
