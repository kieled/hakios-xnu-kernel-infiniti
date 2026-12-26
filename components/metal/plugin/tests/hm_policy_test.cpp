// Host unit tests for the extracted C policy, m2v cache seeding, and telemetry helpers
// used by plugin/HakiosMetalCA.m (hm_policy.c, hm_m2v_cache.c, hm_telemetry.c).
//
// SPDX-License-Identifier: MIT

#include "test.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

extern "C" {
#include "../plugin/hm_policy.c"
#include "../plugin/hm_m2v_cache.c"
#include "../plugin/hm_telemetry.c"
}

TEST(hm_policy_listed_matching) {
    CHECK(hm_listed("PosterBoard,Maps,Weather", "PosterBoard"));
    CHECK(hm_listed("PosterBoard,Maps,Weather", "Maps"));
    CHECK(hm_listed("PosterBoard,Maps,Weather", "Weather"));
    CHECK(hm_listed("PosterBoard,Maps other_arg=1", "Maps"));
    CHECK(!hm_listed("PosterBoard,Maps other_arg=1", "other_arg=1"));
    CHECK(!hm_listed("PosterBoard,Maps", "Map"));
    CHECK(!hm_listed("PosterBoard,Maps", "MapsExtra"));
    CHECK(!hm_listed("", "Maps"));
    CHECK(!hm_listed(nullptr, "Maps"));
    CHECK(!hm_listed("Maps", nullptr));
}

TEST(hm_policy_show_defaults_and_overrides) {
    bool cam_off = false;

    // backboardd is ALWAYS shown, even if listed in metal_not=
    CHECK(hm_policy_should_show("backboardd", "metal_not=backboardd", true, false, &cam_off));
    CHECK(!cam_off);

    // Core SM8850 HM_SHOWN defaults
    CHECK(hm_policy_should_show("com.apple.WebKit.GPU", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("WidgetRenderer_Default", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("MediaRemoteUI", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("Weather", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("PosterBoard", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("EmojiPosterExtension", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("ScreenshotServicesService", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("MarkupPrivateExtension", "metal_m2v=1", true, false, &cam_off));

    // MercuryPosterExtension and CollectionsPoster are opt-in via metal_procs=
    CHECK(!hm_policy_should_show("MercuryPosterExtension", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("MercuryPosterExtension", "metal_m2v=1 metal_procs=MercuryPosterExtension", true, false, &cam_off));
    CHECK(!hm_policy_should_show("MercuryPosterExtension",
        "metal_m2v=1 metal_procs=MercuryPosterExtension metal_not=MercuryPosterExtension", true, false, &cam_off));
    CHECK(!hm_policy_should_show("CollectionsPoster", "metal_m2v=1", true, false, &cam_off));
    CHECK(hm_policy_should_show("CollectionsPoster", "metal_m2v=1 metal_procs=CollectionsPoster", true, false, &cam_off));

    // metal_not= excludes processes in HM_SHOWN
    CHECK(!hm_policy_should_show("com.apple.WebKit.GPU", "metal_not=com.apple.WebKit.GPU", true, false, &cam_off));
    CHECK(!hm_policy_should_show("WidgetRenderer_Default", "metal_not=WidgetRenderer_Default", true, false, &cam_off));

    // cameracaptured with cam=0 word-boundary behavior and metal_procs= override
    CHECK(!hm_policy_should_show("cameracaptured", "metal_m2v=1 cam=0", true, false, &cam_off));
    CHECK(cam_off);
    CHECK(hm_policy_should_show("cameracaptured", "metal_m2v=1 mycam=0", true, false, &cam_off));
    CHECK(!cam_off);
    CHECK(hm_policy_should_show("cameracaptured", "cam=0 metal_procs=cameracaptured", true, false, &cam_off));
    CHECK(!cam_off);

    // iconservicesagent enabled only when has_m2v && metal_m2v=1
    CHECK(hm_policy_should_show("iconservicesagent", "metal_m2v=1", true, false, &cam_off));
    CHECK(!hm_policy_should_show("iconservicesagent", "metal_m2v=1", false, false, &cam_off));
    CHECK(!hm_policy_should_show("iconservicesagent", "", true, false, &cam_off));
    CHECK(!hm_policy_should_show("iconservicesagent", "metal_m2v=1 metal_not=iconservicesagent", true, false, &cam_off));

    // owner apps and metal_apps=0 / metal_all=1
    CHECK(hm_policy_should_show("SomeGame", "", true, true, &cam_off));
    CHECK(!hm_policy_should_show("SomeGame", "metal_apps=0", true, true, &cam_off));
    CHECK(hm_policy_should_show("SpringBoard", "metal_all=1", true, false, &cam_off));
    CHECK(!hm_policy_should_show("SpringBoard", "metal_m2v=1", true, false, &cam_off));
}

TEST(hm_policy_tu_host_import_rules) {
    CHECK(hm_policy_tu_host_mode("PosterBoard", "metal_m2v=1", false) == HM_TU_HOST_LISTED);
    CHECK(hm_policy_tu_host_mode("MercuryPosterExtension", "metal_m2v=1", false) == HM_TU_HOST_LISTED);
    CHECK(hm_policy_tu_host_mode("CollectionsPoster", "metal_m2v=1", false) == HM_TU_HOST_LISTED);
    CHECK(hm_policy_tu_host_mode("AegirPoster", "metal_m2v=1", false) == HM_TU_HOST_LISTED);
    CHECK(hm_policy_tu_host_mode("backboardd", "metal_m2v=1", true) == HM_TU_HOST_OFF);
    CHECK(hm_policy_tu_host_mode("backboardd", "tu_host=1", true) == HM_TU_HOST_BOOTARG);
    CHECK(hm_policy_tu_host_mode("PosterBoard", "tu_host=0", false) == HM_TU_HOST_OFF);
    CHECK(hm_policy_tu_host_mode("com.apple.WebKit.GPU", "metal_m2v=1", false) == HM_TU_HOST_OFF);
}

TEST(hm_policy_tu_autotune_and_bootarg_extract) {
    struct hm_tu_autotune_override ov;
    char val[32];

    CHECK(hm_policy_parse_tu_autotune("default\n", &ov));
    CHECK(ov.kind == HM_TU_OV_DEFAULT);

    CHECK(hm_policy_parse_tu_autotune("  debug:sysmem,nocb\r\n", &ov));
    CHECK(ov.kind == HM_TU_OV_DEBUG);
    CHECK(strcmp(ov.value, "sysmem,nocb") == 0);

    CHECK(hm_policy_parse_tu_autotune("prefer_gmem tune_small\n", &ov));
    CHECK(ov.kind == HM_TU_OV_ALGO);
    CHECK(strcmp(ov.value, "prefer_gmem") == 0);
    CHECK(strcmp(ov.flags, "tune_small") == 0);

    CHECK(hm_policy_parse_tu_autotune("bandwidth", &ov));
    CHECK(ov.kind == HM_TU_OV_ALGO);
    CHECK(strcmp(ov.value, "bandwidth") == 0);
    CHECK(ov.flags[0] == '\0');

    CHECK(!hm_policy_parse_tu_autotune("   \n", &ov));

    CHECK(hm_boot_arg_extract_value("foo=1 m2v_block=16 m2v_pools=8", "m2v_block=", val, sizeof(val)));
    CHECK(strcmp(val, "16") == 0);
    CHECK(!hm_boot_arg_extract_value("foo=1", "m2v_block=", val, sizeof(val)));
}

TEST(hm_policy_telemetry_cadence) {
    struct hm_tele_policy tp;

    // backboardd with m2v_tele=15 -> every 3 ticks (15s), not others
    hm_policy_tele_config("backboardd", "m2v_tele=15", true, &tp);
    CHECK(tp.tele_enabled);
    CHECK(tp.every == 3);
    CHECK(!tp.tele_explicit_off);
    CHECK(!tp.others);

    // WebKit.GPU with m2v_tele=15 -> enabled
    hm_policy_tele_config("com.apple.WebKit.GPU", "m2v_tele=15", false, &tp);
    CHECK(tp.tele_enabled);
    CHECK(tp.every == 3);
    CHECK(!tp.others);

    // Other client without m2v_tele_all=1 -> stays at 30s others cadence
    hm_policy_tele_config("PosterBoard", "m2v_tele=15", false, &tp);
    CHECK(!tp.tele_enabled);
    CHECK(tp.every == 0);
    CHECK(tp.others);

    // Other client WITH m2v_tele_all=1 -> enabled
    hm_policy_tele_config("PosterBoard", "m2v_tele=15 m2v_tele_all=1", false, &tp);
    CHECK(tp.tele_enabled);
    CHECK(tp.every == 3);
    CHECK(!tp.others);

    // Explicit off (m2v_tele=0)
    hm_policy_tele_config("backboardd", "m2v_tele=0", true, &tp);
    CHECK(!tp.tele_enabled);
    CHECK(tp.every == 0);
    CHECK(tp.tele_explicit_off);
    CHECK(!tp.others);

    // Small interval clamps to every = 1
    hm_policy_tele_config("backboardd", "m2v_tele=2", true, &tp);
    CHECK(tp.tele_enabled);
    CHECK(tp.every == 1);
}

TEST(hm_telemetry_filtering_and_formatting) {
    char out[256];

    CHECK(hm_telemetry_row_wanted("MEM 12/16"));
    CHECK(hm_telemetry_row_wanted("SCb 42"));
    CHECK(hm_telemetry_row_wanted("PS gmem=10"));
    CHECK(!hm_telemetry_row_wanted("DBG something"));
    CHECK(!hm_telemetry_row_wanted("MEMORY 12"));

    CHECK(hm_format_tu_render_stats("m2v-tele", 15, "gmem 965 sysmem 5092", out, sizeof(out)));
    CHECK(strcmp(out, "m2v-tele 15: TU (gmem 15.9%) gmem 965 sysmem 5092") == 0);

    CHECK(hm_format_tu_render_stats("m2v-tu", 15, "gmem 0 sysmem 0", out, sizeof(out)));
    CHECK(strcmp(out, "m2v-tu 15: TU gmem 0 sysmem 0") == 0);

    CHECK(!hm_format_tu_render_stats("m2v-tu", 15, "", out, sizeof(out)));

    // Astra #6: caller-owned struct hm_tu_render_stats isolates per-caller deduplication (no process-global prev)
    struct hm_tu_render_stats st_a = {};
    struct hm_tu_render_stats st_b = {};
    CHECK(hm_telemetry_format_tu_stats(&st_a, "m2v-tu", 15, true, "gmem 10 sysmem 5", out, sizeof(out)));
    CHECK(!hm_telemetry_format_tu_stats(&st_a, "m2v-tu", 30, true, "gmem 10 sysmem 5", out, sizeof(out)));
    CHECK(hm_telemetry_format_tu_stats(&st_b, "m2v-tu", 15, true, "gmem 10 sysmem 5", out, sizeof(out)));
    CHECK(hm_telemetry_format_tu_stats(&st_a, "m2v-tu", 45, false, "gmem 10 sysmem 5", out, sizeof(out)));
    CHECK(hm_telemetry_format_tu_stats(&st_a, "m2v-tu", 60, true, "gmem 11 sysmem 5", out, sizeof(out)));
    CHECK(!hm_poll_tu_render_stats(&st_a, "m2v-tu", 75, true, out, sizeof(out))); // absent Turnip symbol on host -> false

    // Digit-ignoring hash matches lines that differ only by numbers
    CHECK(hm_stderr_line_hash("TU: pass 12 took 45 us") == hm_stderr_line_hash("TU: pass 999 took 3 us"));
    CHECK(hm_stderr_line_hash("TU: pass 12") != hm_stderr_line_hash("TU: draw 12"));
    CHECK(hm_stderr_line_is_important("metal2vulkan: ready"));
    CHECK(hm_stderr_line_is_important("TU: gmem enabled"));
    CHECK(!hm_stderr_line_is_important("random stderr line"));
    CHECK(hm_stderr_line_is_error_like("WARNING: shader fallback"));
    CHECK(hm_stderr_line_is_error_like("Refused format 204"));
    CHECK(!hm_stderr_line_is_error_like("info: all ok"));
}

static void write_small_file(const std::string& path, const char *text) {
    FILE *f = fopen(path.c_str(), "wb");
    CHECK(f != nullptr);
    if (f) {
        fwrite(text, 1, strlen(text), f);
        fclose(f);
    }
}

TEST(hm_m2v_cache_seeding_symlinks_and_copies) {
    char tmpl[] = "/tmp/hm_cache_test.XXXXXX";
    char *root = mkdtemp(tmpl);
    CHECK(root != nullptr);
    if (!root) return;

    std::string seed = std::string(root) + "/seed";
    std::string dst = std::string(root) + "/dst";
    CHECK(mkdir(seed.c_str(), 0700) == 0);
    CHECK(mkdir((seed + "/g1").c_str(), 0700) == 0);
    CHECK(mkdir(dst.c_str(), 0755) == 0);
    CHECK(hm_own_cache_dir(dst.c_str()));

    struct stat dst_st;
    CHECK(lstat(dst.c_str(), &dst_st) == 0);
    CHECK((dst_st.st_mode & 0777) == 0700);

    write_small_file(seed + "/index", "idx-bytes");
    write_small_file(seed + "/state", "st-bytes");
    write_small_file(seed + "/g1/blob1", "immutable-shader");
    write_small_file(seed + "/pipelines-deadbeef~backboardd", "pipe-cache");

    struct hm_seed_stats stats = {};
    hm_seed_m2v_cache(seed.c_str(), dst.c_str(), &stats);
    CHECK(stats.copied == 2);
    CHECK(stats.symlinks == 3); // g1/blob1 + pipelines-deadbeef~backboardd + bare pipelines-deadbeef
    CHECK(stats.files == 5);
    CHECK(stats.bytes == strlen("idx-bytes") + strlen("st-bytes"));

    struct stat st;
    CHECK(lstat((dst + "/index").c_str(), &st) == 0 && S_ISREG(st.st_mode));
    CHECK(lstat((dst + "/state").c_str(), &st) == 0 && S_ISREG(st.st_mode));
    CHECK(lstat((dst + "/g1/blob1").c_str(), &st) == 0 && S_ISLNK(st.st_mode));
    CHECK(lstat((dst + "/pipelines-deadbeef~backboardd").c_str(), &st) == 0 && S_ISLNK(st.st_mode));
    CHECK(lstat((dst + "/pipelines-deadbeef").c_str(), &st) == 0 && S_ISLNK(st.st_mode));

    // Second seed pass is a no-op (existing entries preserved)
    struct hm_seed_stats stats2 = {};
    hm_seed_m2v_cache(seed.c_str(), dst.c_str(), &stats2);
    CHECK(stats2.files == 0);

    // Cleanup temp files
    unlink((dst + "/index").c_str());
    unlink((dst + "/state").c_str());
    unlink((dst + "/g1/blob1").c_str());
    rmdir((dst + "/g1").c_str());
    unlink((dst + "/pipelines-deadbeef~backboardd").c_str());
    unlink((dst + "/pipelines-deadbeef").c_str());
    rmdir(dst.c_str());
    unlink((seed + "/index").c_str());
    unlink((seed + "/state").c_str());
    unlink((seed + "/g1/blob1").c_str());
    rmdir((seed + "/g1").c_str());
    unlink((seed + "/pipelines-deadbeef~backboardd").c_str());
    rmdir(seed.c_str());
    rmdir(root);
}
