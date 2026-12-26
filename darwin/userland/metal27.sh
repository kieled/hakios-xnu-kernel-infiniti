#!/bin/bash
# darwin/userland/metal27.sh: the iOS 27 CoreAnimation Metal plug-in (HakiosMetal-m2v, components/metal/plugin) for
# SM8850 Adreno 840, with Metal on Vulkan linked in (boot-arg metal_m2v=1: AdrenoMetal's frontend over metal2vulkan
# over Turnip).
#   -> $OBJ/HakiosMetal-m2v (or METAL_M2V_OUT; does NOT overwrite $OBJ/HakiosMetal so our existing Mesa 26.2.5
#      Gallium fallback stays untouched! root26-darwin.sh installs it into /hakios/lib/HakiosMetal.bundle when METAL_M2V=1)
#   - METAL_M2V_ONLY=1 (opt-in; default 0 for full dual-backend upstream compatibility): skips mk-mesa.sh and
#     libhakios-metal.a / legacy A6xx Mesa compiler archives and compiles HakiosMetalCA.m with -DHM_M2V_ONLY=1,
#     linking only the m2v frontend + libadreno_metal_bridge.a + extracted C helpers.
# Needs first: external/turnip/build.sh (Turnip, Mesa's Vulkan headers) and external/metal2vulkan/build.sh.
#   - linked as arm64 with ld64.lld and chained fixups, the header then set to arm64e (env.sh's second way): the
#     metal2vulkan objects, built for arm64-apple-ios16.0, cannot go into an arm64e link
#   - when METAL_M2V_ONLY=0: the core and Mesa's compiler archives (tools/mk-mesa.sh) for IOS_ARCH=arm64 to match
#     (stored out-of-tree under $EXT/mesa-compiler so xnu-12377-hakios-deps/build/mesa26 is never touched)
set -euo pipefail
export DARWIN_LD=/nonexistent-use-lld
# shellcheck source=../../external/lib.sh
source "$(dirname "${BASH_SOURCE[0]}")/../../external/lib.sh"
METAL_M2V_ONLY=${METAL_M2V_ONLY:-0}
M=$IOS_REPO/components/metal/plugin
V=$EXT/m2v/out
OUT=${METAL_M2V_OUT:-$OBJ/HakiosMetal-m2v}
[ -f "$V/frontend.o" ] && [ -f "$V/libadreno_metal_bridge.a" ] || ext_die "no metal2vulkan objects in $V: external/metal2vulkan/build.sh first"
HM_HELPERS=(
	"$M/plugin/hm_policy.c"
	"$M/plugin/hm_m2v_cache.c"
	"$M/plugin/hm_telemetry.c"
)
export IOS_ARCH=arm64
if [ "$METAL_M2V_ONLY" = 1 ]; then
	ext_need llvm sdk ldid
	$DYN --ld-path="$LLD/ld64.lld" -bundle -framework Foundation -framework IOKit -framework IOSurface -framework Metal -framework CoreFoundation -lobjc \
		-DHM_M2V_ONLY=1 -I"$M/plugin" -o "$OUT" "$M/plugin/HakiosMetalCA.m" "${HM_HELPERS[@]}" \
		"$V/frontend.o" "$V/libadreno_metal_bridge.a" -lc++ -Wl,-dead_strip
	pac_strip "$OUT"
	"$LDID" -S "$OUT"
	echo "  HakiosMetal-m2v (m2v-only, METAL_M2V_ONLY=1): $(file -b "$OUT" | cut -c1-60), $(ext_filesize "$OUT") bytes"
else
	ext_need llvm sdk ldid bison flex
	export IOS_MESA_ROOT="$EXT/mesa-compiler"
	ext_venv "$EXT/mesa-venv"
	"$M/tools/mk-mesa.sh" > "$EXT/mk-mesa-compiler.log" 2>&1 || { tail -20 "$EXT/mk-mesa-compiler.log" >&2; ext_die "Mesa's compiler did not build ($EXT/mk-mesa-compiler.log)"; }
	# the core is always built again: its compiled-stage cache key (Makefile: IOS_CACHE_BUILD) is a hash of the Mesa archives,
	# passed as a define, and make does not rebuild compiler.o when only those archives changed
	P_OUT="$EXT/metal-plugin-out/ios"
	rm -rf "$P_OUT"
	make -s -C "$M" ios MESA=1 IOS_OUT="$P_OUT" IOS_ARCH=$IOS_ARCH XNUDEPS="$XNUDEPS" IOS_MESA_ROOT="$IOS_MESA_ROOT" DARWIN_SDK="$SDK" -j"$(ext_nproc)"
	TMPMK=$(mktemp /tmp/metal27-mesa-libs.XXXXXX.mk)
	trap 'rm -f "$TMPMK"' EXIT
	printf 'include tools/compiler.mk\nprint:\n\t@echo $(HAKIOS_METAL_IOS_MESA_LIBS)\n' > "$TMPMK"
	MESA_LIBS=$(make -s -C "$M" -f "$TMPMK" IOS_ARCH=$IOS_ARCH XNUDEPS="$XNUDEPS" IOS_MESA_ROOT="$IOS_MESA_ROOT" DARWIN_SDK="$SDK" print)
	# shellcheck disable=SC2086
	$DYN --ld-path="$LLD/ld64.lld" -bundle -framework Foundation -framework IOKit -framework IOSurface -framework Metal -framework CoreFoundation -lobjc \
		-I"$M/include" -I"$M/plugin" -o "$OUT" "$M/plugin/HakiosMetalCA.m" "${HM_HELPERS[@]}" "$M/plugin/ca_paths.c" "$M/plugin/mtlb_llvm35_upgrade.c" "$P_OUT/libhakios-metal.a" $MESA_LIBS \
		"$V/frontend.o" "$V/libadreno_metal_bridge.a" -lc++ -Wl,-dead_strip
	pac_strip "$OUT"
	"$LDID" -S "$OUT"
	echo "  HakiosMetal-m2v (with metal2vulkan + legacy A6xx): $(file -b "$OUT" | cut -c1-60), $(ext_filesize "$OUT") bytes"
fi
