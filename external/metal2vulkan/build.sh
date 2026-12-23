#!/bin/bash
# external/metal2vulkan/build.sh: Metal on Vulkan for the window server and apps (the Metal plug-in's GPU path,
# boot-arg metal_m2v=1): UniXNU's AdrenoMetal frontend (Objective-C++) over steelbrain's metal2vulkan (Rust) over Turnip
#   -> $EXT/m2v/out/frontend.o and $EXT/m2v/out/libadreno_metal_bridge.a, which darwin/userland/metal27.sh links into
#      the Metal plug-in (HakiosMetal-m2v)
#
# Sources (all fetched):
#   AdrenoMetal   https://github.com/UniXNU/AdrenoMetal at bfb49d4 (MIT), with adrenometal-bfb49d4.patch: upstream HakiOS's
#                 iOS 16 SDK changes (tools/m2v/adrenometal-ios16.patch) and melvincarroz/ios-hyper's fixes (Turnip surface
#                 naming, rotated surfaces, video surfaces, grey+alpha images, GPU wait limits, Core Image kernels from
#                 source, archive lookup fast-path, readable colour render targets)
#   metal2vulkan  https://github.com/steelbrain/metal2vulkan at 13d88d6e (GPL-2.0-or-later / LGPL-3.0-or-later), with
#                 metal2vulkan-13d88d6e.patch (same licence): iDroid's series (https://github.com/tiann/iDroid,
#                 gpu/patches/metal2vulkan at 10075dd, by its authors), UniXNU/metal2vulkan's runtime work and
#                 melvincarroz/ios-hyper's fixes (GPU wait limits, per-process pipeline cache, linked pipelines, queue
#                 recovery).
#   Rust crates   from crates.io, at the versions of Cargo.lock
#   Vulkan headers  Mesa's include/ (external/turnip/build.sh fetches Mesa)
# ios16-compat.h: upstream HakiOS's (tools/m2v): what AdrenoMetal takes from the iPadOS 17 SDK that 16.5's has not.
set -euo pipefail
# shellcheck source=../lib.sh
source "$(dirname "${BASH_SOURCE[0]}")/../lib.sh"
HERE=$EXT_DIR/metal2vulkan
RUST=${M2V_RUST:-1.99.1}
export PATH=$HOME/.cargo/bin:$PATH
ext_need llvm sdk git
command -v rustup > /dev/null || ext_die "no rustup (https://rustup.rs)"
# Find an installed toolchain matching $RUST with aarch64-apple-ios installed.
RUSTUP_TOOLCHAIN=
for tc in $(rustup toolchain list | awk '{print $1}'); do
	[ "$(rustup run "$tc" rustc --version 2>/dev/null | awk '{print $2}')" = "$RUST" ] || continue
	rustup target list --toolchain "$tc" --installed 2>/dev/null | grep -qx aarch64-apple-ios || continue
	RUSTUP_TOOLCHAIN=$tc; break
done
[ -n "$RUSTUP_TOOLCHAIN" ] || ext_die "no Rust $RUST with the iOS target: rustup toolchain install $RUST --target aarch64-apple-ios"
export RUSTUP_TOOLCHAIN
M2V_PIN=13d88d6e636b3b8052906604d8ec29a11eb212ec
AM_PIN=bfb49d4e7230e03898a51dea0d51c2ba79e69645
MESA=$EXT/turnip/mesa
[ -f "$MESA/include/vulkan/vulkan.h" ] || ext_die "no Mesa in $MESA: external/turnip/build.sh first"
B=$EXT/m2v
A=$B/AdrenoMetal; S=$B/metal2vulkan
mkdir -p "$B/out" "$B/obj" "$B/bridge"
ext_git https://github.com/UniXNU/AdrenoMetal.git $AM_PIN "$A" "$HERE/adrenometal-bfb49d4.patch"
ext_git https://github.com/steelbrain/metal2vulkan.git $M2V_PIN "$S" "$HERE/metal2vulkan-13d88d6e.patch"
cd "$B"
"$LLVM/llvm-as" -o obj/runtime_examples.air "$S/crates/metal2vulkan-validation/fixtures/public/examples/runtime_examples.ll"
"$LLVM/llvm-as" -o obj/function_constant.air "$S/crates/metal2vulkan-validation/fixtures/public/kernel_function_constant_gate_fold.ll"
"$LLVM/llvm-as" -o obj/scanout_convert.air "$A/shaders/scanout_convert.ll"
"$LLVM/llvm-as" -o obj/ycbcr_convert.air "$A/shaders/ycbcr_convert.ll"
# the shader cache's folder on the phone is named by this: another translator or patch, another folder
RID=$( { echo "$M2V_PIN"; cat "$HERE/metal2vulkan-13d88d6e.patch"; } | ext_sha256 | cut -c1-32)
cat > bridge/Cargo.toml <<EOF
[package]
name = "adreno-metal-bridge"
version = "0.1.0"
edition = "2024"
rust-version = "1.98"
[workspace]
[lib]
crate-type = ["staticlib"]
path = "$A/bridge/NativeMetalBridge.rs"
[dependencies]
metal2vulkan = { path = "$S/crates/metal2vulkan", features = ["ash"] }
metal2vulkan-runtime = { path = "$S/crates/metal2vulkan-runtime" }
libc = "0.2"
sha2 = { version = "0.10", features = ["asm"] }
[profile.release]
panic = "unwind"
debug = 1
lto = "fat"
codegen-units = 1
EOF
cp "$HERE/Cargo.lock" bridge/Cargo.lock
CC_aarch64_apple_ios=$LLVM/clang CFLAGS_aarch64_apple_ios="-target arm64-apple-ios16.0 -isysroot $SDK" \
AR_aarch64_apple_ios=$LLVM/llvm-ar IPHONEOS_DEPLOYMENT_TARGET=16.0 SDKROOT=$SDK \
NMB_RUNTIME_ID=$RID NMB_COMPONENT_ID=m2v-$RID NMB_FIXTURE_AIR=$B/obj/runtime_examples.air \
NMB_FC_AIR=$B/obj/function_constant.air NMB_SCANOUT_AIR=$B/obj/scanout_convert.air NMB_YCBCR_AIR=$B/obj/ycbcr_convert.air \
	cargo build --locked --release --manifest-path bridge/Cargo.toml --target aarch64-apple-ios --target-dir "$B/bridge/target" > cargo.log 2>&1 ||
	{ grep -E '^error|^warning: unused' -A6 cargo.log | head -40; tail -15 cargo.log; ext_die "cargo failed ($B/cargo.log)"; }
cp "$B/bridge/target/aarch64-apple-ios/release/libadreno_metal_bridge.a" out/
# LLVM 22+/23 defaults to emitting objc_msgSendClass$... stubs that ld64.lld does not synthesize yet; disable if supported.
OBJC_STUB_FLAGS=""
if "$LLVM/clang++" -target arm64-apple-ios16.0 -fno-objc-msgsend-class-selector-stubs -x objective-c++ -fsyntax-only /dev/null 2>/dev/null; then
	OBJC_STUB_FLAGS="-fno-objc-msgsend-class-selector-stubs"
fi
"$LLVM/clang++" -target arm64-apple-ios16.0 -isysroot "$SDK" -O2 -std=c++17 -fobjc-arc -Wno-deprecated-declarations \
	$OBJC_STUB_FLAGS -include "$HERE/ios16-compat.h" -include "$A/ios16-compat-bfb49d4.h" -I "$A" -I "$MESA/include" \
	-x objective-c++ -c "$A/NativeBridgeMetalFrontend.mm" -o out/frontend.o
echo "  metal2vulkan: $B/out: frontend.o ($(ext_filesize out/frontend.o) bytes), libadreno_metal_bridge.a ($(ext_filesize out/libadreno_metal_bridge.a) bytes)"
