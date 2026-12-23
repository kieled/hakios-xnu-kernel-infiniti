# external/: out-of-tree GPU stack builds (Turnip A840 + metal2vulkan + Zink/OSMesa)

Each recipe fetches one upstream project at a pinned commit or SHA-256-verified tarball, applies the
checked-in patch beside the recipe, and builds strictly out of tree inside `$EXT` (default:
`$XNUDEPS/build/turnip-m2v`, i.e. `/Users/kield/Projects/hakios-op15/xnu-12377-hakios-deps/build/turnip-m2v`).
No upstream tarballs, clones, or build outputs are ever stored inside `hakios-xnu-kernel/`.

## Build Order

Run after `kernel/build.sh` (which provides `$XNUDEPS/host/bin/xnu-clang`):

| Step | Output | Upstream Sources & Licenses |
|---|---|---|
| `external/turnip/build.sh` | `$OBJ/libvulkan_freedreno.dylib` | Mesa `85fda3b` (MIT) + `mesa-85fda3b-popsicle.patch` (based on `superboyyy/hakios-arm64e-dada` & `melvincarroz/ios-hyper`); UniXNU `Adreno740` `6fa7bae` (MIT) |
| `external/metal2vulkan/build.sh` | `$EXT/m2v/out/{frontend.o,libadreno_metal_bridge.a}` | UniXNU `AdrenoMetal` `bfb49d4` (MIT) + `adrenometal-bfb49d4.patch`; steelbrain `metal2vulkan` `13d88d6e` (GPL-2.0-or-later / LGPL-3.0-or-later) + `metal2vulkan-13d88d6e.patch` (includes iDroid `10075dd` & `melvincarroz/ios-hyper` series); Rust 1.99.1 (`aarch64-apple-ios`) |
| `darwin/userland/metal27.sh` | `$OBJ/HakiosMetal-m2v` | `components/metal/plugin` + Mesa 25.0.7 compiler (`$EXT/mesa-compiler`) + `metal2vulkan` objects above. Preserves existing `$OBJ/HakiosMetal` (Mesa 26.2.5 Gallium) untouched. |
| `external/osmesa/build.sh` | `$EXT/osmesa/out/{libOSMesa.8.dylib,exported-gl.txt,gl.xml}` | Mesa `25.0.7` (MIT) + `mesa/*.patch` (`zink-hakios.patch` loads `/hakios/lib/libvulkan_freedreno.dylib`); MoltenVK `v1.2.11` API headers (Apache-2.0) |
| `darwin/userland/opengl27.sh` | `$OBJ/arm64-apps/{libOSMesa.8.dylib,libhakios-openglcore.dylib,libhakios-opengl.dylib}` | `components/opengl` + OSMesa above |

## Host Prerequisites (macOS arm64 / Linux)

- LLVM + LLD (`brew install llvm lld` on macOS, or LLVM 21 on Linux)
- `iPhoneOS16.5.sdk` (auto-detected from `../sdks/iPhoneOS16.5.sdk` or `$DARWIN_SDK` / `$THEOS`)
- Xcode/CLT `ld` (for `osmesa`/`opengl27.sh`) and `ldid` (`brew install ldid`)
- Rust `1.99.1` with target `aarch64-apple-ios`
- Python 3.12 (`venv`), `git`, `curl`, `bison`, `flex`
