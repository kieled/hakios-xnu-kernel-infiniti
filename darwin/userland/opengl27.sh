#!/bin/bash
# darwin/userland/opengl27.sh: OpenGL ES for apps on iOS 27 (games such as Geometry Dash): EAGLContext's gl* table ->
# Mesa's OSMesa + zink -> Turnip. iOS 27's OpenGLES dispatches as 16.5's (TSD slot 30, table at +0x20, the 409
# offsets of userland/userland/src/eagl_slots.txt); games are arm64, so everything here is arm64, not arm64e like the
# rest of iOS 27's libraries.
# Into $OBJ/arm64-apps (not $OBJ: inj26.sh pacstrips every $OBJ/*.dylib, arm64e only); root26-darwin.sh copies the folder
# to /hakios/lib:
#   libhakios-opengl.dylib      the loader (components/opengl/opengl_loader.c: crash handler with backtraces, then opens
#                               the core); inject.conf names the games it goes into (root26-darwin.sh)
#   libhakios-openglcore.dylib  components/opengl/opengl_core.c + gl_osmesa.c + the generated table (eagl_gen.h)
#   libOSMesa.8.dylib           external/osmesa/build.sh's, with install name /hakios/lib/libOSMesa.8.dylib and Turnip
#                               path /hakios/lib/libvulkan_freedreno.dylib (zero /redwood/ leaks)
# Needs first: external/osmesa/build.sh.
set -euo pipefail
# shellcheck source=../../external/lib.sh
source "$(dirname "${BASH_SOURCE[0]}")/../../external/lib.sh"
ext_need llvm sdk ldid
C=$IOS_REPO/components/opengl
M=$EXT/osmesa/out
[ -f "$M/libOSMesa.8.dylib" ] || ext_die "no $M/libOSMesa.8.dylib: external/osmesa/build.sh first"
A=$OBJ/arm64-apps; G=$EXT/opengl-gen
mkdir -p "$A" "$G"
# the sources with the table generated for this Mesa (the gl* functions it exports, their prototypes)
cp "$C/opengl_core.c" "$C/opengl_loader.c" "$C/gl_osmesa.c" "$C/hakios.gl.h" "$G/"
(cd "$US" && python3 ./mkeagl.py src/eagl_slots.txt "$M/gl.xml" "$M/exported-gl.txt" "$G/opengl_core.c" > "$G/eagl_gen.h")

# Mesa, for /hakios/lib (verify Turnip path and zero /redwood/ leaks)
cp "$M/libOSMesa.8.dylib" "$A/libOSMesa.8.dylib"
python3 - "$A/libOSMesa.8.dylib" <<'PY'
import sys
data = open(sys.argv[1], 'rb').read()
assert b'/hakios/lib/libvulkan_freedreno.dylib\0' in data, 'missing /hakios/lib/libvulkan_freedreno.dylib in libOSMesa.8.dylib'
assert b'/redwood/' not in data, 'leaked /redwood/ path in libOSMesa.8.dylib'
print('  Mesa: verified /hakios/lib/libvulkan_freedreno.dylib (zero /redwood/ paths)')
PY
"$LLVM/llvm-install-name-tool" -id /hakios/lib/libOSMesa.8.dylib "$A/libOSMesa.8.dylib"
"$LDID" -S "$A/libOSMesa.8.dylib"

# the two libraries, arm64 (the games' architecture)
CC="xnu-clang -arch arm64 -isysroot $SDK -O1 -mios-version-min=16.0 --ld-path=$DARWIN_LD"
$CC -dynamiclib -install_name /hakios/lib/libhakios-openglcore.dylib -I"$G" \
	-Wno-unused-function -Wno-unused-variable -Wno-unused-parameter -Wno-deprecated-declarations \
	-o "$A/libhakios-openglcore.dylib" "$G/opengl_core.c" "$G/gl_osmesa.c" \
	-L"$A" -lOSMesa.8 -framework CoreFoundation -framework CoreGraphics -framework IOSurface -lobjc
$CC -dynamiclib -install_name /hakios/lib/libhakios-opengl.dylib -Wno-unused-parameter \
	-o "$A/libhakios-opengl.dylib" "$G/opengl_loader.c"
"$LDID" -S "$A/libhakios-openglcore.dylib"
"$LDID" -S "$A/libhakios-opengl.dylib"
for f in libhakios-opengl.dylib libhakios-openglcore.dylib libOSMesa.8.dylib; do
	echo "  $f: $(file -b "$A/$f" | cut -c1-40), $(ext_filesize "$A/$f") bytes"
done
