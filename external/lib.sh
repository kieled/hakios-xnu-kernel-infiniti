# shellcheck shell=bash
# external/lib.sh: what the recipes in external/ share; sourced, not run.
#
# Every outside project is downloaded at one exact version (a git commit or a tarball with its SHA-256), our changes
# are one patch file beside the recipe, and nothing is taken from anywhere else. Where it goes:
#
#   EXT    downloads and build folders of the outside projects; default $XNUDEPS/build/turnip-m2v (out-of-tree,
#          beside the kernel's other build inputs, kernel/env.sh)
#   OBJ    where the finished pieces go, for darwin/userland/root26-darwin.sh (darwin/userland/env.sh: $IOS/obj)
#   LLVM   LLVM bin folder (clang, llvm-ar, llvm-nm, llvm-strip, llvm-install-name-tool, llvm-as);
#          default /opt/homebrew/opt/llvm/bin on macOS, /usr/lib/llvm-21/bin on Linux
#   LLD    LLD bin folder (ld64.lld); defaults to $LLVM or /opt/homebrew/opt/lld/bin on macOS
EXT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
_EXT_ROOT=$(cd "$EXT_DIR/../.." && pwd)
# Auto-detect local iPhoneOS16.5.sdk and ld64 on macOS before darwin/userland/env.sh runs, unless caller set them.
if [ -z "${DARWIN_SDK:-}" ] && [ -d "$_EXT_ROOT/sdks/iPhoneOS16.5.sdk" ]; then
	export DARWIN_SDK="$_EXT_ROOT/sdks/iPhoneOS16.5.sdk"
fi
if [ -z "${DARWIN_LD:-}" ] && [ "$(uname -s)" = Darwin ]; then
	for _ld in \
		/Library/Developer/CommandLineTools/usr/bin/ld \
		/Applications/Xcode.app/Contents/Developer/Toolchains/XcodeDefault.xctoolchain/usr/bin/ld; do
		if [ -x "$_ld" ]; then
			export DARWIN_LD="$_ld"
			break
		fi
	done
fi
# shellcheck source=../darwin/userland/env.sh
source "$EXT_DIR/../darwin/userland/env.sh"
EXT=${EXT:-$XNUDEPS/build/turnip-m2v}
if [ -z "${LLVM:-}" ]; then
	if [ -x /opt/homebrew/opt/llvm/bin/clang ]; then
		LLVM=/opt/homebrew/opt/llvm/bin
	else
		LLVM=/usr/lib/llvm-21/bin
	fi
fi
if [ -z "${LLD:-}" ]; then
	if [ -x "$LLVM/ld64.lld" ]; then
		LLD=$LLVM
	elif [ -x /opt/homebrew/opt/lld/bin/ld64.lld ]; then
		LLD=/opt/homebrew/opt/lld/bin
	elif command -v ld64.lld > /dev/null 2>&1; then
		LLD=$(dirname "$(command -v ld64.lld)")
	else
		LLD=$LLVM
	fi
fi
export EXT LLVM LLD
_EXT_EXTRA_PATH=""
for _d in /opt/homebrew/opt/bison/bin /opt/homebrew/opt/flex/bin; do
	[ -d "$_d" ] && _EXT_EXTRA_PATH="${_EXT_EXTRA_PATH:+$_EXT_EXTRA_PATH:}$_d"
done
export PATH="$LLD:$LLVM:${_EXT_EXTRA_PATH:+$_EXT_EXTRA_PATH:}$PATH"
mkdir -p "$EXT" "$OBJ"
# Mesa's code generators (isaspec's encode.py, ...) write declarations in Python's set order, which changes from one
# run to the next unless the string hash is fixed: with it fixed every build of the same sources is the same.
export PYTHONHASHSEED=0

ext_die() { echo "${0##*/}: $*" >&2; exit 1; }

# shellcheck disable=SC2120
ext_sha256() {
	if command -v sha256sum > /dev/null 2>&1; then
		sha256sum "$@"
	else
		shasum -a 256 "$@"
	fi
}

ext_sha256_check() {
	if command -v sha256sum > /dev/null 2>&1; then
		sha256sum -c --quiet -
	else
		shasum -a 256 -c -s -
	fi
}

ext_filesize() {
	if [ "$(uname -s)" = Darwin ]; then
		stat -f %z "$1"
	else
		stat -c %s "$1"
	fi
}

ext_nproc() {
	if [ "$(uname -s)" = Darwin ]; then
		sysctl -n hw.ncpu
	else
		nproc
	fi
}

# ext_need TOOL... : stop with where to get it when a tool is missing
ext_need() {
	local t
	for t in "$@"; do
		case $t in
			llvm) [ -x "$LLVM/clang" ] && [ -x "$LLD/ld64.lld" ] && [ -x "$LLVM/llvm-nm" ] ||
				ext_die "no LLVM+LLD in $LLVM / $LLD (brew install llvm lld, or sudo apt install llvm-21 clang-21 lld-21)";;
			sdk) [ -d "$SDK/usr/include" ] ||
				ext_die "no iPhoneOS 16.5 SDK at $SDK (theos: https://github.com/theos/sdks -> \$THEOS/sdks/iPhoneOS16.5.sdk)";;
			ldid) [ -x "$LDID" ] || command -v "$LDID" > /dev/null ||
				ext_die "no ldid ($LDID): install ldid (brew install ldid) or set LDID=FILE";;
			cargo) command -v cargo > /dev/null && rustup target list --installed 2>/dev/null | grep -qx aarch64-apple-ios ||
				ext_die "no Rust with the aarch64-apple-ios target (https://rustup.rs, then: rustup target add aarch64-apple-ios)";;
			*) command -v "$t" > /dev/null || ext_die "no $t on PATH (install it with your package manager)";;
		esac
	done
}

# ext_git URL COMMIT DIR [PATCH...]: DIR = a clone of URL at COMMIT with the patches applied (once; a clean
# checkout is patched again whenever the patches change). Only the one commit is fetched.
ext_git() {
	local url=$1 rev=$2 dir=$3; shift 3
	local stamp p sum
	sum=$( { echo "$rev"; for p in "$@"; do ext_sha256 < "$p"; done; } | ext_sha256 | cut -c1-16)
	stamp="$dir.patched"     # (beside the tree, not in it: Turnip's build id is the tree's git diff)
	if [ -f "$stamp" ] && [ "$(cat "$stamp")" = "$sum" ]; then return 0; fi
	if [ ! -d "$dir/.git" ]; then
		rm -rf "$dir"; mkdir -p "$dir"
		git -C "$dir" init -q
		git -C "$dir" remote add origin "$url"
	fi
	if [ "${EXT_GIT_HISTORY:-0}" = 1 ]; then
		git -C "$dir" fetch -q --tags origin || ext_die "could not fetch $url"
	fi
	git -C "$dir" cat-file -e "$rev^{commit}" 2>/dev/null ||
		git -C "$dir" fetch -q --depth 1 origin "$rev" ||
		git -C "$dir" fetch -q --filter=blob:none origin ||
		ext_die "could not fetch $rev from $url"
	git -C "$dir" -c advice.detachedHead=false checkout -q -f "$rev"
	git -C "$dir" clean -q -fdx
	[ "$(git -C "$dir" rev-parse HEAD)" = "$rev" ] || ext_die "$dir is not at $rev"
	for p in "$@"; do
		git -C "$dir" apply "$p" || ext_die "$(basename "$p") does not apply to $url at $rev"
	done
	echo "$sum" > "$stamp"
	echo "  $(basename "$dir"): $url at ${rev:0:12}, $# patch(es)"
}

# ext_file URL SHA256 FILE: FILE downloaded once and checked
ext_file() {
	local url=$1 sum=$2 file=$3
	if [ ! -f "$file" ] || ! echo "$sum  $file" | ext_sha256_check 2>/dev/null; then
		mkdir -p "$(dirname "$file")"
		curl -sSL --fail -o "$file.part" "$url" || ext_die "could not download $url"
		echo "$sum  $file.part" | ext_sha256_check || { rm -f "$file.part"; ext_die "$url: wrong SHA-256"; }
		mv "$file.part" "$file"
	fi
}

# ext_venv DIR: a Python venv with Mesa's build tools at the pinned versions
ext_venv() {
	local v=$1
	if [ ! -x "$v/bin/meson" ] || [ "$("$v/bin/meson" --version)" != 1.12.1 ]; then
		python3 -m venv "$v" || ext_die "python3 -m venv failed"
		"$v/bin/pip" -q install meson==1.12.1 ninja==1.13.2 Mako==1.4.3 MarkupSafe==3.0.4 PyYAML==6.0.3 packaging==26.3 ||
			ext_die "pip could not install Mesa's build tools into $v"
	fi
	export PATH=$v/bin:$PATH
}

# ext_arm64e FILE: an arm64 Mach-O's header made arm64e with the pointer-authentication ABI (0x80000002): code linked by
# ld64.lld for arm64, loaded into iOS 27's arm64e processes (Documentation/darwin26-boot.md)
ext_arm64e() {
	python3 -c '
import struct, sys
with open(sys.argv[1], "r+b") as f:
    magic, cputype = struct.unpack("<II", f.read(8))
    assert magic == 0xfeedfacf and cputype == 0x0100000c, "not a thin arm64 Mach-O"
    f.write(struct.pack("<I", 0x80000002))' "$1"
}
