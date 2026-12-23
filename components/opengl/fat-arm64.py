#!/usr/bin/env python3
"""fat-arm64.py FILE... (2026-11-28): give a thin "arm64e" library of ours an arm64 slice too, so arm64 apps (games
such as Geometry Dash) can load it. Our iOS 27 libraries built by darwin/userland/metal27.sh / external/turnip/build.sh
are arm64 CODE whose header was set to arm64e afterwards (CPU_SUBTYPE_ARM64E | the pointer-authentication ABI bit,
0x80000002): the arm64 slice is the same bytes with the header's subtype CPU_SUBTYPE_ARM64_ALL (0), signed again
(ldid -S); llvm-lipo/lipo makes the two one file in place. arm64e processes keep using the arm64e slice. A file that
is not such a thin arm64e one is left alone."""
import os, shutil, struct, subprocess, sys, tempfile

LDID = os.environ.get('LDID') or shutil.which('ldid') or os.path.expanduser('~/theos/toolchain/linux/iphone/bin/ldid')
LIPO = shutil.which('llvm-lipo') or shutil.which('lipo') or 'llvm-lipo'

for path in sys.argv[1:]:
    with open(path, 'rb') as f:
        magic, cputype, subtype = struct.unpack('<III', f.read(12))
    if magic != 0xfeedfacf or cputype != 0x0100000c or subtype != 0x80000002:
        print('fat-arm64.py: %s left alone (magic %#x cpu %#x subtype %#x)' % (path, magic, cputype, subtype))
        continue
    work = tempfile.mkdtemp()
    a64e, a64 = os.path.join(work, 'arm64e'), os.path.join(work, 'arm64')
    shutil.copy2(path, a64e)
    shutil.copy2(path, a64)
    with open(a64, 'r+b') as f:
        f.seek(8)
        f.write(struct.pack('<I', 0))
    ident = os.path.basename(path)
    subprocess.run([LDID, '-Cadhoc', '-I' + ident, '-S', a64e], check=True)
    subprocess.run([LDID, '-Cadhoc', '-I' + ident, '-S', a64], check=True)
    subprocess.run([LIPO, '-create', a64e, a64, '-output', path], check=True)
    shutil.rmtree(work)
    print('fat-arm64.py: %s: arm64e + arm64 (%d bytes)' % (path, os.path.getsize(path)))
