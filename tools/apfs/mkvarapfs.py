#!/usr/bin/env python3
"""mkvarapfs.py OUT [BLOCKS] [MKAPFS]: the empty data volume of iOS, as the blocks init writes the first time.

An APFS container of BLOCKS blocks of 4096 (default 2097147: darwin from block 3145728 to its end, what the kernel gives
out as /dev/rufs_darwin_var -- board/ufs.c, UFS_VAR_FIRST) with one volume, "Data", case-sensitive as iOS's
are, made by apfsprogs' mkapfs in a sparse file (or by sibling mkapfs.py when external mkapfs is unavailable);
what was written of it (the non-zero metadata blocks plus the checkpoint descriptor ring so var_apfs=format clears
any stale higher-XID checkpoints) goes into OUT:

    "HKVAPFS1"  u32 version 1, u32 block size, u64 container blocks, u32 runs, u32 0, u64 FNV-1a of what follows
    runs:       u64 first block, u64 blocks; then every run's bytes, in order

init/init.c (var_apfs=1) writes them into /dev/rufs_darwin_var when its block 0 is no container yet.
"""
import errno
import importlib.util
import os
import stat
import struct
import subprocess
import sys
import tempfile

BS = 4096
ZERO_BLK = b'\0' * BS


def fnv(data, h=0xcbf29ce484222325):
    for b in data:
        h = ((h ^ b) * 0x100000001b3) & 0xffffffffffffffff
    return h


def _load_mkapfs():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mkapfs.py')
    spec = importlib.util.spec_from_file_location('_hakios_mkapfs', path)
    if spec is None or spec.loader is None:
        sys.exit('mkvarapfs: cannot load sibling %s' % path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _build_with_python(img, blocks):
    mk = _load_mkapfs()
    root = mk.Node('', stat.S_IFDIR | 0o755)
    vol = mk.Volume(0, 'Data', root, compress=False, when=1683900000 * 1000000000)
    c = mk.Container([vol], slack=0, uuid_seed='var-apfs-%d' % blocks)
    vol.collect()
    used = c._layout(blocks)
    if used > blocks:
        sys.exit('mkvarapfs: %d blocks too small for empty APFS container (needs %d)' % (blocks, used))
    c.block_count = blocks
    c.write(img)


def _extract_runs(img, blocks):
    """Extract minimal 4096-byte block runs from sparse IMG.

    Uses SEEK_DATA/SEEK_HOLE when available, strips zero blocks outside the
    checkpoint descriptor ring (keeping the full descriptor ring so
    var_apfs=format wipes any stale higher-XID checkpoints on reformat),
    and returns (runs, data_chunks).
    """
    fd = os.open(img, os.O_RDONLY)
    try:
        size = blocks * BS
        blk0 = os.pread(fd, BS, 0)
        if len(blk0) != BS or blk0[32:36] != b'NXSB':
            sys.exit('mkvarapfs: no APFS container superblock (NXSB) at block 0')
        nx_blocks = struct.unpack_from('<Q', blk0, 40)[0]
        if nx_blocks > blocks:
            sys.exit('mkvarapfs: container block_count %d exceeds target %d' % (nx_blocks, blocks))
        desc_blocks, _, desc_base = struct.unpack_from('<IIQ', blk0, 104)
        desc_end = min(blocks, desc_base + desc_blocks) if desc_base < blocks else desc_base

        # Collect candidate block ranges via SEEK_DATA/SEEK_HOLE; fall back to
        # sequential 4096-byte scanning if SEEK_DATA/SEEK_HOLE is unsupported.
        ranges = []
        seek_supported = hasattr(os, 'SEEK_DATA') and hasattr(os, 'SEEK_HOLE')
        at = 0
        while seek_supported and at < size:
            try:
                d = os.lseek(fd, at, os.SEEK_DATA)
            except OSError as e:
                if e.errno == errno.ENXIO:
                    break
                seek_supported = False
                break
            try:
                h = os.lseek(fd, d, os.SEEK_HOLE)
            except OSError as e:
                if e.errno == errno.ENXIO:
                    h = size
                else:
                    seek_supported = False
                    break
            d0 = (d // BS) * BS
            h0 = min(size, ((h + BS - 1) // BS) * BS)
            if h0 > d0:
                ranges.append((d0 // BS, h0 // BS))
            at = h0
        if not seek_supported:
            ranges = [(0, blocks)]

        # Gather all non-zero blocks plus the checkpoint descriptor ring [desc_base, desc_end).
        # Preserving [desc_base, desc_base + desc_blocks) clears stale higher-XID NXSBs in the
        # descriptor ring while non-zero checkpoint data blocks referenced by the new NXSB are
        # already captured by the non-zero scan (so omitted zero data-ring blocks are never
        # referenced by apfs_w_open()).
        keep = {}
        chunk_blks = 256
        for r_start, r_end in ranges:
            for s_blk in range(r_start, r_end, chunk_blks):
                n_blks = min(chunk_blks, r_end - s_blk)
                raw = os.pread(fd, n_blks * BS, s_blk * BS)
                if not raw:
                    break
                got_blks = len(raw) // BS
                for i in range(got_blks):
                    blk = raw[i * BS:(i + 1) * BS]
                    bno = s_blk + i
                    if blk != ZERO_BLK or (desc_base <= bno < desc_end):
                        keep[bno] = blk
        for bno in range(desc_base, desc_end):
            if bno not in keep:
                keep[bno] = ZERO_BLK

        # Coalesce adjacent kept blocks into sorted runs.
        runs = []
        chunks = []
        sorted_bnos = sorted(keep)
        i = 0
        while i < len(sorted_bnos):
            start = sorted_bnos[i]
            end = start + 1
            while i + 1 < len(sorted_bnos) and sorted_bnos[i + 1] == end:
                i += 1
                end += 1
            runs.append((start, end - start))
            for bno in range(start, end):
                chunks.append(keep[bno])
            i += 1
        return nx_blocks, runs, b''.join(chunks)
    finally:
        os.close(fd)


def main():
    out = sys.argv[1]
    blocks = int(sys.argv[2]) if len(sys.argv) > 2 else 2097147
    mkapfs = sys.argv[3] if len(sys.argv) > 3 else os.path.expanduser('~/hakios/apfsprogs/mkapfs/mkapfs')
    use_external = bool(mkapfs) and os.path.isfile(mkapfs) and os.access(mkapfs, os.X_OK)
    with tempfile.TemporaryDirectory() as tmp:
        img = os.path.join(tmp, 'data.img')
        if use_external:
            with open(img, 'wb') as f:
                f.truncate(blocks * BS)
            subprocess.run([mkapfs, '-s', '-L', 'Data', img], check=True, stdout=subprocess.DEVNULL)
            backend = mkapfs
        else:
            _build_with_python(img, blocks)
            backend = 'mkapfs.py'
        nx_blocks, runs, data = _extract_runs(img, blocks)
    if not runs or runs[0][0] != 0:
        sys.exit('mkvarapfs: wrote no superblock at block 0')
    if len(runs) > 4096:
        sys.exit('mkvarapfs: too many runs (%d > 4096)' % len(runs))
    body = b''.join(struct.pack('<QQ', s, n) for s, n in runs) + data
    head = b'HKVAPFS1' + struct.pack('<IIQIIQ', 1, BS, nx_blocks, len(runs), 0, fnv(body))
    with open(out, 'wb') as f:
        f.write(head + body)
    print('mkvarapfs: %s (%s): %d blocks, %d runs, %d blocks written (%d bytes)' % (
        out, backend, nx_blocks, len(runs), sum(n for _, n in runs), len(head) + len(body)))


if __name__ == '__main__':
    main()
