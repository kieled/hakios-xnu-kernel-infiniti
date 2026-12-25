#!/usr/bin/env python3
"""Make a video of a screen recording left by the kernel's display driver (boot-arg rec_secs=N),
and optionally audit extracted frames for fence inversions, timing stalls, and transient tile glitches.

usage: recording.py RECORDING [OUT.mp4] [--max-hold SECONDS] [--frames FOLDER] [--audit]
                    [--audit-out FILE] [--no-video] [--optional-video]
       recording.py --audit-dir FOLDER [--audit-out FILE]
       recording.py --self-test | --selftest

With --max-hold, no picture stays longer than that: the stretches in which nothing changes on the
screen (an emulated machine thinking about starting an application) are cut short, while whatever
moves keeps its real speed.

RECORDING is the piece of memory as the loader hands it over ("xl recording"; under QEMU, the
monitor's pmemsave): a header { "RWREC003", width, height, frames, oldest, began }, then for every
frame the time it was shown (nanoseconds from the first) and width x height pixels of three bytes
(R, G, B). With boot-arg rec_ring=1 the frames are a ring, "oldest" the place of the oldest, and what
is kept begins wherever the run's last frames began; "began" is when the first frame was recorded,
in nanoseconds of the kernel's time. ("RWREC002", a kernel before that, has no "began".)
The frames are not evenly spaced -- one is recorded whenever the screen changes -- so each is
repeated for as long as it stayed on the screen, at 30 pictures a second, and ffmpeg encodes
that. The picture is enlarged twice (it was recorded at a third of the panel's resolution).
"""
import argparse
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

FPS = 30
DEFAULT_GAP_THRESH_MS = 25.0
DEFAULT_FENCE_MAX_DT_MS = 100.0
DEFAULT_GRID = (8, 8)
DEFAULT_GLITCH_THRESH = 18.0
DEFAULT_SNAP_RATIO = 0.25
DEFAULT_SNAP_ABS_MAX = 36.0
DEFAULT_GLOBAL_MOTION_SPAN = 4.0
DEFAULT_NBR_MOTION_SPAN = 6.0
DEFAULT_NBR_PEAK_RATIO = 4.5


def parse_recording(data: bytes):
    """Parse RWREC002 / RWREC003 binary buffer -> (width, height, began_s, times_s, offsets, tags)."""
    if len(data) < 24:
        raise ValueError('recording.py: not a recording (too short)')
    magic, width, height, frames, oldest = struct.unpack_from('<8sIIII', data, 0)
    if magic not in (b'RWREC002', b'RWREC003') or not width or not height:
        raise ValueError('recording.py: not a recording')
    if magic == b'RWREC003' and len(data) < 32:
        raise ValueError('recording.py: truncated RWREC003 header')
    began = struct.unpack_from('<Q', data, 24)[0] / 1e9 if magic == b'RWREC003' else 0.0
    size = width * height * 3
    times, offsets, tags, at = [], [], [], 24 if magic == b'RWREC002' else 32
    for _ in range(frames):
        if at + 8 + size > len(data):
            break
        raw = struct.unpack_from('<Q', data, at)[0]
        times.append((raw & ((1 << 40) - 1)) / 1e9)
        tags.append((raw >> 40 & 0xffff, raw >> 56))   # (the kernel's surface id and the low bits of its GPU submission)
        offsets.append(at + 8)
        at += 8 + size
    if magic == b'RWREC003' and 0 < oldest < len(times):
        # (rec_ring: the memory went round; the oldest frame is at that place, the newest just before it)
        times = times[oldest:] + times[:oldest]
        offsets = offsets[oldest:] + offsets[:oldest]
        tags = tags[oldest:] + tags[:oldest]
    return width, height, began, times, offsets, tags


def extract_frames(data: bytes, width: int, height: int, began: float, times, offsets, tags, folder):
    """Write NNNNNNNNNN.ppm frames and tags.txt into folder."""
    size = width * height * 3
    os.makedirs(folder, exist_ok=True)
    header = f'P6 {width} {height} 255\n'.encode('ascii')
    for t, o in zip(times, offsets):
        out_ppm = os.path.join(folder, f'{int((began + t) * 1000):010d}.ppm')
        with open(out_ppm, 'wb') as f:
            f.write(header)
            f.write(data[o:o + size])
    with open(os.path.join(folder, 'tags.txt'), 'w', encoding='ascii') as f:
        for t, (sid, drawn) in zip(times, tags):
            f.write(f'{int((began + t) * 1000):010d} {sid} {drawn}\n')
    if times:
        print(f'{folder}: {len(times)} frames, from {began + times[0]:.3f} s to {began + times[-1]:.3f} s of the kernel\'s time')
    else:
        print(f'{folder}: 0 frames')


def parse_ppm(path: Path):
    """Pure-stdlib binary P6 PPM parser -> (width, height, rgb_bytes)."""
    raw = Path(path).read_bytes()
    n = len(raw)
    pos = 0
    tokens = []
    while len(tokens) < 4:
        while pos < n and raw[pos] in b' \t\r\n':
            pos += 1
        if pos >= n:
            raise ValueError(f'{path}: truncated PPM header')
        if raw[pos] == ord('#'):
            while pos < n and raw[pos] != ord('\n'):
                pos += 1
            continue
        start = pos
        while pos < n and raw[pos] not in b' \t\r\n#':
            pos += 1
        tokens.append(raw[start:pos])
    if tokens[0] != b'P6':
        raise ValueError(f'{path}: expected P6 PPM, got {tokens[0]!r}')
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval != 255 or width <= 0 or height <= 0:
        raise ValueError(f'{path}: unsupported PPM geometry {width}x{height} maxval={maxval}')
    # P6 specifies exactly one whitespace character after maxval before pixel payload
    if pos < n and raw[pos] in b' \t\r\n':
        pos += 1
    expected = width * height * 3
    if n - pos < expected:
        raise ValueError(f'{path}: truncated pixel payload ({n - pos} < {expected})')
    return width, height, raw[pos:pos + expected]


def _tile_bounds(width: int, height: int, grid_cols: int, grid_rows: int):
    bounds = []
    for ty in range(grid_rows):
        y0 = (ty * height) // grid_rows
        y1 = ((ty + 1) * height) // grid_rows
        for tx in range(grid_cols):
            x0 = (tx * width) // grid_cols
            x1 = ((tx + 1) * width) // grid_cols
            bounds.append((tx, ty, x0, y0, x1, y1))
    return bounds


def _frame_tile_signatures(rgb: bytes, width: int, height: int, bounds):
    """Compute per-tile (mean_r, mean_g, mean_b, 4x4_sample_bytes) using fast C-level bytes slices & sum()."""
    row_stride = width * 3
    sigs = []
    for _tx, _ty, x0, y0, x1, y1 in bounds:
        tw = max(1, x1 - x0)
        th = max(1, y1 - y0)
        sy = max(1, th // 16)
        r_sum = g_sum = b_sum = 0
        rows_sampled = 0
        x0_3 = x0 * 3
        x1_3 = x1 * 3
        for y in range(y0, y1, sy):
            base = y * row_stride
            r_sum += sum(rgb[base + x0_3:base + x1_3:3])
            g_sum += sum(rgb[base + x0_3 + 1:base + x1_3:3])
            b_sum += sum(rgb[base + x0_3 + 2:base + x1_3:3])
            rows_sampled += 1
        denom = float(tw * rows_sampled)
        mean_rgb = (r_sum / denom, g_sum / denom, b_sum / denom)
        # Coarse 4x4 point sample inside tile catches localized zero-mean pattern corruption
        samples = bytearray(48)
        si = 0
        for py in range(4):
            y = y0 + ((py * 2 + 1) * th) // 8
            if y >= y1:
                y = y1 - 1
            rbase = y * row_stride
            for px in range(4):
                x = x0 + ((px * 2 + 1) * tw) // 8
                if x >= x1:
                    x = x1 - 1
                off = rbase + x * 3
                samples[si] = rgb[off]
                samples[si + 1] = rgb[off + 1]
                samples[si + 2] = rgb[off + 2]
                si += 3
        sigs.append((mean_rgb, bytes(samples)))
    return sigs


def _tile_delta(sig_a, sig_b) -> float:
    (ra, ga, ba), sa = sig_a
    (rb, gb, bb), sb = sig_b
    mean_d = (abs(ra - rb) + abs(ga - gb) + abs(ba - bb)) / 3.0
    if sa == sb:
        return mean_d
    pix_d = sum(abs(a - b) for a, b in zip(sa, sb)) / len(sa)
    return mean_d if mean_d >= pix_d else pix_d


def _percentile(sorted_vals, pct: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return float(sorted_vals[0])
    idx = (pct / 100.0) * (len(sorted_vals) - 1)
    lo = int(idx)
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def _neighbor_mean_span(d_spans, tx: int, ty: int, grid_cols: int, grid_rows: int) -> float:
    total = 0.0
    count = 0
    for dy in (-1, 0, 1):
        ny = ty + dy
        if ny < 0 or ny >= grid_rows:
            continue
        row = ny * grid_cols
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            nx = tx + dx
            if 0 <= nx < grid_cols:
                total += d_spans[row + nx]
                count += 1
    return (total / count) if count else 0.0


def audit_frames_dir(
    folder,
    *,
    gap_thresh_ms: float = DEFAULT_GAP_THRESH_MS,
    fence_max_dt_ms: float = DEFAULT_FENCE_MAX_DT_MS,
    grid=DEFAULT_GRID,
    glitch_thresh: float = DEFAULT_GLITCH_THRESH,
    snap_ratio: float = DEFAULT_SNAP_RATIO,
    snap_abs_max: float = DEFAULT_SNAP_ABS_MAX,
    global_motion_span: float = DEFAULT_GLOBAL_MOTION_SPAN,
    nbr_motion_span: float = DEFAULT_NBR_MOTION_SPAN,
    nbr_peak_ratio: float = DEFAULT_NBR_PEAK_RATIO,
):
    """Audit extracted NNNNNNNNNN.ppm frames + tags.txt for:
      a) Same-sid backwards/stale drawn_lo8 fence inversions (mod-256 wrap-aware, guarded by same-sid dt_ms < fence_max_dt_ms)
      b) Inter-frame timestamp gaps > gap_thresh_ms (+ p50/p95/max frame time)
      c) 1-frame and 2-frame localized transient tile flash/glitch anomalies
    """
    folder = Path(folder)
    tags_path = folder / 'tags.txt'
    if not tags_path.is_file():
        raise FileNotFoundError(f'missing tags.txt in {folder}')

    entries = []
    for raw_line in tags_path.read_text(encoding='ascii', errors='replace').splitlines():
        parts = raw_line.split()
        if len(parts) < 3:
            continue
        ts_str, sid_s, drawn_s = parts[0], parts[1], parts[2]
        entries.append((ts_str, int(ts_str), int(sid_s), int(drawn_s) & 0xFF))

    fence_inversions = []
    last_by_sid = {}
    for idx, (_ts_str, ts_ms, sid, drawn) in enumerate(entries):
        if sid != 0 and sid in last_by_sid:
            prev_drawn, prev_ts_ms = last_by_sid[sid]
            dt_ms = ts_ms - prev_ts_ms
            delta = ((drawn - prev_drawn + 128) % 256) - 128
            # Guard 8-bit drawn_lo8 wrap against large inter-frame gaps (>= fence_max_dt_ms, default 100 ms):
            # during long stalls (e.g. +250..+1194 ms early-boot pauses), >128 GPU submits can legitimately wrap
            # the low 8 bits and make a strictly increasing submission counter appear negative mod 256.
            if delta < 0 and 0 <= dt_ms < fence_max_dt_ms:
                fence_inversions.append({
                    'index': idx,
                    'prev_ts_ms': prev_ts_ms,
                    'ts_ms': ts_ms,
                    'dt_ms': dt_ms,
                    'sid': sid,
                    'prev_drawn': prev_drawn,
                    'cur_drawn': drawn,
                    'delta': delta,
                })
        if sid != 0:
            last_by_sid[sid] = (drawn, ts_ms)

    dts = []
    timestamp_gaps = []
    timestamp_regressions = []
    for idx in range(1, len(entries)):
        prev_ts = entries[idx - 1][1]
        ts_ms = entries[idx][1]
        sid = entries[idx][2]
        drawn = entries[idx][3]
        dt_ms = ts_ms - prev_ts
        if dt_ms < 0:
            timestamp_regressions.append({
                'index': idx, 'prev_ts_ms': prev_ts, 'ts_ms': ts_ms,
                'dt_ms': dt_ms, 'sid': sid, 'drawn': drawn,
            })
        else:
            dts.append(dt_ms)
            if dt_ms > gap_thresh_ms:
                timestamp_gaps.append({
                    'index': idx, 'prev_ts_ms': prev_ts, 'ts_ms': ts_ms,
                    'dt_ms': dt_ms, 'sid': sid, 'drawn': drawn,
                })

    sorted_dts = sorted(dts)
    frame_time_stats = {
        'count': len(sorted_dts),
        'min_ms': float(sorted_dts[0]) if sorted_dts else 0.0,
        'p50_ms': _percentile(sorted_dts, 50.0),
        'p95_ms': _percentile(sorted_dts, 95.0),
        'max_ms': float(sorted_dts[-1]) if sorted_dts else 0.0,
        'mean_ms': (sum(sorted_dts) / len(sorted_dts)) if sorted_dts else 0.0,
    }

    grid_cols, grid_rows = grid
    width = height = 0
    bounds = None
    frame_sigs = []
    missing_ppms = []
    for idx, (ts_str, ts_ms, _sid, _drawn) in enumerate(entries):
        ppm_path = folder / f'{ts_str}.ppm'
        if not ppm_path.is_file():
            missing_ppms.append((idx, str(ppm_path)))
            frame_sigs.append(None)
            continue
        w, h, rgb = parse_ppm(ppm_path)
        if bounds is None:
            width, height = w, h
            bounds = _tile_bounds(width, height, grid_cols, grid_rows)
        elif (w, h) != (width, height):
            raise ValueError(f'{ppm_path}: geometry changed {w}x{h} != {width}x{height}')
        frame_sigs.append(_frame_tile_signatures(rgb, width, height, bounds))

    glitches_1f = []
    flagged_1f_pairs = set()  # (frame_idx, tile_idx)
    if bounds is not None and len(frame_sigs) >= 3:
        ntiles = len(bounds)
        for i in range(1, len(frame_sigs) - 1):
            sp, sc, sn = frame_sigs[i - 1], frame_sigs[i], frame_sigs[i + 1]
            if sp is None or sc is None or sn is None:
                continue
            d_spans = [_tile_delta(sp[ti], sn[ti]) for ti in range(ntiles)]
            if _percentile(sorted(d_spans), 50.0) >= global_motion_span:
                continue
            bad_tiles = []
            for ti in range(ntiles):
                d_prev = _tile_delta(sp[ti], sc[ti])
                if d_prev < glitch_thresh:
                    continue
                d_next = _tile_delta(sc[ti], sn[ti])
                if d_next < glitch_thresh:
                    continue
                peak = min(d_prev, d_next)
                d_span = d_spans[ti]
                if d_span <= snap_abs_max and d_span <= snap_ratio * peak:
                    tx, ty, x0, y0, x1, y1 = bounds[ti]
                    nbr_span = _neighbor_mean_span(d_spans, tx, ty, grid_cols, grid_rows)
                    if nbr_span >= nbr_motion_span and peak < nbr_peak_ratio * nbr_span:
                        continue
                    flagged_1f_pairs.add((i, ti))
                    bad_tiles.append({
                        'tx': tx, 'ty': ty,
                        'bbox': (x0, y0, x1, y1),
                        'delta': round(peak, 2),
                        'd_prev': round(d_prev, 2),
                        'd_next': round(d_next, 2),
                        'd_span': round(d_span, 2),
                    })
            if bad_tiles:
                bad_tiles.sort(key=lambda t: t['delta'], reverse=True)
                _ts_str, ts_ms, sid, drawn = entries[i]
                glitches_1f.append({
                    'index': i,
                    'ts_ms': ts_ms,
                    'sid': sid,
                    'drawn': drawn,
                    'tiles': bad_tiles,
                })

    glitches_2f = []
    if bounds is not None and len(frame_sigs) >= 4:
        ntiles = len(bounds)
        for i in range(1, len(frame_sigs) - 2):
            s0, s1, s2, s3 = frame_sigs[i - 1], frame_sigs[i], frame_sigs[i + 1], frame_sigs[i + 2]
            if s0 is None or s1 is None or s2 is None or s3 is None:
                continue
            d_spans = [_tile_delta(s0[ti], s3[ti]) for ti in range(ntiles)]
            if _percentile(sorted(d_spans), 50.0) >= global_motion_span:
                continue
            bad_tiles = []
            for ti in range(ntiles):
                if (i, ti) in flagged_1f_pairs or (i + 1, ti) in flagged_1f_pairs:
                    continue
                d_in = _tile_delta(s0[ti], s1[ti])
                if d_in < glitch_thresh:
                    continue
                d_out = _tile_delta(s2[ti], s3[ti])
                if d_out < glitch_thresh:
                    continue
                d_mid0 = _tile_delta(s0[ti], s2[ti])
                d_mid1 = _tile_delta(s1[ti], s3[ti])
                if d_mid0 < glitch_thresh * 0.7 or d_mid1 < glitch_thresh * 0.7:
                    continue
                peak = min(d_in, d_out)
                d_span = d_spans[ti]
                if d_span <= snap_abs_max and d_span <= snap_ratio * peak:
                    tx, ty, x0, y0, x1, y1 = bounds[ti]
                    nbr_span = _neighbor_mean_span(d_spans, tx, ty, grid_cols, grid_rows)
                    if nbr_span >= nbr_motion_span and peak < nbr_peak_ratio * nbr_span:
                        continue
                    bad_tiles.append({
                        'tx': tx, 'ty': ty,
                        'bbox': (x0, y0, x1, y1),
                        'delta': round(peak, 2),
                        'd_in': round(d_in, 2),
                        'd_out': round(d_out, 2),
                        'd_span': round(d_span, 2),
                    })
            if bad_tiles:
                bad_tiles.sort(key=lambda t: t['delta'], reverse=True)
                _ts0, ts_ms, sid, drawn = entries[i]
                _ts1, ts_ms_end, sid_end, drawn_end = entries[i + 1]
                glitches_2f.append({
                    'index': i,
                    'index_end': i + 1,
                    'ts_ms': ts_ms,
                    'ts_ms_end': ts_ms_end,
                    'sid': sid,
                    'drawn': drawn,
                    'sid_end': sid_end,
                    'drawn_end': drawn_end,
                    'tiles': bad_tiles,
                })

    duration_ms = (entries[-1][1] - entries[0][1]) if len(entries) >= 2 else 0
    return {
        'folder': str(folder),
        'frame_count': len(entries),
        'width': width,
        'height': height,
        'grid': (grid_cols, grid_rows),
        'duration_ms': duration_ms,
        'missing_ppms': missing_ppms,
        'fence_inversions': fence_inversions,
        'frame_time_stats': frame_time_stats,
        'gap_thresh_ms': gap_thresh_ms,
        'timestamp_gaps': timestamp_gaps,
        'timestamp_regressions': timestamp_regressions,
        'glitches_1f': glitches_1f,
        'glitches_2f': glitches_2f,
        'has_anomalies': bool(
            fence_inversions or timestamp_gaps or timestamp_regressions or glitches_1f or glitches_2f or missing_ppms
        ),
    }


def format_audit_report(result: dict) -> str:
    lines = []
    st = result['frame_time_stats']
    lines.append(
        f"recording-audit: {result['frame_count']} frames ({result['width']}x{result['height']}, "
        f"grid {result['grid'][0]}x{result['grid'][1]}), span {result['duration_ms'] / 1000.0:.3f} s"
    )
    lines.append(
        f"  frame times: p50={st['p50_ms']:.1f} ms  p95={st['p95_ms']:.1f} ms  "
        f"max={st['max_ms']:.1f} ms  mean={st['mean_ms']:.1f} ms  (n={st['count']})"
    )

    gaps = result['timestamp_gaps']
    lines.append(f"  timestamp gaps > {result['gap_thresh_ms']:.0f} ms: {len(gaps)}")
    for g in sorted(gaps, key=lambda x: x['dt_ms'], reverse=True)[:15]:
        lines.append(
            f"    gap frame={g['index']} ts={g['prev_ts_ms']}->{g['ts_ms']} ms "
            f"(+{g['dt_ms']} ms) sid={g['sid']} drawn={g['drawn']}"
        )
    if result['timestamp_regressions']:
        lines.append(f"  timestamp regressions (<0 ms): {len(result['timestamp_regressions'])}")
        for g in result['timestamp_regressions'][:10]:
            lines.append(
                f"    regress frame={g['index']} ts={g['prev_ts_ms']}->{g['ts_ms']} ms "
                f"({g['dt_ms']} ms) sid={g['sid']} drawn={g['drawn']}"
            )

    invs = result['fence_inversions']
    lines.append(f"  fence inversions (same-sid backwards drawn_lo8): {len(invs)}")
    for inv in invs[:20]:
        lines.append(
            f"    fence frame={inv['index']} ts={inv['ts_ms']} ms (+{inv['dt_ms']} ms) sid={inv['sid']} "
            f"drawn={inv['prev_drawn']}->{inv['cur_drawn']} (mod256 delta={inv['delta']})"
        )

    g1 = result['glitches_1f']
    g2 = result['glitches_2f']
    lines.append(f"  1-frame transient tile glitches: {len(g1)}")
    for ev in g1[:25]:
        top = ', '.join(
            f"({t['tx']},{t['ty']})[{t['bbox'][0]}:{t['bbox'][2]},{t['bbox'][1]}:{t['bbox'][3]}] "
            f"d={t['delta']:.1f} (prev={t['d_prev']:.1f} next={t['d_next']:.1f} span={t['d_span']:.1f})"
            for t in ev['tiles'][:4]
        )
        more = f" +{len(ev['tiles']) - 4} tiles" if len(ev['tiles']) > 4 else ''
        lines.append(
            f"    glitch1f frame={ev['index']} ts={ev['ts_ms']} ms sid={ev['sid']} drawn={ev['drawn']} "
            f"tiles={len(ev['tiles'])}: {top}{more}"
        )

    lines.append(f"  2-frame transient tile glitches: {len(g2)}")
    for ev in g2[:25]:
        top = ', '.join(
            f"({t['tx']},{t['ty']})[{t['bbox'][0]}:{t['bbox'][2]},{t['bbox'][1]}:{t['bbox'][3]}] "
            f"d={t['delta']:.1f} (in={t['d_in']:.1f} out={t['d_out']:.1f} span={t['d_span']:.1f})"
            for t in ev['tiles'][:4]
        )
        more = f" +{len(ev['tiles']) - 4} tiles" if len(ev['tiles']) > 4 else ''
        lines.append(
            f"    glitch2f frames={ev['index']}..{ev['index_end']} ts={ev['ts_ms']}..{ev['ts_ms_end']} ms "
            f"sid={ev['sid']} drawn={ev['drawn']}->{ev['drawn_end']} tiles={len(ev['tiles'])}: {top}{more}"
        )

    if result['missing_ppms']:
        lines.append(f"  missing PPM files: {len(result['missing_ppms'])}")

    verdict = 'ANOMALIES DETECTED' if result['has_anomalies'] else 'CLEAN'
    lines.append(f"recording-audit: verdict={verdict}")
    return '\n'.join(lines)


def _synth_frame(width: int, height: int, step: int, glitch_tile=None) -> bytes:
    """Render a smooth moving gradient + sliding panel, with an optional localized tile flash."""
    buf = bytearray(width * height * 3)
    # Moving soft box (slides 4 px per frame diagonally)
    bx0 = 16 + step * 4
    by0 = 20 + step * 3
    bx1 = bx0 + 48
    by1 = by0 + 48
    for y in range(height):
        row_off = y * width * 3
        bg_b = (40 + (y * 120) // height) & 0xFF
        in_y = by0 <= y < by1
        for x in range(width):
            off = row_off + x * 3
            r = (25 + ((x + step * 2) * 80) // width) & 0xFF
            g = (35 + ((y + step * 2) * 70) // height) & 0xFF
            b = bg_b
            if in_y and bx0 <= x < bx1:
                r = min(255, r + 90)
                g = min(255, g + 70)
                b = min(255, b + 50)
            buf[off] = r
            buf[off + 1] = g
            buf[off + 2] = b
    if glitch_tile is not None:
        gx, gy, grid_cols, grid_rows = glitch_tile
        x0 = (gx * width) // grid_cols
        x1 = ((gx + 1) * width) // grid_cols
        y0 = (gy * height) // grid_rows
        y1 = ((gy + 1) * height) // grid_rows
        for y in range(y0, y1):
            row_off = y * width * 3
            for x in range(x0, x1):
                off = row_off + x * 3
                buf[off] = 245
                buf[off + 1] = 240
                buf[off + 2] = 235
    return bytes(buf)


def run_self_test() -> int:
    """Synthetic PPM + RWREC003 self-test verifying 0 false positives on smooth motion and exact glitch detection."""
    w, h = 160, 160

    def write_seq(folder: Path, frames_rgb, meta):
        hdr = f'P6 {w} {h} 255\n'.encode('ascii')
        with (folder / 'tags.txt').open('w', encoding='ascii') as tf:
            for rgb, (ts_ms, sid, drawn) in zip(frames_rgb, meta):
                (folder / f'{ts_ms:010d}.ppm').write_bytes(hdr + rgb)
                tf.write(f'{ts_ms:010d} {sid} {drawn}\n')

    with tempfile.TemporaryDirectory(prefix='recording_selftest_') as tmp:
        root = Path(tmp)

        # 1. Smooth motion + mod-256 drawn wrap -> 0 false positives
        d_smooth = root / 'smooth'
        d_smooth.mkdir()
        smooth_frames = [_synth_frame(w, h, i) for i in range(12)]
        smooth_meta = [(1000 + i * 16, 7, (252 + i) & 0xFF) for i in range(12)]
        write_seq(d_smooth, smooth_frames, smooth_meta)
        r_smooth = audit_frames_dir(d_smooth)
        assert not r_smooth['has_anomalies'], f'false positive on smooth motion:\n{format_audit_report(r_smooth)}'
        assert r_smooth['glitches_1f'] == []
        assert r_smooth['glitches_2f'] == []
        assert r_smooth['fence_inversions'] == []
        assert r_smooth['timestamp_gaps'] == []

        # 2. Injected 1-frame localized glitch in tile (3, 4) at frame 5 -> exact catch, 0 other FPs
        d_g1 = root / 'glitch1'
        d_g1.mkdir()
        g1_frames = [_synth_frame(w, h, i, glitch_tile=(3, 4, 8, 8) if i == 5 else None) for i in range(12)]
        write_seq(d_g1, g1_frames, smooth_meta)
        r_g1 = audit_frames_dir(d_g1)
        assert len(r_g1['glitches_1f']) == 1, f'expected 1 glitch1f:\n{format_audit_report(r_g1)}'
        ev1 = r_g1['glitches_1f'][0]
        assert ev1['index'] == 5 and ev1['ts_ms'] == 1080 and ev1['sid'] == 7 and ev1['drawn'] == 1
        assert [(t['tx'], t['ty']) for t in ev1['tiles']] == [(3, 4)], f"wrong tiles: {ev1['tiles']}"
        assert r_g1['glitches_2f'] == [], f"unexpected 2f glitch: {r_g1['glitches_2f']}"

        # 3. Injected 2-frame localized glitch in tile (6, 2) at frames 6..7 -> exact catch
        d_g2 = root / 'glitch2'
        d_g2.mkdir()
        g2_frames = [_synth_frame(w, h, i, glitch_tile=(6, 2, 8, 8) if i in (6, 7) else None) for i in range(12)]
        write_seq(d_g2, g2_frames, smooth_meta)
        r_g2 = audit_frames_dir(d_g2)
        assert r_g2['glitches_1f'] == [], f"unexpected 1f glitch: {r_g2['glitches_1f']}"
        assert len(r_g2['glitches_2f']) == 1, f'expected 1 glitch2f:\n{format_audit_report(r_g2)}'
        ev2 = r_g2['glitches_2f'][0]
        assert ev2['index'] == 6 and ev2['index_end'] == 7
        assert [(t['tx'], t['ty']) for t in ev2['tiles']] == [(6, 2)], f"wrong tiles: {ev2['tiles']}"

        # 4. Fence inversions (normal + mod-256 wrap) & 42 ms gap
        d_meta = root / 'meta'
        d_meta.mkdir()
        bad_meta = [
            (2000, 9, 2),
            (2016, 9, 3),
            (2032, 9, 2),   # backwards -1
            (2048, 9, 0),   # forwards -2 -> +254? wait: 2->0 is -2 (backwards!)
            (2090, 9, 1),   # +42 ms gap
            (2106, 9, 0),   # backwards -1
            (2122, 9, 255), # backwards -1 across mod-256 wrap
            (2138, 9, 0),   # forwards +1 across mod-256 wrap (valid!)
        ]
        write_seq(d_meta, [_synth_frame(w, h, i) for i in range(len(bad_meta))], bad_meta)
        r_meta = audit_frames_dir(d_meta)
        inv_indices = [(x['index'], x['delta']) for x in r_meta['fence_inversions']]
        assert inv_indices == [(2, -1), (3, -2), (5, -1), (6, -1)], f'unexpected fence inversions: {inv_indices}'
        assert len(r_meta['timestamp_gaps']) == 1 and r_meta['timestamp_gaps'][0]['dt_ms'] == 42
        assert r_meta['glitches_1f'] == [] and r_meta['glitches_2f'] == []

        # 5. RWREC003 binary round-trip with rec_ring=1 wrap (oldest=3) + injected 1-frame glitch
        nframes = 8
        oldest = 3
        began_ns = 5_000_000_000  # 5.0 s
        logical = [
            (i * 16_000_000, 12, (254 + i) & 0xFF, _synth_frame(w, h, i, glitch_tile=(2, 5, 8, 8) if i == 4 else None))
            for i in range(nframes)
        ]
        # Ring buffer stores logical[nframes-oldest:] at indices 0..oldest-1 and logical[:nframes-oldest] at oldest..
        ring_order = logical[nframes - oldest:] + logical[:nframes - oldest]
        blob = bytearray(struct.pack('<8sIIIIQ', b'RWREC003', w, h, nframes, oldest, began_ns))
        for t_ns, sid, drawn, rgb in ring_order:
            word = (t_ns & ((1 << 40) - 1)) | ((sid & 0xFFFF) << 40) | ((drawn & 0xFF) << 56)
            blob += struct.pack('<Q', word) + rgb
        pw, ph, pbegan, ptimes, poffsets, ptags = parse_recording(bytes(blob))
        assert (pw, ph) == (w, h) and len(ptimes) == nframes
        d_rt = root / 'roundtrip'
        extract_frames(bytes(blob), pw, ph, pbegan, ptimes, poffsets, ptags, d_rt)
        r_rt = audit_frames_dir(d_rt)
        assert len(r_rt['glitches_1f']) == 1 and r_rt['glitches_1f'][0]['index'] == 4
        assert [(t['tx'], t['ty']) for t in r_rt['glitches_1f'][0]['tiles']] == [(2, 5)]
        assert r_rt['fence_inversions'] == [] and r_rt['timestamp_gaps'] == []

        # 6. Rapid global unlock fly-in animation (full-screen shift + fast icon crossing tile in 1 frame) -> 0 FPs
        d_fly = root / 'flyin'
        d_fly.mkdir()
        fly_frames = []
        for i in range(10):
            buf = bytearray(w * h * 3)
            # Global wallpaper zoom/fade shift across all tiles
            bg_r = min(255, 25 + i * 16)
            bg_g = min(255, 40 + i * 14)
            bg_b = min(255, 65 + i * 12)
            # Bright icon flying rapidly across tile (3, 3) on frame 5
            ix0, ix1 = i * 20 - 40, i * 20 - 16
            iy0, iy1 = 60, 84
            for y in range(h):
                row_off = y * w * 3
                in_y = iy0 <= y < iy1
                for x in range(w):
                    off = row_off + x * 3
                    if in_y and ix0 <= x < ix1:
                        buf[off], buf[off + 1], buf[off + 2] = 240, 235, 220
                    else:
                        buf[off] = (bg_r + (x * 40) // w) & 0xFF
                        buf[off + 1] = (bg_g + (y * 40) // h) & 0xFF
                        buf[off + 2] = bg_b
            fly_frames.append(bytes(buf))
        fly_meta = [(3000 + i * 16, 10, (10 + i) & 0xFF) for i in range(10)]
        write_seq(d_fly, fly_frames, fly_meta)
        r_fly = audit_frames_dir(d_fly)
        assert not r_fly['has_anomalies'], f'false positive on global fly-in animation:\n{format_audit_report(r_fly)}'

        # 7. Static-scene full-screen 1-frame blink (e.g. wallpaper transparency flash) -> caught
        d_blink = root / 'blink'
        d_blink.mkdir()
        static_ok = _synth_frame(w, h, 0)
        static_black = bytes(w * h * 3)
        blink_frames = [static_black if i == 4 else static_ok for i in range(8)]
        blink_meta = [(4000 + i * 16, 11, (20 + i) & 0xFF) for i in range(8)]
        write_seq(d_blink, blink_frames, blink_meta)
        r_blink = audit_frames_dir(d_blink)
        assert len(r_blink['glitches_1f']) == 1 and r_blink['glitches_1f'][0]['index'] == 4, (
            f'missed full-screen 1f blink:\n{format_audit_report(r_blink)}'
        )
        assert len(r_blink['glitches_1f'][0]['tiles']) == 64

        # 8. Large inter-frame gap (>250 ms) 8-bit wrap must NOT flag fence inversion (including triple-buffered
        #    follow-up surfaces whose own same-sid dt exceeds 100 ms), while fast-sequence inversion (<100 ms) MUST flag.
        d_gap_wrap = root / 'gap_wrap'
        d_gap_wrap.mkdir()
        gap_wrap_meta = [
            (5000, 17, 180),
            (5015, 8, 182),
            (5030, 16, 184),
            (5320, 17, 68),   # +290 ms inter-frame (+320 ms same-sid), mod256 delta=-112 -> wrap, NOT inversion
            (5336, 8, 72),    # +16 ms inter-frame (+321 ms same-sid), mod256 delta=-110 -> wrap, NOT inversion
            (5347, 16, 78),   # +11 ms inter-frame (+317 ms same-sid), mod256 delta=-106 -> wrap, NOT inversion
            (6541, 17, 210),  # +1194 ms inter-frame (+1221 ms same-sid), mod256 delta=-114 -> wrap, NOT inversion
            (6557, 17, 209),  # +16 ms same-sid (<100 ms), mod256 delta=-1 -> REAL fence inversion, MUST flag
            (6582, 17, 207),  # +25 ms same-sid (<100 ms), mod256 delta=-2 -> REAL fence inversion, MUST flag
        ]
        write_seq(d_gap_wrap, [_synth_frame(w, h, i) for i in range(len(gap_wrap_meta))], gap_wrap_meta)
        r_gap_wrap = audit_frames_dir(d_gap_wrap)
        inv_summary = [(x['index'], x['sid'], x['delta'], x['dt_ms']) for x in r_gap_wrap['fence_inversions']]
        assert inv_summary == [(7, 17, -1, 16), (8, 17, -2, 25)], (
            f'unexpected gap-wrap fence inversions: {inv_summary}\n{format_audit_report(r_gap_wrap)}'
        )

    print('recording.py self-test: ALL 8 CASES PASSED (smooth 0 FP, 1f glitch, 2f glitch, mod256 fence+gap, RWREC003 ring, global fly-in 0 FP, fullscreen 1f blink, gap-wrap 0 FP + fast inversion)')
    return 0


def encode_mp4(data: bytes, width: int, height: int, times, offsets, out: str, max_hold=None, optional_video: bool = False):
    ffmpeg_bin = shutil.which('ffmpeg')
    if ffmpeg_bin is None:
        msg = 'recording.py: ffmpeg not found on PATH; skipping MP4 encoding'
        if optional_video:
            print(msg, file=sys.stderr)
            return False
        sys.exit(msg)
    size = width * height * 3
    times = list(times)
    first = times[0] if times else 0.0
    if first:
        print(f'recording.py: the frames kept begin at {first:.3f} s of the recording (rec_ring)')
        times = [t - first for t in times]
    real = times[-1]
    if max_hold is not None:
        squeezed = [0.0]
        for a, b in zip(times, times[1:]):
            squeezed.append(squeezed[-1] + min(b - a, max_hold))
        times = squeezed
    length = times[-1] + 1.0
    scale = f'scale={width * 2}:{height * 2}:flags=lanczos,pad=ceil(iw/2)*2:ceil(ih/2)*2'
    codec = ['-c:v', 'libx264', '-preset', 'slow', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart']
    ffmpeg = subprocess.Popen(
        [ffmpeg_bin, '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
         '-s', f'{width}x{height}', '-r', str(FPS), '-i', '-', '-vf', scale] + codec + [out],
        stdin=subprocess.PIPE,
    )
    current = 0
    for n in range(int(length * FPS)):
        while current + 1 < len(times) and times[current + 1] <= n / FPS:
            current += 1
        ffmpeg.stdin.write(data[offsets[current]:offsets[current] + size])
    ffmpeg.stdin.close()
    if ffmpeg.wait() != 0:
        sys.exit('recording.py: ffmpeg failed')
    gaps = sorted(b - a for a, b in zip(times, times[1:]))
    typical = gaps[len(gaps) // 2] if gaps else 0
    print(f'{out}: {len(times)} frames over {real:.1f} s ({len(times) / max(real, 0.001):.1f} a second on average'
          + (f', typically {1 / typical:.0f} a second while something moves' if typical else '') + f'), {width}x{height}'
          + (f'; the video is {times[-1]:.0f} s long' if times[-1] != real else ''))
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('recording', nargs='?', help='Raw RWREC002/RWREC003 recording file')
    parser.add_argument('out', nargs='?', help='Output MP4 path (optional with --no-video / --audit-dir)')
    parser.add_argument('--max-hold', type=float, default=None, help='Cap static frame hold duration (seconds)')
    parser.add_argument('--frames', default=None, help='Extract NNNNNNNNNN.ppm frames and tags.txt into FOLDER')
    parser.add_argument('--audit', action='store_true', help='Run automated fence/timing/glitch-frame audit')
    parser.add_argument('--audit-dir', default=None, help='Audit an already-extracted frames folder directly')
    parser.add_argument('--audit-out', default=None, help='Also save audit report text to FILE')
    parser.add_argument('--no-video', action='store_true', help='Skip MP4 encoding')
    parser.add_argument('--optional-video', action='store_true', help='Skip MP4 encoding with a warning if ffmpeg is absent')
    parser.add_argument('--self-test', '--selftest', dest='self_test', action='store_true',
                        help='Run synthetic PPM + RWREC003 glitch-detector self-test')
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if args.audit_dir:
        res = audit_frames_dir(args.audit_dir)
        report = format_audit_report(res)
        print(report)
        if args.audit_out:
            Path(args.audit_out).write_text(report + '\n', encoding='utf-8')
        return 1 if res['has_anomalies'] else 0

    if not args.recording:
        sys.exit(__doc__)
    if not args.no_video and not args.out and not args.frames and not args.audit:
        sys.exit(__doc__)

    with open(args.recording, 'rb') as f:
        data = f.read()
    try:
        width, height, began, times, offsets, tags = parse_recording(data)
    except ValueError as err:
        sys.exit(str(err))
    if not times:
        sys.exit('recording.py: no frames in the recording')

    frames_dir = args.frames
    tmp_dir = None
    try:
        if frames_dir is None and args.audit:
            tmp_dir = tempfile.TemporaryDirectory(prefix='recording_audit_')
            frames_dir = tmp_dir.name
        if frames_dir is not None:
            extract_frames(data, width, height, began, times, offsets, tags, frames_dir)
        if args.out and args.out != '-' and not args.no_video:
            encode_mp4(data, width, height, times, offsets, args.out,
                       max_hold=args.max_hold, optional_video=args.optional_video)
        if args.audit:
            res = audit_frames_dir(frames_dir)
            report = format_audit_report(res)
            print(report)
            if args.audit_out:
                Path(args.audit_out).write_text(report + '\n', encoding='utf-8')
            return 1 if res['has_anomalies'] else 0
    finally:
        if tmp_dir is not None:
            tmp_dir.cleanup()
    return 0


if __name__ == '__main__':
    sys.exit(main())
