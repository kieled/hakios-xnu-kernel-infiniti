#!/usr/bin/env python3
"""What a run's log says, part by part: which came up, which stopped and why, which were not asked for -- the first
thing to look at after a run on a phone, and what to send back when one did not work.

  tools/logcheck.py [LOG...]        the logs named; the newest of logs/ (./bench's) when none is
  tools/logcheck.py --all LOG       every line each part said, not only the one that decides
  tools/logcheck.py --against OLD NEW   what changed from one run to the other: each part whose state is not the same,
                                    the kernel's start, panic and return; status 1 when something that was ok is not

A part is a driver by the prefix of its lines ("adreno:", "bt-uart:" ...). Its state is the line that decides it:
  ok        a line that says it came up (its driver's own words for it, below)
  STOPPED   a line that says it did not, or gave up -- that line is shown
  disabled  "PART: disabled: ..." -- the board or the boot arguments did not ask for it, or could not
  said      lines of it, and none of those
and the kernel's own: whether it started, whether it panicked (the panic's line), whether it went back to the loader.
Status 1 when something stopped or the kernel panicked.
"""
import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# (part, its lines' prefix, what says it came up, what says it did not): each driver's own words (drivers/board/*.c)
PARTS = [
    ('Identity (loader)', 'identity', [r'from the payload \('], [r"the payload's is not one"]),
    ('GPU', 'adreno', [r'A PICTURE DRAWN BY THE GPU IS ON THE PANEL', r'the GPU runs'],
     [r'THE GPU IS NOT STARTED', r'startup stops', r'FAILED']),
    ('Bluetooth controller', 'bt-uart', [r"the controller is Darwin's from here on", r'identification complete', r'bt-uart: done'],
     [r'bring-up stopped', r'the firmware was not taken', r'refused', r'timed out']),
    ('Bluetooth for Darwin', 'bt', [r'connected by bluetoothd', r'the channel opened', r"is Darwin's: service"],
     [r'cannot be (made|registered)']),
    ('Bluetooth service', 'bt', [r'service "bluetooth" registered'], [r'no service "bluetooth"']),
    ('Storage (own driver)', 'ufs', [r'native check .*: \d+ spans, .* 0 NOT THE SAME, 0 failed reads', r'native: .*transfer list'],
     [r'DIFFERENT at byte', r': STOP', r'NOT AS IT WAS', r"this kernel's own read failed"]),
    ('Flashlight', 'torch', [r"THE LIGHT IS DARWIN'S"], [r'COULD NOT BE SWITCHED OFF', r'given up on', r'not lit:']),
    ('Vibration', 'haptic', [r'THE MOTOR PLAYS WHAT DARWIN PLAYS'], [r'STILL PLAYING']),
    ('Motion sensor', 'imu', [r'the orientation is followed from here on'], [r'NOTHING MORE IS DONE', r'COULD NOT BE POWERED DOWN']),
    ('Microphones', 'mic', [r"THE MICROPHONE IS DARWIN'S", r'LISTENING'], [r'NO READ HAS COME BACK']),
    ('Sound', 'sound', [r'WHAT DARWIN PLAYS GOES TO THE SPEAKERS', r'THE TONE PLAYS NOW'],
     [r'DID NOT START', r'HAS GIVEN NO PERIOD', r'HAS NOT GIVEN EVERY PERIOD', r'REFUSED', r'DID NOT TAKE']),
    ('Speaker amplifiers', 'speaker', [r'RUNS, unmuted', r'BOTH AMPLIFIERS ARE CONFIGURED'], [r'failed']),
    ('Audio DSP', 'adsp', [r'versions .* the channel'], [r'DOES NOT ACKNOWLEDGE', r'taken down', r'SAYS IT HAS GIVEN UP']),
    ('Wi-Fi DSP', 'wifi', [r'QRTR: the DSP is node'], [r'NOT A WORD FROM THE DSP', r'SAYS IT HAS GIVEN UP']),
    ('Wi-Fi driver', 'lx', [r'using the early radio pool'],
     [r'THE DRIVER IS NOT BUILT IN', r'THE HANDSHAKE DID NOT COME THROUGH', r"MICHAEL'S CHECK FAILED TWICE"]),
    ('Touch (Goodix)', 'goodix', [r'touch screen ready'], [r'failed', r'no (goodix|focaltech) touch screen']),
    ('Touch (FocalTech)', 'fts', [r'touchscreen ready'], [r'stopped after repeated', r'failed', r'touchscreen unavailable']),
    ('Touch (FocalTech on I2C)', 'ft5x06', [r'touch screen ready'], [r'stopped: the chip does not come back', r'touch screen unavailable']),
    ('Touch (FocalTech firmware)', 'focaltech', [], [r'failed', r'is not started']),
    ('Buttons', 'buttons', [r'believed from here on'],
     [r'giving up', r'of the arbiter only: no buttons', r'which has no keys this driver reads', r'has not been read for']),
    ('Camera', 'camera', [r'/dev/hakios-camera: the'], [r'REFUSED', r'not ready', r'nothing more is written in this run',
                                                     r'no frames in this run']),
    ('CPU frequency', 'cpufreq', [r'group \d+ .*MHz'], [r'failed', r'not in charge of its clock']),
    ('Memory bandwidth', 'ddr', [r'memory bandwidth vote \d+ on'], [r'no vote']),
    ('Temperature', 'thermal', [r'trip \d'], [r'does not hold', r'answered before (is|are) silent']),
    ('Brightness', 'backlight', [r'brightness'], [r'reports an error', r'switched off: no more']),
    ('Battery', 'battery', [r'%'], [r'(?<!\b0 )failed']),
]
PANIC = re.compile(r'panic\(cpu \d+ caller|^panic:|Kernel panic|Debugger called: <panic>')

OP15_DETECT = re.compile(r'\binfiniti\b|\b24B119\b')
INVALID_DRIVER_CACHE_RE = re.compile(r'Invalid driver cache')
WIFI_SCAN_OR_JOIN_RE = re.compile(
    r'peach:\s+(?:scan\s+done|join\s+(?:start|auth\+assoc|OK))|'
    r'Delivering\s+scan\s+cache\s+with\s+count\s+[1-9]\d*|'
    r'<WiFiScanObserverNetwork\b|'
    r'\b(?:wifi|lx|wlan):\s*(?:scan\s+done|join(?:ed|\s+OK|\s+start)|associated)\b'
)
VMCOMP_JETSAM_RE = re.compile(
    r'(?:exec:\s+(?P<proc>\S+?)\[\d+\][^\n]*)?\breason\s+namespace\s+1\s+code\s+0x[cC]\b'
)
VMCOMP_CRITICAL_PROCS = {'backboardd', 'SpringBoard'}
OP15_HARD_FAILS = [
    ('late setters NOT added', re.compile(r'late setters NOT added')),
    ('layouts of 24B119: not known', re.compile(r'layouts of 24B119:\s*not known')),
    ('err -3903', re.compile(r'err\s+-3903\b')),
    ('WRITEDROPPED', re.compile(r'WRITEDROPPED')),
    ('gx_lost', re.compile(r'gx_lost')),
    ('FEEDBACK_LOOP_ENABLE', re.compile(r'FEEDBACK_LOOP_ENABLE')),
    ('BoAlloc', re.compile(r'\bBoAlloc\b')),
    ('panic / kernel fault', re.compile(
        r'panic\(cpu \d+ caller|^panic:|Kernel panic|Debugger called: <panic>|kernel fault|'
        r'Kernel data abort|Kernel instruction abort|Synchronous Exception at EL1',
        re.IGNORECASE,
    )),
]


def is_op15_log(text):
    """True when the log identifies OnePlus 15 (infiniti) or Darwin 27.2 (24B119)."""
    return bool(OP15_DETECT.search(text))


def op15_gate(text, out=None):
    """OnePlus 15 / Darwin 27 regression gate. Returns True when any hard or conditional failure trips."""
    out = out or sys.stdout
    lines = text.split('\n')
    fails = []
    warns = []
    infos = []

    for label, pattern in OP15_HARD_FAILS:
        hits = [(n, l.strip()) for n, l in enumerate(lines, 1) if pattern.search(l)]
        if hits:
            first_n, first_line = hits[0]
            fails.append((label, f'{len(hits)}x (first line {first_n}): {first_line[:130]}'))

    # Conditional 0: Wi-Fi "Invalid driver cache"
    # Before the first Wi-Fi scan completes or any network join/association occurs, wifid can log a
    # benign empty-cache "Invalid driver cache[...]0, exiting...." (warn only). Once a scan has
    # completed or association/join has started, any "Invalid driver cache" is a real driver regression (hard-FAIL).
    wifi_ready_line = None
    pre_scan_invalid = []
    post_scan_invalid = []
    for n, l in enumerate(lines, 1):
        if wifi_ready_line is None and WIFI_SCAN_OR_JOIN_RE.search(l):
            wifi_ready_line = n
        if INVALID_DRIVER_CACHE_RE.search(l):
            if wifi_ready_line is None:
                pre_scan_invalid.append((n, l.strip()))
            else:
                post_scan_invalid.append((n, l.strip()))
    if post_scan_invalid:
        first_n, first_line = post_scan_invalid[0]
        fails.append((
            'Invalid driver cache',
            f'{len(post_scan_invalid)}x after Wi-Fi scan/join at line {wifi_ready_line} '
            f'(first line {first_n}): {first_line[:130]}',
        ))
    if pre_scan_invalid:
        first_n, first_line = pre_scan_invalid[0]
        warns.append((
            'pre-scan Invalid driver cache',
            f'{len(pre_scan_invalid)}x before first Wi-Fi scan/join (first line {first_n}): {first_line[:130]}',
        ))

    # Conditional 1: IFPC 0 ms when gpu_ifpc=1 is in cmdline and run >= 30 s
    has_gpu_ifpc = bool(re.search(r'(?:cmdline:|boot-args\s*=)[^\n]*\bgpu_ifpc=1\b', text))
    fb_ms = sum(int(m.group(1)) for m in re.finditer(r'MiniIOMobileFramebuffer:\s+\d+\s+frames\s+in\s+(\d+)\s+ms', text))
    gpu_ms = sum(int(m.group(1)) for m in re.finditer(r'HakiosGPU:\s+\d+\s+submissions\s+in\s+(\d+)\s+ms', text))
    tele_s = max((int(m.group(1)) for m in re.finditer(r'm2v-tele\s+(\d+):', text)), default=0)
    ifpc_samples = [(n, int(m.group(1)), l.strip())
                    for n, l in enumerate(lines, 1)
                    if (m := re.search(r'\(IFPC\s+(\d+)\s+ms\)', l))]
    run_secs = max(fb_ms / 1000.0, gpu_ms / 1000.0, float(tele_s), 60.0 if ifpc_samples else 0.0)
    if has_gpu_ifpc and run_secs >= 30.0:
        if ifpc_samples and all(ms == 0 for _, ms, _ in ifpc_samples):
            first_n, _, first_line = ifpc_samples[0]
            fails.append((
                'IFPC 0 ms (gpu_ifpc=1)',
                f'all {len(ifpc_samples)} sample(s) 0 ms over ~{run_secs:.0f}s run (line {first_n}): {first_line[:110]}',
            ))

    # Conditional 2: Real display/GPU sync checks (replaces false-FAIL 0 display-copy waits):
    #   a) FAIL if "swaps came before the GPU work of their surface" > 0 OR "shown without it" > 0
    #   b) FAIL if total submits > 500 AND no "its last GPU submission [1-9]" line proves surface->drawn stamping
    swaps_before_hits = []
    shown_without_hits = []
    has_nonzero_surface_drawn = False
    total_submits = 0
    first_gpu_line = None
    for n, l in enumerate(lines, 1):
        m_sub = re.search(r'HakiosGPU:\s+(\d+)\s+submissions\s+in\s+\d+\s+ms', l)
        if m_sub:
            total_submits += int(m_sub.group(1))
            if first_gpu_line is None:
                first_gpu_line = n
        m_before = re.search(r'(\d+)\s+swaps\s+came\s+before\s+the\s+GPU\s+work\s+of\s+their\s+surface', l)
        if m_before and int(m_before.group(1)) > 0:
            swaps_before_hits.append((n, int(m_before.group(1)), l.strip()))
        m_without = re.search(r'(\d+)\s+(?:of\s+them\s+)?shown\s+without\s+it\b', l)
        if m_without and int(m_without.group(1)) > 0:
            shown_without_hits.append((n, int(m_without.group(1)), l.strip()))
        if not has_nonzero_surface_drawn and re.search(r'its\s+last\s+GPU\s+submission\s+[1-9]\d*', l):
            has_nonzero_surface_drawn = True

    if swaps_before_hits:
        total_before = sum(c for _, c, _ in swaps_before_hits)
        first_n, _, first_line = swaps_before_hits[0]
        fails.append((
            'swaps before GPU work',
            f'{total_before} swap(s) across {len(swaps_before_hits)} line(s) (first line {first_n}): {first_line[:120]}',
        ))
    if shown_without_hits:
        total_without = sum(c for _, c, _ in shown_without_hits)
        first_n, _, first_line = shown_without_hits[0]
        fails.append((
            'shown without GPU work',
            f'{total_without} swap(s) across {len(shown_without_hits)} line(s) (first line {first_n}): {first_line[:120]}',
        ))
    if total_submits > 500 and not has_nonzero_surface_drawn:
        fails.append((
            'no surface->drawn GPU submission',
            f'no "its last GPU submission [1-9]" line across {total_submits} total submits (>500, first line {first_gpu_line})',
        ))

    # Conditional 3: vm-compressor-space-shortage jetsam kills (reason namespace 1 code 0xc)
    #   - Any backboardd/SpringBoard kill with code 0xc, OR > 5 total code-0xc kills -> FAIL
    #   - 1..5 non-critical code-0xc kills -> WARN
    #   - 0 code-0xc kills -> clean pass (silent)
    vmcomp_kills = []
    vmcomp_critical = []
    for n, l in enumerate(lines, 1):
        m = VMCOMP_JETSAM_RE.search(l)
        if m:
            proc = m.group('proc') or ''
            entry = (n, proc, l.strip())
            vmcomp_kills.append(entry)
            if proc in VMCOMP_CRITICAL_PROCS:
                vmcomp_critical.append(entry)
    if vmcomp_critical or len(vmcomp_kills) > 5:
        first_n, _, first_line = vmcomp_critical[0] if vmcomp_critical else vmcomp_kills[0]
        crit_note = ''
        if vmcomp_critical:
            crit_counts = {}
            for _, p, _ in vmcomp_critical:
                crit_counts[p] = crit_counts.get(p, 0) + 1
            crit_summary = ', '.join(f'{p}={c}' for p, c in sorted(crit_counts.items()))
            crit_note = f' (critical: {crit_summary})'
        fails.append((
            'vm-compressor-space-shortage (0xc)',
            f'{len(vmcomp_kills)} kill(s){crit_note} (first line {first_n}): {first_line[:130]}',
        ))
    elif vmcomp_kills:
        first_n, _, first_line = vmcomp_kills[0]
        warns.append((
            'vm-compressor-space-shortage (0xc)',
            f'{len(vmcomp_kills)} non-critical kill(s) (first line {first_n}): {first_line[:130]}',
        ))

    # Warning 1: seed-none cold shader cache
    seed_hits = [n for n, l in enumerate(lines, 1) if re.search(r'\bseed-none\b', l)]
    if seed_hits:
        warns.append(('seed-none shader cache', f'cold shader cache (seed-none) in {len(seed_hits)} line(s), first line {seed_hits[0]}'))

    # Warning 2 / Info: backboardd GMEM (< 10% warns; >= 10% reported as informational)
    bb_gmem = []
    for n, l in enumerate(lines, 1):
        if 'HakiosMetal[backboardd' in l:
            m = re.search(r'\bgmem\s+(\d+(?:\.\d+)?)%', l, re.IGNORECASE)
            if m:
                bb_gmem.append((n, float(m.group(1))))
    if bb_gmem:
        vals = [v for _, v in bb_gmem]
        detail = f'{min(vals):.1f}%..{max(vals):.1f}% (latest {vals[-1]:.1f}%, {len(vals)} samples, first line {bb_gmem[0][0]})'
        if min(vals) < 10.0:
            warns.append(('backboardd GMEM < 10%', detail))
        else:
            infos.append(('backboardd GMEM', detail))

    print('op15/darwin27 regression gate:', file=out)
    width = max((len(k) for k, _ in fails + warns + infos), default=0)
    if not fails and not warns:
        print('  OK        all OP15/Darwin 27 checks passed', file=out)
    for label, detail in fails:
        print(f'  FAIL      {label:{width}}  {detail}', file=out)
    for label, detail in warns:
        print(f'  WARN      {label:{width}}  {detail}', file=out)
    for label, detail in infos:
        print(f'  INFO      {label:{width}}  {detail}', file=out)
    return bool(fails)


def states(text):
    """{part: (state, the line that decides it, all its lines)} of a log, and the kernel's (started, panic, back)."""
    lines = text.split('\n')
    kernel = (any('Darwin Kernel Version' in l for l in lines),
              next(((n, l) for n, l in enumerate(lines, 1) if PANIC.search(l)), None),
              any(re.search(r'kernel returned: log at', l) for l in lines))
    parts = {}
    for name, prefix, good, stop in PARTS:
        own = [l.strip() for l in lines if re.match(rf'\s*(\[[^\]]*\]\s*)?{re.escape(prefix)}: ', l)]
        if not own:
            continue
        if prefix == 'bt' and not any(re.search(p, l) for l in own for p in good + stop):
            continue                    # (a line of bt: that is the other row's)
        state, why = 'said', own[-1]
        disabled = next((l for l in own if re.search(rf'{re.escape(prefix)}: disabled', l)), None)
        stopped = next((l for l in own for p in stop if re.search(p, l)), None)
        # (the first of a part's words that is there: they are in the order of how far each says it got)
        came_up = next((l for p in good for l in own if re.search(p, l)), None)
        if stopped:
            state, why = 'STOPPED', stopped
        elif came_up:
            state, why = 'ok', came_up
        elif disabled:
            state, why = 'disabled', disabled
        parts[name] = (state, why, own)
    return kernel, parts


def against(old_text, new_text, out=None):
    """What changed from the run of OLD_TEXT to that of NEW_TEXT; true when something that was ok is not."""
    out = out or sys.stdout
    (old_kernel, old), (new_kernel, new) = states(old_text), states(new_text)
    worse = False
    for what, a, b in (('started', old_kernel[0], new_kernel[0]), ('panicked', old_kernel[1] is not None, new_kernel[1] is not None),
                       ('came back to the loader', old_kernel[2], new_kernel[2])):
        if a != b:
            print(f'kernel {what}: {"yes" if a else "no"} -> {"yes" if b else "no"}', file=out)
            worse |= (what == 'panicked') == b
    changed = 0
    for name in [n for n, _, _, _ in PARTS]:
        a, b = old.get(name, ('(nothing)', '', [])), new.get(name, ('(nothing)', '', []))
        if a[0] != b[0]:
            changed += 1
            print(f'  {name}: {a[0]} -> {b[0]}' + (f'   {b[1][:140]}' if b[1] else ''), file=out)
            worse |= a[0] == 'ok' and b[0] != 'ok'
    if not changed:
        print('  every part as it was', file=out)
    return worse


def check(text, everything=False, out=None, op15=None):
    out = out or sys.stdout
    (started, panic, back), parts = states(text)
    print(f'kernel: {"started" if started else "NOT STARTED (no Darwin Kernel Version line)"}' +
          (f'; PANIC at line {panic[0]}: {panic[1].strip()}' if panic else '; no panic') +
          ('; back in the loader' if back else ''), file=out)
    width = max((len(name) for name in parts), default=0)
    for name, (state, why, own) in parts.items():
        print(f'  {name:{width}}  {state:8}  {why[:150]}', file=out)
        if everything:
            for line in own:
                print(f'  {"":{width}}            {line[:150]}', file=out)
    if not parts:
        print('  (no line of any part: the run stopped before the drivers, or the log is not a run\'s)', file=out)
    bad = panic is not None or not started or any(state == 'STOPPED' for state, _, _ in parts.values())
    run_op15 = is_op15_log(text) if op15 is None else bool(op15)
    if run_op15:
        bad |= op15_gate(text, out=out)
    return bad


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('logs', nargs='*', metavar='LOG')
    parser.add_argument('--all', action='store_true', help='every line of each part')
    parser.add_argument('--against', metavar='OLD', help='what changed from the run of OLD to that of the LOG named')
    parser.add_argument('--op15', action='store_true', help='always run OnePlus 15 / Darwin 27 regression gate')
    options = parser.parse_args(arguments)
    if options.against:
        if len(options.logs) != 1:
            parser.error('--against OLD NEW: one log to compare with OLD')
        print(f'{options.against} -> {options.logs[0]}:')
        return 1 if against(Path(options.against).read_text(errors='replace'), Path(options.logs[0]).read_text(errors='replace')) else 0
    logs = [Path(p) for p in options.logs]
    if not logs:
        # the files that exist (a dangling logs/last.log from a fetch that failed must not crash the stat below), newest last
        found = sorted((p for p in (ROOT / 'logs').glob('*.log') if p.is_file()), key=lambda p: p.stat().st_mtime)
        if not found:
            parser.error('no log named, and none in logs/ (./bench run leaves them there)')
        logs = found[-1:]
    bad = False
    for log in logs:
        print(f'{log}:')
        try:
            text = log.read_text(errors='replace')
        except OSError as error:
            print(f'  (not read: {error})')
            bad = True
            continue
        bad |= check(text, options.all, op15=True if options.op15 else None)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
