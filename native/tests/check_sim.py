#!/usr/bin/env python3
"""The radio's scan and watch through kp_sim (a recording played back as a tunable adapter, real time): HDZero on
kepyur-hd's recordings (KEPYUR_HDZ_SPIKE, default ../kepyur-hd/spike), analog on rec/ (KEPYUR_REC), both systems'
scans on each. A part whose recording is not there is skipped; exit 77 (ctest: skipped) when none ran.
usage: check_sim.py KP_SIM [hdzero|analog|scan|watch|rest|weak|modes]"""
import glob, json, os, select, subprocess, sys, tempfile, time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
REC = os.path.join(os.environ.get('KEPYUR_HDZ_SPIKE') or os.path.join(ROOT, '..', 'kepyur-hd', 'spike'), 'rec')
AREC = os.environ.get('KEPYUR_REC') or os.path.join(ROOT, 'rec')
FRAME = 960 * 720 * 4
LINES = []  # every status line of the last run
ERR = []  # every stderr line of the last run
WRITTEN = {}  # the last run's pictures written, by size ('960x720': n)
ALIVE = True


def run(sim, rec, args, seconds, **more_env):
    env = dict(os.environ, KP_SIM_FILE=os.path.join(REC, rec), KP_SIM_CENTRE='5660e6')
    env.update(more_env)
    p = subprocess.Popen([sim] + args, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    out = bytearray()
    t_first = t_last = None  # when the first and the last whole frame had arrived (start-up time does not count)
    t_end = time.time() + seconds
    fd = p.stdout.fileno()
    while time.time() < t_end:  # drain the pipe as fast as it fills (960 x 720 x 4 x 60 = 166 MB/s)
        chunk = os.read(fd, 1 << 24) if select.select([fd], [], [], 0.05)[0] else b''
        if chunk:
            out += chunk
            if len(out) >= FRAME:
                t_last = time.time()
                if t_first is None:
                    t_first = t_last
    global ALIVE
    ALIVE = p.poll() is None  # still running: it did not crash
    p.terminate()
    rest, err = p.communicate(timeout=10)
    out += rest or b''
    ERR[:] = err.decode(errors='replace').splitlines()
    lines = [l for l in ERR if l.startswith('{')]
    WRITTEN.clear()  # --frames: "pictures WxH N", said at the end
    WRITTEN.update((l.split()[1], int(l.split()[2])) for l in ERR if l.startswith('pictures '))
    LINES[:] = [json.loads(l) for l in lines]
    if not lines:
        sys.exit('FAIL %s %s: no status line\n%s' % (rec, args, err.decode(errors='replace')[-2000:]))
    rate = (len(out) // FRAME - 1) / (t_last - t_first) if t_first and t_last > t_first else 0
    return json.loads(lines[-1]), bytes(out), rate


def pictures(out):
    """The frames of a --frames run, every 4th pixel of every 4th line (to compare pictures across runs)."""
    import numpy as np
    n = len(out) // FRAME
    return np.frombuffer(out[:n * FRAME], np.uint8).reshape(n, 720, 960, 4)[:, ::4, ::4, :3]


def check(cond, what, st):
    if not cond:
        sys.exit('FAIL %s\n%s' % (what, json.dumps(st, indent=1)))
    print('ok  ', what)


def run_analog(sim, args, seconds, **more_env):
    st, out, _ = run(sim, '', args, seconds, **more_env)
    return st, out


def analog_env():
    name = 'ab-still'  # 40 MS/s at 5770 MHz, a camera on R4, both antennas
    meta = json.load(open(os.path.join(AREC, name + '.json')))
    return name, dict(KP_SIM_FILE=os.path.join(AREC, name + '.cs16'), KP_SIM_CENTRE='%d' % meta['centre_hz'])


def analog_scan(sim):
    name, env = analog_env()
    # the looping scan (survey): pass after pass over the main band, nothing watched
    with tempfile.TemporaryDirectory() as shots:
        st, _ = run_analog(sim, ['--survey', '--snapshots', os.path.join(shots, 'shot')], 10, **env)
        pics = [open(p, 'rb').read() for p in sorted(glob.glob(os.path.join(shots, 'shot-R4-*.ppm')), key=os.path.getmtime)]
    check(st['mode'] == 'scan' and st.get('passes', 0) >= 2 and [q['name'] for q in st['pilots']] == ['R4'],
          '%s survey: still scanning after %d passes, R4 listed' % (name, st.get('passes', 0)), st)
    passes = [s.get('passes', 0) for s in LINES]
    first = next((i for i, s in enumerate(LINES) if s['pilots']), len(LINES))
    check(passes == sorted(passes) and all('R4' in [q['name'] for q in s['pilots']] for s in LINES[first:]),
          'survey: passes never go down (%s), R4 listed from line %d on' % (passes, first), st)
    def band_peak(what):
        sp = json.loads(next((l for l in ERR if l.startswith('spectrum ')), 'spectrum {}')[9:])
        near = [d for i, d in enumerate(sp.get('db', [])) if d is not None and abs(sp['first_mhz'] + i * sp['bin_mhz'] - 5769) <= 4]
        check(near and max(near) >= 10, '%s: the band picture peaks at %.1f dB by R4' % (what, max(near or [0])), sp)
    band_peak('survey')
    ids = sorted({q.get('pic', 0) for s in LINES for q in s['pilots']})
    check(len(ids) >= 2 and ids[0] > 0, 'survey: R4 has a picture, a new one from pass to pass (%s)' % ids, st)
    rows = {q.get('id', 0) for s in LINES for q in s['pilots']}
    check(len(rows) == 1 and min(rows) > 0, 'survey: R4 is the same pilot in every pass (%s)' % rows, st)
    px = pics[-1][len(b'P6\n240 180\n255\n'):] if pics else b''
    check(len(px) == 240 * 180 * 3 and max(px) - min(px) > 100, 'and it is a picture (%d of them)' % len(pics), st)
    # the web's multi-window mode (Radio::set_narrow): every stream at 10 MS/s, the scan through the standard
    # channels' 10 MHz placements (more steps than the 40 MS/s pass's 15)
    st, _ = run_analog(sim, ['--survey', '--narrow'], 14, **env)
    steps = {s.get('scan_steps') for s in LINES if s.get('mode') == 'scan'}
    check(steps and min(steps) > 15, 'narrow survey: more steps than the 40 MS/s pass (%s)' % steps, st)
    check(any(abs(q['mhz'] - 5769) < 3 and q['name'] == 'R4' for q in st.get('pilots', [])),
          'narrow survey: R4 listed (as R4, not B3, which shares its step)', st)
    band_peak('narrow survey')


def hdzero(sim):
    st, _, _ = run(sim, 'r1-g12.cs16', ['--scan', 'hdz'], 12)
    check([(c['kind'], c['name']) for c in st['pilots']] == [('hdzero', 'R1')], 'r1-g12 HDZero scan lists R1 only', st)
    check(st['mode'] == 'watch' and st['watch_hz'] == 5658e6 and st['watch_kind'] == 'hdzero', 'and watches it', st)
    check(st.get('hdz_auto') is True and st.get('hdz_format') == '720p60' and st['link']['format_code'] == 0x99,
          'VTX code 0x99: 720p60', st)
    check(st.get('hdz_decoded') is True and st.get('hdz_band') == 27 and st.get('aspect') == '4:3',
          'a mode the decoder takes, the wide band, shown at 4:3 (the status packet\'s byte): %s %s %s'
          % (st.get('hdz_decoded'), st.get('hdz_band'), st.get('aspect')), st)
    v = st['video']
    check(v['locked'] and v['fps'] >= 50, 'locked, %.0f fps' % v['fps'], st)
    check(st.get('fe_dropped') == 0 and st.get('eq_dropped') == 0 and st['decode_dropped'] == 0 and st['dropped'] == 0,
          'nothing dropped (front end %s, equalizer %s, decode %d, usb %d)'
          % (st.get('fe_dropped'), st.get('eq_dropped'), st['decode_dropped'], st['dropped']), st)

    # what the UI reads without knowing the system, and the latency behind it
    w, lat = st['watch'], st['latency']
    check(w['kind'] == 'hdzero' and w['name'] == 'R1' and w['locked'] and w['fps'] >= 50 and 1 <= w['bars'] <= 4
          and w['usb'] == 'ok' and w['dropped'] == 0 and 0 < w['load'] < 1 and w.get('picture') == 'ok',
          'watch block: %s' % json.dumps(w), st)
    stages = sum(v for k, v in lat.items() if k != 'total')
    # frame: half the 409 symbols a frame's picture takes (the 17 before them are its header) and the equalizer's 15
    check(abs(lat['frame'] - 8.6) < 0.05 and abs(stages - lat['total']) < 0.01 and abs(w['latency_ms'] - lat['total']) < 0.01
          and lat['frame'] < lat['total'] < 60 and all(v >= 0 for v in lat.values()),
          'latency %.1f ms = %s' % (lat['total'], ' + '.join('%s %.1f' % kv for kv in lat.items() if kv[0] != 'total')), st)
    check(len(st.get('ant_snr_db', [])) == 1 and 5 < st['ant_snr_db'][0] < 60, 'one antenna: signal %s dB' % st.get('ant_snr_db'), st)

    # (HDZero's 20 steps take 3.6 s here: the simulated adapter retunes slower than a real one)
    st, _, _ = run(sim, 'r1-g12.cs16', ['--scan', 'both', '--stop-after', '4.5'], 9)
    check(st['mode'] == 'watch' and st['watch_kind'] == 'hdzero' and st['watch_hz'] == 5658e6 and 'scan_step' not in st,
          'scan stopped after 4.5 s (HDZero steps done): watches R1', st)
    st, _, _ = run(sim, 'off-r1.cs16', ['--scan', 'hdz', '--stop-after', '0.2'], 4)
    check(st['mode'] == 'idle' and not st['pilots'], 'scan stopped with nothing found: idle', st)
    st, _, _ = run(sim, 'off-r1.cs16', ['--scan', 'hdz'], 6)
    check(st['pilots'] == [] and st['mode'] == 'idle', 'off-r1 (VTX off) scan: nothing listed, idle', st)

    # both systems on an HDZero carrier: listed once, as HDZero (the analog sweep must not list it too)
    st, _, _ = run(sim, 'r1-g12.cs16', ['--scan', 'both'], 14)
    check([(c['kind'], c['name']) for c in st['pilots']] == [('hdzero', 'R1')] and st['watch_kind'] == 'hdzero'
          and st['video']['locked'], 'r1-g12 scan for both: R1 once, as HDZero, watched and locked', st)
    st, _, _ = run(sim, 'r1-g12.cs16', ['--scan', 'analog'], 10)
    check(st['pilots'] == [] and st['mode'] == 'idle', 'r1-g12 analog scan: an HDZero carrier is not analog video', st)

    # a frequency with nothing on it, as either system: tuned and watched all the same
    for kind in ('hdz', 'analog'):
        st, _, _ = run(sim, 'r1-g12.cs16', ['--watch', '5800', '--kind', kind], 5)
        w = st.get('watch', {})
        check(st['mode'] == 'watch' and st['watch_hz'] == 5800e6 and not w.get('locked') and w.get('bars') == 0
              and w.get('kind') == ('hdzero' if kind == 'hdz' else 'analog') and st['rx_state'] == 'streaming'
              and st['restarts'] == 0, 'watch 5800 MHz (nothing there) as %s: watching, not locked' % kind, st)

    st, out, rate = run(sim, 'r1-g12.cs16', ['--watch', '5658', '--kind', 'hdz', '--frames'], 6)
    check(len(out) % FRAME == 0 and len(out) // FRAME >= 100 and rate >= 50
          and 0 <= st['video']['frame_age_ms'] < 100,
          'watch R1: %d whole frames, %.1f a second once they come, last one %s ms ago'
          % (len(out) // FRAME, rate, st['video'].get('frame_age_ms')), st)

    # the same in strips (Radio::set_strips; kp_live puts each picture together from the lines every strip says are
    # new, as a screen that draws only those): the same pictures at the same rate, counted once each, and the
    # picture's age when it goes out a strip's, not a frame's
    whole = pictures(out)
    # (10 rows a strip, the phone's: 1.5 ms; 18, the Quest's, which the decode thread's helper shares in: 2.2)
    for extra, age in ([], 1.5), (['18'], 2.2):
        what = 'in strips%s' % (' of %s rows' % extra[0] if extra else '')
        st, out, rate = run(sim, 'r1-g12.cs16', ['--watch', '5658', '--kind', 'hdz', '--frames', '--strips'] + extra, 6)
        v, lat = st['video'], st['latency']
        check(len(out) % FRAME == 0 and len(out) // FRAME >= 100 and rate >= 50 and 50 <= v['fps'] <= 65
              and st['decode_dropped'] == 0, '%s: %d pictures, %.1f a second, fps %.0f, decode dropped %d'
              % (what, len(out) // FRAME, rate, v['fps'], st['decode_dropped']), st)
        check(abs(lat['frame'] - age) < 0.05 and abs(sum(x for k, x in lat.items() if k != 'total') - lat['total']) < 0.01,
              '%s: a line is %.1f ms old when it goes out (whole frames: 8.6), latency %.1f ms' % (what, lat['frame'], lat['total']), st)
        # each picture against the whole-frame run's most like it, picture row by picture row (8 lines; 2 of them
        # sampled): a row left out of a strip is another frame's, 1-3 % the same. (Not byte for byte: on a busy PC
        # the same frame comes out with a few blocks different from run to run, whole frames too; rows stay over 97 %)
        got = pictures(out)[20:120:10]
        rows = [(whole[(whole == g).reshape(len(whole), -1).mean(1).argmax()] == g).reshape(90, -1).mean(1).min() for g in got]
        check(len(got) == 10 and min(rows) > 0.9, '%s: 10 of the pictures, each put together from its strips, are '
              'pictures of the whole-frame run in every picture row (the worst row %.3f the same)' % (what, min(rows)), st)

    # the stream jams 3 s in (as on a Quest 3S): the radio reopens the adapter at the first failed restart
    st, out, _ = run(sim, 'r1-g12.cs16', ['--watch', '5658', '--kind', 'hdz', '--frames'], 10, KP_SIM_JAM_S='3')
    v = st['video']
    check(st['reopens'] == 1 and st['rx_state'] == 'streaming' and v['locked'] and v['fps'] >= 50 and 0 <= v['frame_age_ms'] < 100,
          'jam at 3 s: 1 reopen (%s), streaming and locked again, %.0f fps, %d frames'
          % (st['reopens'], v['fps'], len(out) // FRAME), st)

    # a bad spell: the five opens after the jam jam at once too. The radio must not stop (it once did after three
    # reopens without a bank, and only a replug brought the picture back) but go on, slower, until a stream holds
    st, out, _ = run(sim, 'r1-g12.cs16', ['--watch', '5658', '--kind', 'hdz', '--frames'], 34, KP_SIM_JAM_S='2', KP_SIM_JAM_OPENS='5')
    v = st['video']
    check(st['reopens'] == 6 and st['rx_state'] == 'streaming' and v['locked'] and v['fps'] >= 50,
          'jam at 2 s, then 5 opens that jam: 6 reopens (%s), streaming and locked again, %.0f fps'
          % (st['reopens'], v['fps']), st)

    # the data link through the radio's threads: a VTX on a drone (weak: the picture is broken), Betaflight's OSD
    st, _, _ = run(sim, 'osd-kepyur-g33-4s.cs16', ['--watch', '5658', '--kind', 'hdz'], 8)
    k = st['link']
    check(k['fc'] == 'BTFL' and (k['cols'], k['rows']) == (50, 18) and k['packets'] >= 500,
          'drone recording: FC %s, OSD %d x %d, %d packets (%d bad)' % (k['fc'], k['cols'], k['rows'], k['packets'], k['bad']), st)

    # two antennas: the simulator plays REC-b.cs16 beside REC.cs16 as the adapter's second path
    two = 'ab-r2-bench-g30'  # R2, still, 3 m with things in between: antenna A alone decodes nothing
    if all(os.path.exists(os.path.join(REC, two + e)) for e in ('.cs16', '-b.cs16')):
        with tempfile.TemporaryDirectory() as tmp:
            pre = os.path.join(tmp, 'rec')
            # (kp_live stops when a recording is done: the take and the 8 s watch are two runs)
            run(sim, two + '.cs16', ['--watch', '5695', '--kind', 'hdz', '--antennas', '2', '--record', '1', pre], 4, KP_SIM_CENTRE='5695e6')
            size = [os.path.getsize(pre + e) if os.path.exists(pre + e) else -1 for e in ('.cs16', '-b.cs16')]
            meta = json.load(open(pre + '.json')) if os.path.exists(pre + '.json') else {}
        st, _, _ = run(sim, two + '.cs16', ['--watch', '5695', '--kind', 'hdz', '--antennas', '2'], 8, KP_SIM_CENTRE='5695e6')
        v = st['video']
        # (the 3 s the simulator loops has a seam, and the start is not counted out: 60 a second would be 480)
        check(st.get('antennas') == 2 and v['frames'] >= 360 and st.get('fe_dropped') == 0 and st['dropped'] == 0,
              'two antennas on R2: %d frames in 8 s, evm %.1f dB, front end dropped %s, usb %d'
              % (v['frames'], v['evm_db'], st.get('fe_dropped'), st['dropped']), st)
        check(len(st.get('ant_snr_db', [])) == 2 and all(5 < v < 60 for v in st['ant_snr_db']),
              'two antennas: signal %s dB' % st.get('ant_snr_db'), st)
        check(size[0] == size[1] == 4 * meta.get('samples', 0) > 0 and meta.get('antennas') == 2,
              'recorded both antennas: %s bytes, json %s' % (size, meta), st)
        # Diversity "Best": antenna B alone decodes this take, A nothing: B is taken and its resampler thread idles
        st, _, _ = run(sim, two + '.cs16', ['--watch', '5695', '--kind', 'hdz', '--antennas', 'best'], 8, KP_SIM_CENTRE='5695e6')
        v = st['video']
        check(st.get('antennas') == 2 and st.get('ant_active') == 1 and v['frames'] >= 300 and st.get('fe_dropped') == 0,
              'best on R2: %d frames in 8 s, receiving %s' % (v['frames'], st.get('ant_active')), st)
        check(len(st.get('ant_snr_db', [])) == 2 and st['ant_snr_db'][1] > st['ant_snr_db'][0] and st.get('resample_b') == 0,
              'best: signal %s dB, B the stronger, B\'s resampler idle' % st.get('ant_snr_db'), st)
        st, _, _ = run(sim, two + '.cs16', ['--watch', '5695', '--kind', 'hdz', '--antennas', '1'], 8, KP_SIM_CENTRE='5695e6')
        # (antenna A alone: since fpvDROID d3dee77 the adapter's offset, which sat in R2's empty centre, is taken out
        # with one antenna too, and A alone decodes this take; it got under 60 frames before)
        check(st.get('antennas') == 1 and st['video']['frames'] >= 300,
              'the same with one antenna: %d frames' % st['video']['frames'], st)
        check(len(st.get('ant_snr_db', [])) == 1, 'one antenna: signal %s dB' % st.get('ant_snr_db'), st)
    else:
        print('skip two antennas: no', two)
    # an adapter (here: a recording) with one path, asked for two: one antenna, as ever
    st, _, _ = run(sim, 'r1-g12.cs16', ['--watch', '5658', '--kind', 'hdz', '--antennas', '2'], 6)
    v = st['video']
    check(st.get('antennas') == 1 and v['locked'] and v['fps'] >= 50,
          'two antennas asked of an adapter with one path: antennas %s, locked, %.0f fps' % (st.get('antennas'), v['fps']), st)
    st, _, _ = run(sim, 'r1-g12.cs16', ['--watch', '5658', '--kind', 'hdz', '--antennas', 'best'], 6)
    check(st.get('antennas') == 1 and 'ant_active' not in st and st['video']['locked'],
          'best asked of an adapter with one path: one antenna, locked', st)


def analog(sim):
    name = 'ab-still'  # 40 MS/s at 5770 MHz, a camera on R4, both antennas
    meta = json.load(open(os.path.join(AREC, name + '.json')))
    env = dict(KP_SIM_FILE=os.path.join(AREC, name + '.cs16'), KP_SIM_CENTRE='%d' % meta['centre_hz'])
    st, _, _ = run(sim, '', ['--scan', 'analog'], 12, **env)
    p = st['pilots']
    check(len(p) == 1 and p[0]['kind'] == 'analog' and p[0]['name'] == 'R4' and p[0]['std'] in ('NTSC', 'PAL'),
          '%s analog scan lists R4 only (%s)' % (name, p and p[0]['std']), st)
    w, v = st.get('watch', {}), st['video']
    check(st['mode'] == 'watch' and st['watch_kind'] == 'analog' and v['locked'] and v['fps'] >= 45
          and w.get('kind') == 'analog' and w.get('locked') and 1 <= w.get('bars', 0) <= 4 and w.get('latency_ms', 0) > 5
          and w.get('picture') == 'ok',
          'and watches it: locked, %.0f fps, watch block %s' % (v['fps'], json.dumps(w)), st)
    st, _, _ = run(sim, '', ['--scan', 'hdz'], 6, **env)
    check(st['pilots'] == [] and st['mode'] == 'idle', '%s HDZero scan: an analog carrier is not HDZero' % name, st)
    st, out, _ = run(sim, '', ['--scan', 'both', '--frames'], 14, **env)
    p = st['pilots']
    check(len(p) == 1 and p[0]['kind'] == 'analog' and st['watch_kind'] == 'analog' and st['video']['locked']
          and len(out) > 100 * 720 * 480 * 4, '%s scan for both: R4 once, as analog, watched, %d MB of frames'
          % (name, len(out) >> 20), st)
    # an idle stream follows too: opened at 40 MS/s, idle, then narrow (a second window opens) -> 10 MS/s
    st, _ = run_analog(sim, ['--idle', '--narrow-at', '2'], 5, **env)
    fs = [s['fs'] for s in LINES]
    check(st['mode'] == 'idle' and fs[0] == 40e6 and fs[-1] == 10e6, 'narrow on an idle stream: %s MS/s' % [f / 1e6 for f in fs], st)
    st, _ = run_analog(sim, ['--watch', '5769', '--narrow', '--rate', '40'], 8, **env)
    check(st['watch']['locked'] and abs(st.get('watch_msps', 0) - 10) < 0.1,
          'narrow watch: locked at 10 MS/s despite --rate 40', st)
    # a watch already running follows by itself: the app sends only narrow (a pick whose status it has not seen)
    st, _ = run_analog(sim, ['--watch', '5769', '--rate', '40', '--narrow-at', '3'], 9, **env)
    fs = [s['fs'] for s in LINES]
    check(st['watch']['locked'] and fs[0] == 40e6 and fs[-1] == 10e6, 'narrow on a watch: %s MS/s, locked' % [f / 1e6 for f in fs], st)
    st, _, _ = run(sim, '', ['--watch', '%.1f' % p[0]['mhz'], '--kind', 'analog', '--antennas', '2'], 6, **env)
    check(st['antennas'] == 2 and st['video']['locked'] and len(st.get('ant_snr_db', [])) == 2,
          'two antennas: locked, per-antenna SNR %s' % st.get('ant_snr_db'), st)
    check('ant_active' not in st, 'combined: no receiving antenna in the status', st)
    # Diversity "Best": the cleaner antenna alone, and the status says which
    st, _, _ = run(sim, '', ['--watch', '%.1f' % p[0]['mhz'], '--kind', 'analog', '--antennas', 'best'], 6, **env)
    check(st['antennas'] == 2 and st['video']['locked'] and len(st.get('ant_snr_db', [])) == 2 and st.get('ant_active') in (0, 1),
          'best: locked, per-antenna SNR %s, receiving %s' % (st.get('ant_snr_db'), st.get('ant_active')), st)
    # Weak signal boost on a signal that is not weak: the picture as ever (the decoder made with the carrier follower)
    st, _ = run(sim, ['--watch', '%.1f' % p[0]['mhz'], '--antennas', '2', '--ridge'], 6, **env)
    check(st['antennas'] == 2 and st['video']['locked'] and len(st.get('ant_snr_db', [])) == 2,
          'weak signal boost: locked, per-antenna SNR %s' % st.get('ant_snr_db'), st)
    # Stabilize: the picture steadied (zoomed, so not the plain picture's bytes), in whole fields even where strips
    # are asked for: the latency's `field` stage is a whole field's (7.9 ms NTSC), not a strip's (1 ms)
    fb = 720 * 484 * 4
    st, plain = run(sim, ['--watch', '%.1f' % p[0]['mhz'], '--frames', '--strips'], 6, **env)
    check(st['video']['locked'] and st['latency']['field'] < 3 and len(plain) > 100 * fb,
          'strips: the field stage is %.1f ms' % st['latency']['field'], st)
    st, steady = run(sim, ['--watch', '%.1f' % p[0]['mhz'], '--frames', '--strips', '--stabilize'], 6, **env)
    a, b = plain[100 * fb:101 * fb], steady[100 * fb:101 * fb]
    differ = sum(abs(x - y) > 24 for x, y in zip(a[1::64], b[1::64])) / (len(a) / 64)
    check(st['video']['locked'] and st['video']['fps'] >= 45 and st['latency']['field'] > 5 and len(steady) > 100 * fb and differ > 0.1,
          'stabilize: locked, %.0f fps, the field stage is %.1f ms, decode %.1f ms, %.0f %% of the picture changed'
          % (st['video']['fps'], st['latency']['field'], st['latency']['decode'], 100 * differ), st)
    # banks lost once a second, 25 of them with 1 kept after each (a browser's bursts at 40 MS/s), or marked stale: the
    # decoder is told how much is missing, and no picture goes dark (before: up to 2.6 s at a time). The recording
    # starts over every 3 s, and the grid moves once for that.
    for rate, lose in (('40', '25/1'), ('10', '25/1/stale')):
        st, out = run(sim, ['--watch', '%.1f' % p[0]['mhz'], '--antennas', '2', '--rate', rate, '--frames'], 7,
                      KP_SIM_LOSE=lose, **env)
        light = [sum(f) / len(f) for f in (out[i + 1:i + fb:4096 + 4] for i in range(60 * fb, len(out) - fb + 1, fb))]
        mid = sorted(light)[len(light) // 2]
        dark = sum(abs(v - mid) > 0.25 * mid for v in light)
        moved = sum('re-phased' in l for l in ERR)
        check(st['video']['locked'] and len(light) > 200 and not dark and moved <= 3,
              'banks lost (%s at %s MS/s): %d of %d pictures dark, %d re-phases' % (lose, rate, dark, len(light), moved), st)
    # a retune to nothing (5880 MHz: noise): its first status (~0.5 s in) is not the last channel's lock
    st, _, _ = run(sim, '', ['--watch', '%.1f' % p[0]['mhz'], '--kind', 'analog', '--retune', '4.45', '5880'], 7, **env)
    before = [s for s in LINES if s.get('watch', {}).get('mhz') != 5880]
    after = [s for s in LINES if s.get('watch', {}).get('mhz') == 5880]
    check(before and before[-1]['watch']['locked'] and after and not after[0]['watch']['locked']
          and not after[0]['video']['locked'] and after[0]['watch']['fps'] == 0 and after[0]['watch'].get('picture') == 'ok',
          'retune from R4 to 5880 MHz: locked before, first status after not locked', after[0] if after else st)


def made_up(sim, what):
    """A recording of a made-up VTX (kp_hdz_tests --write), in the build directory, made again when that tool is newer."""
    tool = os.path.join(os.path.dirname(sim), 'kp_hdz_tests')
    rec = os.path.join(os.path.dirname(sim), 'vtx-%s.cs16' % what)
    if not os.path.exists(rec) or os.path.getmtime(rec) < os.path.getmtime(tool):
        subprocess.run([tool, '--write', rec + '.part', what], check=True)
        os.replace(rec + '.part', rec)
    return rec


def modes(sim):
    """The radio on made-up VTXs in the modes no recording has (R1; kp_sim plays each recording over and over)."""
    sim = os.path.abspath(sim)
    # A VTX that changes mode during a watch (1 s of 720p60, 2 s of 1080p30): the picture changes size with it, both
    # ways, each mode's pictures at about its rate, and the bytes written are those pictures'
    rec = made_up(sim, 'modes')
    for extra in ([], ['--strips']):
        st, out, _ = run(sim, rec, ['--watch', '5658', '--kind', 'hdz', '--frames'] + extra, 6.6)
        seen = [(l.get('hdz_format'), l.get('aspect')) for l in LINES if l.get('video', {}).get('fps', 0) > 0]
        n720, n1080 = WRITTEN.get('960x720', 0), WRITTEN.get('1440x1080', 0)
        check(ALIVE and ('720p60', '4:3') in seen and ('1080p30', '16:9') in seen
              and set(WRITTEN) == {'960x720', '1440x1080'} and 60 <= n720 <= 140 and 60 <= n1080 <= 140
              and len(out) == 4 * (960 * 720 * n720 + 1440 * 1080 * n1080)
              and st.get('hdz_decoded') is True and st['restarts'] == 0 and st['decode_dropped'] == 0,
              'a VTX that changes mode%s: %d pictures of 960 x 720 and %d of 1440 x 1080, status %s'
              % (' (strips)' if extra else '', n720, n1080, sorted(set(seen))), st)
    # A VTX that says a mode the decoder does not take: no picture, and the status names the mode
    st, out, _ = run(sim, made_up(sim, 'undecoded'), ['--watch', '5658', '--kind', 'hdz', '--frames'], 5)
    check(ALIVE and st.get('hdz_format') == '1080p24' and st.get('hdz_decoded') is False and not st['watch']['locked']
          and len(out) <= 2 * FRAME,
          'a VTX that says 1080p24: named, not decoded, not locked, %d pictures' % (len(out) // FRAME), st)
    # The Nano 90's 540p60 (the narrow band): the scan finds it at its second try of R1, and the watch, which starts
    # in the wide band, goes to the narrow one
    st, out, _ = run(sim, made_up(sim, 'narrow'), ['--scan', 'hdz', '--frames'], 10)
    p = st['pilots']
    check(ALIVE and len(p) == 1 and p[0]['name'] == 'R1' and st['mode'] == 'watch' and st['watch']['locked']
          and st.get('hdz_band') == 17 and st.get('hdz_format') == '540p60' and st.get('aspect') == '4:3'
          and set(WRITTEN) == {'720x536'} and WRITTEN['720x536'] >= 120 and len(out) == 4 * 720 * 536 * WRITTEN['720x536'],
          '540p60: the scan lists R1 alone, the watch is in the narrow band, %s pictures of 720 x 536, %.0f fps'
          % (WRITTEN.get('720x536'), st['video']['fps']), st)


def rest(sim):
    # nobody looks (Radio::set_rest) from 4 to 8 s: no picture and hardly any work, and it is back at once
    name, env = analog_env()
    with tempfile.TemporaryFile() as said:
        p = subprocess.Popen([sim, '--watch', '5769', '--antennas', '2', '--frames', '--rest', '4', '8'], env={**os.environ, **env}, stdout=subprocess.PIPE, stderr=said)
        first = None
        came, cpu = [], []  # when bytes came; (when, each thread's seconds of CPU)
        while True:
            now = time.time()
            if first and now - first > 11.5:
                break
            chunk = os.read(p.stdout.fileno(), 1 << 24) if select.select([p.stdout], [], [], 0.02)[0] else b''
            if chunk:
                first = first or now
                came.append(now)
            cpu.append((now, {t: sum(int(v) for v in open(t).read().rsplit(')', 1)[1].split()[11:13]) / os.sysconf('SC_CLK_TCK')
                              for t in glob.glob('/proc/%d/task/*/stat' % p.pid)}))
        p.terminate()
        p.communicate(timeout=10)
        said.seek(0)
        err = said.read().decode(errors='replace').splitlines()
    lines = [json.loads(l) for l in err if l.startswith('{')]
    gap = max((b - a, a) for a, b in zip(came, came[1:]))
    st = lines[-1]
    check(3.5 < gap[0] < 5, 'rest for 4 s: no picture for %.2f s' % gap[0], st)
    at = lambda t: min(cpu, key=lambda c: abs(c[0] - t))[1]
    used = lambda a, b: {t: at(b)[t] - at(a).get(t, 0) for t in at(b)}
    awake, resting = used(gap[1] - 2, gap[1]), used(gap[1] + 1, gap[1] + 3)
    simulator = max(resting, key=resting.get)  # (the thread that plays the recording: none of a phone's work)
    awake, resting = (sum(v for t, v in u.items() if t != simulator) for u in (awake, resting))
    check(resting < awake / 3, 'and %.2f of a core instead of %.2f' % (resting / 2, awake / 2), st)
    locked = [s['watch']['locked'] for s in lines]  # (a line a second)
    check(locked[2] and not any(locked[4:7]) and all(locked[9:]) and len(locked) > 10 and {s['watch']['mhz'] for s in lines} == {5769},
          'the status: not locked meanwhile, the same channel, locked again by the second line after', st)
    check(not any('restarted' in l for l in err) and st['reopens'] == 0, 'the stream was not touched', st)


def weak_analog(sim):
    # Weak signal boost where there is no signal left to speak of: the sync reads clean and the picture is torn, and the
    # apps are told so (radio/picture_grade.h: TornGrade)
    name = 'snow40'  # (one of 40 MS/s: kp_sim plays every recording as that)
    meta = json.load(open(os.path.join(AREC, name + '.json')))
    st, _ = run(sim, ['--watch', '5769', '--rate', '40', '--ridge'], 6,
                KP_SIM_FILE=os.path.join(AREC, name + '.cs16'), KP_SIM_CENTRE='%d' % meta['centre_hz'])
    said = [s.get('watch', {}).get('picture') for s in LINES]
    check(said[-1] == 'poor', '%s with the boost: the picture is called poor (%s)' % (name, said), st)


def main():
    sim = sys.argv[1]
    only = sys.argv[2] if len(sys.argv) > 2 else ''
    if only == 'modes':
        return modes(sim)
    ran = False
    if only in ('', 'hdzero'):
        if os.path.exists(os.path.join(REC, 'r1-g12.cs16')):
            hdzero(sim)
            ran = True
        else:
            print('skip HDZero: no', REC)
    for part, rec, cases in (('scan', 'ab-still', analog_scan), ('watch', 'ab-still', analog), ('rest', 'ab-still', rest), ('weak', 'snow40', weak_analog)):
        if only and only != part and not (only == 'analog' and part in ('scan', 'watch', 'rest', 'weak')):
            continue
        if os.path.exists(os.path.join(AREC, rec + '.cs16')):
            cases(sim)
            ran = True
        else:
            print('skip %s: no %s in %s' % (part, rec, AREC))
    if not ran:
        sys.exit(77)


if __name__ == '__main__':
    main()
