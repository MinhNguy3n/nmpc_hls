#!/usr/bin/env python3
"""Step table, kf fit and throttle curve from a thrust_stand sweep log (stand_log.py output).

    python3 analyse_sweep.py LOG.csv --counts-per-g 89.42 [--volts 16.8] [--kv 920] [--out PREFIX]

Per test step (#STEP events, or, in a manual run without them, each command held for at least
--min-hold s) over the step's last --window s:
  - thrust from the HX711 mean, minus a zero:
      v3.2 sweeps (1000 us between levels) and manual runs with stops: the mean of the stopped
      samples in the last --window s of the nearest idle steps before and after the level; the
      shift between the two is reported;
      older logs: the idle stretch before the test, linearly drift-corrected to the idle
      stretch after it (--zero both, the default) or not (--zero before, e.g. when something
      changed on the stand during the test: check_17 lost its prop);
  - rpm from the pulse count over the window (the rpm column is a per-period reading; the count
    averages it);
  - kf = T / omega^2 per step, and a least-squares fit T = kf omega^2 over the steps at or above
    --fit-from rpm. With --volts, a step whose rpm exceeds the no-load rpm (KV * V * throttle,
    times --max-frac) is flagged and left out of the fit: the sensor saw a second mark.

Sign: a weight on the motor lowers the reading (check_13/15), so thrust in the flying direction
raises it. Negative thrust means the prop pushed the motor towards the cell, like a weight did.
--towards-cell flips the sign for a stand built that way on purpose (prop wash blowing away from
the cell side).

Current and voltage (thrust_stand.ino v3.4 with an INA228): per step, the means of the shunt and
bus voltage over the same window; with --shunt-mohm also the current and the electrical power
into the ESC (bus voltage times current). Logs without the INA columns give the same output as
before.
  - Bus voltage = the ESC-input voltage under load (set-up of 2026-12-21: SJ1 open, a sense wire
    from VBUS to the ESC's + input through --vbus-series-ohm, corrected for the pin's 1 MOhm).
  - Resting voltage: the bus voltage with the motor stopped, before the first level and after
    the last (summary), and per level from the idle step just before it (vbus_rest_V; sag_V is
    rest minus load). The sweep's "about 14.8 V" is stated from these in NOTES.
  - rpm_frac_of_kv_vesc: rpm / (KV * ESC-input voltage * throttle), the no-load comparison with
    the voltage the ESC actually had.
  - Set-up B (above 1800 us, the INA228 out of the current path): leave out --shunt-mohm; the
    current is the Fluke's, entered as a marker (stand_log.py key m) such as "fluke 14.2 A". A
    marker with a number followed by A or V is attached to the last level (not an idle step) that
    started before it, in either set-up; "@1900" in the text names the level instead, for a marker
    typed after the next level has started. marker_A / marker_V: the first such value; a value
    with a word before it also gets its own column ("fluke 2.04 A psu 2.05 A" -> fluke_A, psu_A).

HX711 samples are deduplicated by hx_seq. A sample that differs from the median of its four
neighbours by more than --spike-g is dropped and counted: v3 firmware produced corrupted reads
(0xFFFFFF, trailing ones) while the motor ran.
"""
import argparse
import json
import math
import re
import statistics as st
import sys

G_LOCAL = 9.819  # m/s^2, Turku (60.45 N, near sea level), from the international gravity formula
VSH_V_PER_COUNT = 312.5e-9      # INA228, ADCRANGE 0 (thrust_stand.ino v3.4)
VBUS_V_PER_COUNT = 195.3125e-6
INA_CLIP_COUNTS = 0x7FFFF - 100  # +-163.84 mV full scale: 10.9 A on the board's own 15 mOhm shunt
INA_ZVBUS_OHM = 1.0e6            # VBUS pin input impedance, 0.8-1.2 MOhm (datasheet 6.5)
MARK_VALUE = re.compile(r'(?:([A-Za-z]\w*)\s+)?([-+]?\d+(?:\.\d+)?)\s*(A|V)\b')
MARK_LEVEL = re.compile(r'@\s*(\d{4})\b')


def load(fn):
    rows, events = [], []
    for ln in open(fn):
        ln = ln.rstrip('\n')
        if ln.startswith('D,'):
            p = ln.split(',')
            if len(p) not in (8, 9, 11):
                continue
            ina = p[9:] if len(p) == 11 else ['', '']
            try:
                v = [int(x) for x in p[1:9 if len(p) == 11 else None]]
                ina = [int(x) if x else None for x in ina]
            except ValueError:
                continue
            if len(v) == 7:          # v2: no pulse column
                v.insert(5, -1)
            # t_us, cmd_us, hx_seq, hx_raw, rpm, pulses, a0, a1, ina_vsh, ina_vbus (None before v3.4)
            rows.append(v + ina)
        elif ln.startswith('#') and not ln.startswith('# host'):
            events.append((rows[-1][0] if rows else 0, ln))
    return rows, events


def hx_samples(rows):
    out, last = [], None
    for r in rows:
        if r[2] != last:
            out.append((r[0], r[3]))
            last = r[2]
    return out


def despike(samples, limit_counts):
    keep, dropped = [], 0
    for i, (t, v) in enumerate(samples):
        nb = [samples[j][1] for j in (i - 2, i - 1, i + 1, i + 2) if 0 <= j < len(samples)]
        if len(nb) >= 2 and abs(v - st.median(nb)) > limit_counts:
            dropped += 1
            continue
        keep.append((t, v))
    return keep, dropped


def steps_from(rows, events, min_hold_us=2.0e6):
    """(start_us, end_us, cmd_us) per test step.

    With #STEP events (sweeps, step test) one step per event. Without them (manual runs) one step
    per run of one command held at least min_hold_us, 1000 us holds included as idle steps: the
    ramped stops of v3.3 change the command every few ms, and each of those runs would otherwise
    count as a level (check_35)."""
    marks = [(t, int(e.split()[1])) for t, e in events if e.startswith('#STEP ')]
    ends = [t for t, e in events if e.startswith(('#END', '#ABORT', '#STOP', '#REJECT', '#WATCHDOG', '#KILL'))]
    out = []
    if marks:
        for i, (t, us) in enumerate(marks):
            nxt = marks[i + 1][0] if i + 1 < len(marks) else min([e for e in ends if e > t] or [rows[-1][0]])
            out.append((t, nxt, us))
        return out
    s = 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i][1] != rows[s][1]:
            if rows[i - 1][0] - rows[s][0] >= min_hold_us:
                out.append((rows[s][0], rows[i - 1][0], rows[s][1]))
            s = i
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log')
    ap.add_argument('--counts-per-g', type=float, required=True, help='HX711 counts per gram (magnitude)')
    ap.add_argument('--window', type=float, default=1.0, help='averaging window at the end of each step, s')
    ap.add_argument('--idle', type=float, default=3.0, help='idle stretch used for each zero, s')
    ap.add_argument('--settle', type=float, default=1.5, help='spin-down time skipped before the after-zero, s')
    ap.add_argument('--spike-g', type=float, default=20.0)
    ap.add_argument('--fit-from', type=float, default=2000.0, help='lowest rpm used in the kf fit')
    ap.add_argument('--volts', type=float, help='supply voltage, for the no-load rpm comparison')
    ap.add_argument('--kv', type=float, default=920.0)
    ap.add_argument('--max-frac', type=float, default=1.02,
                    help='rpm above this fraction of KV*V*throttle is impossible under load: flagged')
    ap.add_argument('--zero', choices=('both', 'before'), default='both',
                    help='logs without idle steps: drift-correct to the after-zero, or use the before-zero only')
    ap.add_argument('--min-hold', type=float, default=2.0,
                    help='manual runs (no #STEP events): shortest hold of one command counted as a level, s')
    ap.add_argument('--zero-shift-g', type=float, default=3.0, help='flag a level whose zeros differ by more')
    ap.add_argument('--exclude', type=int, nargs='*', default=[],
                    help='levels (us) left out of the fit, e.g. a supply-limited top level')
    ap.add_argument('--towards-cell', action='store_true',
                    help='the stand is built so that thrust pushes the motor towards the cell')
    ap.add_argument('--shunt-mohm', type=float,
                    help='INA228 shunt in milliohm (15 = the Adafruit board\'s own; an external shunt: its '
                    'calibrated value), for current and power')
    ap.add_argument('--vbus-series-ohm', type=float, default=0.0,
                    help='resistor in the VBUS sense wire (1000 in the 2026-12-21 set-up): corrects the '
                         'divider it forms with the pin\'s 1 MOhm (0.1 %% at 1 kOhm, +-0.02 %% from the pin\'s spread)')
    ap.add_argument('--out', help='write PREFIX_steps.csv and PREFIX_summary.json')
    a = ap.parse_args()

    rows, events = load(a.log)
    if not rows:
        sys.exit('no data rows')
    has_ina = any(r[8] is not None for r in rows)
    t0 = rows[0][0]
    k = a.counts_per_g
    sign = -1.0 if a.towards_cell else 1.0
    steps = steps_from(rows, events, a.min_hold * 1e6)
    if not steps:
        sys.exit('no test steps found')
    samples, n_drop = despike(hx_samples(rows), a.spike_g * k)
    v_per_count = VBUS_V_PER_COUNT * (1.0 + a.vbus_series_ohm / INA_ZVBUS_OHM)

    def vbus_mean(t_a, t_b, stopped=False):
        v = [r[9] for r in rows if t_a <= r[0] < t_b and r[9] is not None and (not stopped or r[4] == 0)]
        return round(st.mean(v) * v_per_count, 3) if len(v) >= 10 else None

    # markers carrying a reading ("fluke 14.2 A", "15.71 V"): to the last level held before them
    mark_vals = []
    for t, e in events:
        if e.startswith('#MARK '):
            lv = MARK_LEVEL.search(e[6:])
            vals = [(lab.lower(), float(num), unit) for lab, num, unit in MARK_VALUE.findall(e[6:])]
            if vals:
                mark_vals.append((t, vals, e[6:].strip(), int(lv.group(1)) if lv else None))

    def stopped_mean(t_a, t_b):
        ok = [r[0] for r in rows if t_a <= r[0] < t_b and r[4] == 0]
        if not ok:
            return None, 0
        v = [x for t, x in samples if ok[0] <= t <= ok[-1]]
        return (st.mean(v), len(v)) if len(v) >= 3 else (None, len(v))

    interleaved = any(us == 1000 for s_, e_, us in steps[1:-1]) and any(us > 1000 for s_, e_, us in steps)
    zeros = {}                     # step index -> (zero before, zero after)
    zmsg = ''
    if interleaved:
        for i, (s_, e_, us) in enumerate(steps):
            if us == 1000:
                continue
            # nearest idle step on either side: the neighbours in a sweep; in a manual run several
            # holds can share them (check_35 went 1050 -> 1450 without stopping)
            zb = za = None
            ib = next((j for j in range(i - 1, -1, -1) if steps[j][2] == 1000), None)
            ia = next((j for j in range(i + 1, len(steps)) if steps[j][2] == 1000), None)
            if ib is not None:
                zb, _ = stopped_mean(steps[ib][1] - a.window * 1e6, steps[ib][1])
            if ia is not None:
                za, _ = stopped_mean(steps[ia][1] - a.window * 1e6, steps[ia][1])
            zeros[i] = (zb, za)
        zmsg = 'zero per level from the nearest idle steps on either side (motor stopped, last %.1f s)' % a.window
    else:
        t_first, t_last = steps[0][0], steps[-1][1]
        t_run = next((s_ for s_, e_, us in steps if us > 1000), t_first)   # a first 1000 us step is idle too
        # the idle stretch ends at the last stopped row before the first level: in a manual run the
        # throttle passes through short commands (1050, 1100 us) first, which are not steps
        # (cal_ina_02: the ramp inside the window moved the zero by 23 g)
        t_idle = max((r[0] for r in rows if r[0] < t_run and r[1] == 1000 and r[4] == 0), default=t_run)
        if t_idle < t_run - 0.05e6:
            t_run = t_idle
        pre = [v for t, v in samples if t_run - a.idle * 1e6 <= t < t_run]
        post_rows_idle = all(r[1] == 1000 for r in rows if r[0] > t_last)
        post = [v for t, v in samples if t_last + a.settle * 1e6 <= t <= t_last + (a.settle + a.idle) * 1e6]
        if len(pre) < 5:
            sys.exit('fewer than 5 idle samples before the test: log a few seconds at 1000 us first')
        z0 = st.mean(pre)
        z1 = st.mean(post) if (len(post) >= 5 and post_rows_idle) else None
        zmsg = f'zero before {z0:.0f} counts ({len(pre)} samples)'
        if z1 is not None:
            zmsg += f', after {z1:.0f} ({len(post)}): shift {sign * (z1 - z0) / k:+.1f} g'
            zmsg += ', corrected linearly' if a.zero == 'both' else ', NOT used (--zero before)'
        else:
            zmsg += ', no idle stretch after the test'
        if a.zero == 'before':
            z1 = None
        for i, (s_, e_, us) in enumerate(steps):
            w0 = e_ - a.window * 1e6
            tm = (w0 + e_) / 2
            z = z0 if z1 is None else z0 + (z1 - z0) * (tm - t_run) / (t_last - t_run)
            zeros[i] = (z, None)

    # resting (motor stopped) bus voltage before the first level and after the last
    v_rest_before = v_rest_after = None
    if has_ina:
        t_run0 = next((s_ for s_, e_, us in steps if us > 1000), steps[0][0])
        t_end = steps[-1][1]
        v_rest_before = vbus_mean(t_run0 - a.idle * 1e6, t_run0, stopped=True)
        v_rest_after = vbus_mean(t_end + a.settle * 1e6, t_end + (a.settle + a.idle) * 1e6, stopped=True)

    table, starts = [], []
    for i, (s_, e_, us) in enumerate(steps):
        if interleaved and us == 1000:
            continue
        w0 = e_ - a.window * 1e6
        win = [r for r in rows if w0 <= r[0] < e_]
        hx = [v for t, v in samples if w0 <= t < e_]
        if len(win) < 10 or len(hx) < 3:
            continue
        zb, za = zeros.get(i, (None, None))
        zs = [z for z in (zb, za) if z is not None]
        if not zs:
            continue
        grams = sign * (st.mean(hx) - st.mean(zs)) / k
        shift_g = sign * (za - zb) / k if (zb is not None and za is not None) else None
        sd_g = st.pstdev(hx) / k
        if win[0][5] >= 0:
            # first and last rows where the count went up: whole pulse periods between them, each
            # end late by at most one row (5 ms), not +-1 pulse as from the window ends
            inc = [win[j] for j in range(1, len(win)) if win[j][5] != win[j - 1][5]]
            if len(inc) >= 2 and inc[-1][0] > inc[0][0]:
                rpm = (inc[-1][5] - inc[0][5]) / ((inc[-1][0] - inc[0][0]) / 1e6) * 60
            else:
                rpm = 0.0
        else:
            rpm = st.median(r[4] for r in win)
        omega = rpm * 2 * math.pi / 60
        thrust = grams * G_LOCAL / 1000
        flags = []
        row = {'cmd_us': us, 't_s': round((s_ - t0) / 1e6, 2), 'rpm': round(rpm), 'omega_rad_s': round(omega, 1),
               'thrust_g': round(grams, 1), 'thrust_sd_g': round(sd_g, 1), 'thrust_N': round(thrust, 4),
               'kf': (thrust / omega ** 2) if omega > 0 else None, 'n_hx': len(hx),
               'rpm_isr_median': round(st.median(r[4] for r in win)),
               'zero_shift_g': None if shift_g is None else round(shift_g, 1),
               'a0': round(st.mean(r[6] for r in win)), 'a1': round(st.mean(r[7] for r in win))}
        if has_ina:
            iw = [r for r in win if r[8] is not None and r[9] is not None]
            row['n_ina'] = len(iw)
            row['vshunt_mV'] = round(st.mean(r[8] for r in iw) * VSH_V_PER_COUNT * 1e3, 4) if iw else None
            row['vbus_V'] = round(st.mean(r[9] for r in iw) * v_per_count, 3) if iw else None
            # resting voltage from the idle step just before this level (sweeps), else before the run
            ib = next((j for j in range(i - 1, -1, -1) if steps[j][2] == 1000), None) if interleaved else None
            if ib is not None:
                row['vbus_rest_V'] = vbus_mean(steps[ib][1] - a.window * 1e6, steps[ib][1], stopped=True)
            else:
                row['vbus_rest_V'] = v_rest_before
            row['sag_V'] = (round(row['vbus_rest_V'] - row['vbus_V'], 3)
                            if row['vbus_rest_V'] is not None and row['vbus_V'] is not None else None)
            nl_e = a.kv * row['vbus_V'] * (us - 1000) / 1000 if row['vbus_V'] else 0
            row['rpm_frac_of_kv_vesc'] = round(rpm / nl_e, 3) if nl_e > 0 else None
            if a.shunt_mohm and iw:
                amps = [r[8] * VSH_V_PER_COUNT * 1e3 / a.shunt_mohm for r in iw]
                row['current_A'] = round(st.mean(amps), 3)
                row['current_sd_A'] = round(st.pstdev(amps), 3)
                row['power_W'] = round(st.mean(x * r[9] * v_per_count for x, r in zip(amps, iw)), 2)
            elif a.shunt_mohm:
                row['current_A'] = row['current_sd_A'] = row['power_W'] = None
            if len(iw) < 0.8 * len(win):
                flags.append('ina_missing')
            if any(abs(r[8]) >= INA_CLIP_COUNTS for r in iw):
                flags.append('ina_clip')      # shunt input at full scale: the current reads low
        if shift_g is not None and abs(shift_g) > a.zero_shift_g:
            flags.append('zero_shift')
        if us > 1030 and abs(grams) > 5 and rpm < 0.25 * a.kv * (a.volts or 12.0) * (us - 1000) / 1000:
            flags.append('rpm_missing')   # thrust but (almost) no pulses: the sensor lost the mark
        if us in a.exclude:
            flags.append('excluded')
        if a.volts:
            nl = a.kv * a.volts * (us - 1000) / 1000
            row['rpm_frac_of_kv_v'] = round(rpm / nl, 3) if nl > 0 else None
            if nl > 0 and rpm > a.max_frac * nl:
                flags.append('rpm_above_no_load')
        row['flags'] = ' '.join(flags)
        table.append(row)
        starts.append(s_)

    if mark_vals:
        labelled = sorted({f'{lab}_{u}' for _, vals, _, _ in mark_vals for lab, _, u in vals
                           if lab and f'{lab}_{u}' not in ('marker_A', 'marker_V')})
        for r in table:
            r['marker_A'] = r['marker_V'] = None
            for c in labelled:
                r[c] = None
            r['marker_text'] = ''
        for t, vals, text, lv in mark_vals:
            j = max((n for n, s_ in enumerate(starts) if s_ <= t and table[n]['cmd_us'] > 1000
                     and (lv is None or table[n]['cmd_us'] == lv)), default=None)
            if j is None:
                continue
            r = table[j]
            for u in ('A', 'V'):
                first = next((v for lab, v, uu in vals if uu == u), None)
                if first is not None:
                    r['marker_' + u] = first
            for lab, v, u in vals:
                if lab and f'{lab}_{u}' in r:
                    r[f'{lab}_{u}'] = v
            r['marker_text'] = (r['marker_text'] + ' | ' if r['marker_text'] else '') + text

    # a level without good current readings still counts for kf
    INA_FLAGS = {'ina_missing', 'ina_clip'}
    fit = [r for r in table if r['rpm'] >= a.fit_from and r['omega_rad_s'] > 0
           and not set(r['flags'].split()) - INA_FLAGS]
    kf = None
    if fit:
        kf = sum(r['thrust_N'] * r['omega_rad_s'] ** 2 for r in fit) / sum(r['omega_rad_s'] ** 4 for r in fit)
        resid = [r['thrust_N'] - kf * r['omega_rad_s'] ** 2 for r in fit]

    hdr = f"{'cmd_us':>6} {'rpm':>6} {'thrust_g':>9} {'sd_g':>5} {'thrust_N':>8} {'kf':>10} {'z_shift_g':>9}"
    if a.volts:
        hdr += f" {'rpm/(KV*V*thr)':>14}"
    if has_ina:
        hdr += f" {'vbus_V':>7} {'sag_V':>6}" + (f" {'I_A':>6} {'P_W':>6}" if a.shunt_mohm else f" {'vsh_mV':>8}")
    if mark_vals:
        hdr += f" {'mark_A':>7} {'mark_V':>7}"
    print(f'log {a.log}')
    print(zmsg)
    print(f'HX711 spikes dropped: {n_drop}')
    if has_ina:
        print(f'ESC-input voltage at rest (motor stopped): before {v_rest_before} V, after {v_rest_after} V'
              f' (VBUS sense resistor {a.vbus_series_ohm:g} ohm corrected)')
    print(hdr)

    def f_(x, w, d):
        return f" {'-':>{w}}" if x is None else f" {x:{w}.{d}f}"

    for r in table:
        ln = (f"{r['cmd_us']:6d} {r['rpm']:6d} {r['thrust_g']:9.1f} {r['thrust_sd_g']:5.1f} {r['thrust_N']:8.3f} "
              + (f"{r['kf']:10.3e}" if r['kf'] is not None else f"{'-':>10}")
              + f" {'-' if r['zero_shift_g'] is None else r['zero_shift_g']:>9}")
        if a.volts:
            ln += f" {r['rpm_frac_of_kv_v'] if r['rpm_frac_of_kv_v'] is not None else '-':>14}"
        if has_ina:
            ln += f_(r['vbus_V'], 7, 3) + f_(r['sag_V'], 6, 3)
            ln += (f_(r['current_A'], 6, 2) + f_(r['power_W'], 6, 1)) if a.shunt_mohm else f_(r['vshunt_mV'], 8, 3)
        if mark_vals:
            ln += f_(r['marker_A'], 7, 2) + f_(r['marker_V'], 7, 2)
        if r['flags']:
            ln += '  ' + r['flags'] + ('' if set(r['flags'].split()) <= INA_FLAGS else ' (not fitted)')
        print(ln)
    if kf is not None:
        print(f'kf fit (T = kf w^2, {len(fit)} steps >= {a.fit_from:.0f} rpm): {kf:.3e} N/(rad/s)^2, '
              f'residual rms {math.sqrt(st.mean(x * x for x in resid)) * 1000 / G_LOCAL:.1f} g')
    if any(r['thrust_g'] < -5 for r in table):
        print('WARNING: negative thrust: the prop pushed the motor towards the cell, the same way as the '
              'calibration weights. Check the prop orientation and the spin direction.')

    if a.out:
        with open(a.out + '_steps.csv', 'w') as f:
            keys = list(table[0].keys())
            f.write(','.join(keys) + '\n')
            for r in table:
                f.write(','.join('' if r[x] is None else str(r[x]) for x in keys) + '\n')
        with open(a.out + '_summary.json', 'w') as f:
            json.dump({'log': a.log, 'counts_per_g': k, 'towards_cell': a.towards_cell, 'g_local': G_LOCAL, 'zero': zmsg,
                       'spikes_dropped': n_drop, 'kf': kf, 'kf_fit_from_rpm': a.fit_from,
                       'n_fit': len(fit), 'excluded_us': a.exclude,
                       **({'ina228': True, 'shunt_mohm': a.shunt_mohm, 'vbus_series_ohm': a.vbus_series_ohm,
                           'vbus_is': 'ESC-input voltage (sense wire to the ESC +, SJ1 open)',
                           'vbus_rest_before_V': v_rest_before, 'vbus_rest_after_V': v_rest_after,
                           'vbus_top_level_V': next((r['vbus_V'] for r in reversed(table)), None)}
                          if has_ina else {}),
                       **({'markers': [{'t_s': round((t - t0) / 1e6, 2), 'text': x} for t, _, x, _ in mark_vals]}
                          if mark_vals else {})}, f, indent=1)


if __name__ == '__main__':
    main()
