#!/usr/bin/env python3
"""Reads every wave in training/batch, criticises the trips and writes summary.json + criticism.md.

Each wave tries one setting of the curve fitter (BezierRoute handle length and long-leg waypoint spacing) on the
same trips as the other waves of its round, so differences between settings are the settings, not the trips.
"""
import glob, json, os, sys, statistics as st
from collections import Counter, defaultdict

BATCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'training', 'batch')
VARIANTS = [(0.3333, 2.0), (0.25, 2.0), (0.45, 2.0), (0.3333, 1.2), (0.3333, 3.5), (0.45, 3.5)]


def cross(a, b, c, d):
    def o(p, q, r): return (q[0]-p[0])*(r[1]-p[1]) - (q[1]-p[1])*(r[0]-p[0])
    return o(c, d, a)*o(c, d, b) < 0 and o(a, b, c)*o(a, b, d) < 0


def turning(path, i, j):  # how far the direction of travel turns between samples i and j (radians)
    import math
    total = 0.0; prev = None
    for k in range(i, j):
        dx, dy = path[k+1][0]-path[k][0], path[k+1][1]-path[k][1]
        if math.hypot(dx, dy) < 0.02: continue
        h = math.atan2(dy, dx)
        if prev is not None:
            total += (h - prev + math.pi) % (2*math.pi) - math.pi  # signed: a loop keeps turning one way
        prev = h
    return abs(total)


def local_loops(path):
    n = 0; i = 0
    while i + 1 < len(path):
        j = i + 4
        while j + 1 < len(path) and j - i <= 40:  # crossing itself within ~8 s AND turning most of the way round: a loop
            if cross(path[i], path[i+1], path[j], path[j+1]) and turning(path, i, j) > 5.5:
                n += 1; i = j; break
            j += 1
        i += 1
    return n


def problems(t):
    p = []
    if 'error' in t: return ['error']
    if not t['plannedOk']: p.append('plan-failed')
    if t.get('fallbacks', 0) and t.get('fits', 0) == 0: p.append('no-bezier')  # the planner's own path was driven
    if not t.get('synced', True): p.append('unsynced')  # lost step with the other robots: not a fair trip
    if t.get('contacts', 0): p.append('robot-collision')
    if not t['arrived']:
        p.append('did-not-arrive')
        if t.get('yielded', 0) > 150: p.append('gridlock')
    if t['hits']: p.append('hit-barrier')
    if t['missed'] and t['arrived']: p.append('missed-target')
    if t['overshoot'] > 0.2: p.append('overshoot')
    if local_loops(t['driven']) : p.append('loop')
    if t["maxDev"] > 0.5 and t.get("yielded", 0) < 50: p.append('off-plan')
    if t.get('startDelay', 0) > 1.0: p.append('late-start')
    if t['stalledTicks'] - t.get('yielded', 0) > 50: p.append('stalls')  # waiting for another robot is not a stall
    if t['arrived'] and t['ratio'] > 1.6: p.append('crooked')
    if t['arrived'] and t['avgSpeed'] < 1.4 and t.get('yielded', 0) < 100: p.append('slow')
    return p


def score(t):  # lower is better: seconds, plus a big charge for every failure
    if 'error' in t: return 999
    s = t['seconds']
    for k, w in (('robot-collision', 80), ('did-not-arrive', 60), ('gridlock', 10), ('hit-barrier', 30), ('missed-target', 20), ('overshoot', 8), ('late-start', 3), ('loop', 10), ('off-plan', 5), ('crooked', 5)):
        if k in t['problems']: s += w
    return s


def main():
    waves = defaultdict(list)
    for f in sorted(glob.glob(os.path.join(BATCH, 'wave-*', 'shard-*.jsonl'))):
        w = int(os.path.basename(os.path.dirname(f)).split('-')[1])
        for line in open(f):
            if line.strip():
                t = json.loads(line); t['problems'] = problems(t); t['score'] = score(t); waves[w].append(t)
    if not waves: print('no data'); return
    per_wave = []; per_variant = defaultdict(list); allt = []
    for w in sorted(waves):
        ts = [t for t in waves[w] if 'error' not in t]; allt += ts
        if not ts: continue
        key = (ts[0]['params']['handle'], ts[0]['params']['maxLeg'])
        per_variant[key] += ts
        per_wave.append({'wave': w, 'handle': key[0], 'maxLeg': key[1], 'trips': len(ts),
            'arrived': sum(t['arrived'] for t in ts), 'avgSeconds': round(st.mean(t['seconds'] for t in ts), 2),
            'avgScore': round(st.mean(t['score'] for t in ts), 2), 'problems': dict(Counter(p for t in ts for p in t['problems']))})
    variants = [{'handle': k[0], 'maxLeg': k[1], 'trips': len(v), 'avgScore': round(st.mean(t['score'] for t in v), 2),
        'arrivedPct': round(100*sum(t['arrived'] for t in v)/len(v), 1), 'avgSeconds': round(st.mean(t['seconds'] for t in v), 2),
        'avgSpeed': round(st.mean(t['avgSpeed'] for t in v), 2), 'meanDev': round(st.mean(t['meanDev'] for t in v), 3)}
        for k, v in per_variant.items()]
    variants.sort(key=lambda v: v['avgScore'])
    counts = Counter(p for t in allt for p in t['problems'])
    worst = sorted(allt, key=lambda t: -t['score'])[:12]
    # criticism: what goes wrong, where, and what it correlates with
    notes = []
    n = len(allt)
    for k, c in counts.most_common():
        sub = [t for t in allt if k in t['problems']]
        legs = Counter(len(t['targets']) for t in sub)
        red = sum(t['red'] for t in sub)
        notes.append(f"- **{k}**: {c}/{n} trips ({100*c/n:.0f}%). By target count {dict(sorted(legs.items()))}; red alliance {red}, blue {len(sub)-red}.")
    if variants:
        b = variants[0]
        notes.append(f"- Best curve setting so far: handle {b['handle']}, long-leg waypoint every {b['maxLeg']} m "
                     f"(score {b['avgScore']} vs {variants[-1]['avgScore']} for the worst, {b['trips']} trips).")
    plan_ms = [t['planMs'] for t in allt]
    if plan_ms: notes.append(f"- Planning time: mean {st.mean(plan_ms):.0f} ms, worst {max(plan_ms):.0f} ms.")
    ov = [t['overshoot'] for t in allt if t['arrived']]
    if ov: notes.append(f"- Overshoot past the last target: mean {st.mean(ov):.2f} m, worst {max(ov):.2f} m.")
    gaps = [t['minGap'] for t in allt]
    notes.append(f"- Closest approach to an obstacle: {min(gaps):.2f} m (negative = touching).")
    notes.append(f"- Speed: average {st.mean(t['avgSpeed'] for t in allt):.2f} m/s of a {allt[0]['topSpeed']:.1f} m/s limit.")
    # next wave: the setting that has been tried least in this round, or the best once all are tried
    done = len(per_wave)
    nxt = VARIANTS[done % len(VARIANTS)]
    summary = {'waves': per_wave, 'variants': variants, 'problems': dict(counts), 'trips': n, 'next': {'handle': nxt[0], 'maxLeg': nxt[1]},
        'best': variants[0] if variants else None,
        'worst': [{k: t[k] for k in ('wave', 'id', 'problems', 'score', 'seconds', 'targets', 'start', 'planned', 'driven', 'final', 'curves')} for t in worst],
        'samples': [{'driven': t['driven'], 'bad': bool(t['problems']), 'wave': t['wave'], 'start': t['start'], 'targets': t['targets'], 'curve': (t.get('curves') or [[]])[-1]} for t in allt[-300:]],
        'robots': {'trips': sum(1 for t in allt if t.get('robots', 1) > 1), 'closest': min([t['minSep'] for t in allt if t.get('robots', 1) > 1 and t.get('minSep', 99) < 90] or [0]),
                   'collisions': sum(1 for t in allt if t.get('contacts', 0)), 'yieldSeconds': round(sum(t.get('yielded', 0) for t in allt) * 0.02, 1)}}
    tmp = os.path.join(BATCH, 'summary.json.tmp')
    json.dump(summary, open(tmp, 'w'))
    os.replace(tmp, os.path.join(BATCH, 'summary.json'))
    json.dump(summary['next'], open(os.path.join(BATCH, 'next-params.json'), 'w'))
    md = ['# Training criticism', '', f'{n} trips in {len(per_wave)} waves.', '', '## What goes wrong', *notes, '', '## Curve settings', '',
          '| handle | long-leg every (m) | trips | arrived % | avg s | avg speed | mean off-plan (m) | score |', '|---|---|---|---|---|---|---|---|']
    md += [f"| {v['handle']} | {v['maxLeg']} | {v['trips']} | {v['arrivedPct']} | {v['avgSeconds']} | {v['avgSpeed']} | {v['meanDev']} | {v['avgScore']} |" for v in variants]
    md += ['', '## Worst trips', '']
    for t in worst:
        md.append(f"- wave {t['wave']} trip {t['id']}: {', '.join(t['problems']) or 'slow'}; {t['seconds']} s; start {t['start']} → {t['targets']}; ended: {t['final']}")
    open(os.path.join(BATCH, 'criticism.md'), 'w').write('\n'.join(md) + '\n')
    print(f'{n} trips; problems {dict(counts)}; best {variants[0] if variants else None}')

if __name__ == '__main__':
    main()
