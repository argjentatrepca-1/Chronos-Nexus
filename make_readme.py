#!/usr/bin/env python3
"""Draws the README charts from results/*.md (needs matplotlib) and a galaxy map from a loader-format folder."""
import re, sys, os, csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def table(path):
    if not os.path.exists(path):
        return [], []
    rows = []
    for ln in open(path):
        if ln.startswith('|') and not re.match(r'^\|[-| ]+\|$', ln.strip()):
            rows.append([c.strip() for c in ln.strip().strip('|').split('|')])
    return (rows[0], rows[1:]) if rows else ([], [])

def num(s):
    m = re.search(r'-?[\d,]*\.?\d+', s.replace(' ', ''))
    return float(m.group(0).replace(',', '')) if m else float('nan')

os.makedirs('charts', exist_ok=True)

h, r = table('results/bench_routing.md')
if r:
    names = [x[0] for x in r]; d = [num(x[4]) for x in r]; a = [num(x[5]) for x in r]
    fig, ax = plt.subplots(figsize=(6, 4)); w = 0.38; xs = range(len(names))
    ax.bar([i - w/2 for i in xs], d, w, label='Dijkstra'); ax.bar([i + w/2 for i in xs], a, w, label='A* + ALT'); ax.set_yscale('log')
    ax.set_xticks(list(xs)); ax.set_xticklabels(names); ax.set_ylabel('nodes explored per query (log)'); ax.set_title('E1 route planning'); ax.legend(); fig.tight_layout(); fig.savefig('charts/routing_nodes.png', dpi=130); plt.close(fig)

h, r = table('results/bench_scale.md')
if r:
    sec = [(x[0], num(x[6]) / 1000.0, num(x[7])) for x in r[:3]]
    fig, ax = plt.subplots(figsize=(6, 4)); ax.bar([s[0] for s in sec], [s[1] for s in sec], color='tab:blue'); ax.set_ylabel('total time (s)'); ax.set_yscale('log')
    for i, s in enumerate(sec): ax.text(i, s[1], f"{s[2]:.0f} MB", ha='center', va='bottom')
    ax.set_title('E7 end-to-end time by dataset (label = peak MB)'); fig.tight_layout(); fig.savefig('charts/scalability.png', dpi=130); plt.close(fig)

gd = sys.argv[1] if len(sys.argv) > 1 else 'data/sample_small'
if os.path.exists(gd + '/planets.csv'):
    P = {r['id']: r for r in csv.DictReader(open(gd + '/planets.csv'))}
    fig, ax = plt.subplots(figsize=(7, 7))
    for r in csv.DictReader(open(gd + '/routes.csv')):
        a, b = P[r['from']], P[r['to']]; worm = r.get('wormhole', '0') == '1'
        ax.plot([float(a['x']), float(b['x'])], [float(a['y']), float(b['y'])], color='tab:red' if worm else '0.8', lw=1.2 if worm else 0.4, ls='--' if worm else '-', zorder=1)
    kinds = {'planet': ('o', 'tab:blue'), 'colony': ('^', 'tab:green'), 'station': ('s', 'tab:orange')}
    for k, (m, c) in kinds.items():
        pts = [(float(p['x']), float(p['y']), float(p['population'])) for p in P.values() if p.get('kind', 'planet') == k]
        if pts: ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=[max(8, p[2] / 3000) for p in pts], marker=m, c=c, label=f'{k} ({len(pts)})', zorder=2, edgecolors='k', linewidths=0.3)
    ax.legend(); ax.set_title(f'Galaxy map: {gd} (dashed red = wormholes)'); ax.set_aspect('equal'); fig.tight_layout(); fig.savefig('charts/galaxy_map.png', dpi=130); plt.close(fig)
print('charts written to charts/')
