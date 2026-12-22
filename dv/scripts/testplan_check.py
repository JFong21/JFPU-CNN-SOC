#!/usr/bin/env python3
"""Check the full-chip testplan (dv/testplan.yaml) against the repository, and against the
coverage and test results of a regression.

    testplan_check.py                      check the plan itself (no simulation needed)
    testplan_check.py --results            ... and score it against whatever results are on disk
    testplan_check.py --results --strict   ... and fail on any hole or failure in a covered scenario
    testplan_check.py --md docs/testplan.md    write the plan as a Markdown document

The plan itself (always checked, exit 1 on any problem):
  * every scenario has an id (unique), a kind, the stimulus, the check, a status, and either
    coverage bins or a reason it has none (`no_bins`)
  * every bin pattern names a known model (soc, net, bf, core) and matches at least one bin of
    that model's ALL_BINS; every bin of every model is claimed by at least one scenario, so a
    new bin can't be added without saying which scenario it measures
  * every test reference resolves: the Makefile target exists, the cocotb test is in the
    module that target runs, the formal task is in its Makefile or .sby, the script or the
    pytest function exists (reference forms are listed under `refs:` in the plan)
  * every simulation target of dv/Makefile and netstack/dv/Makefile, every SoC and netstack
    formal task file and every fw/*.py test script appears in some scenario
  * a scenario marked `gap` says why it is still open (`open:`), and `closed` ones name what
    closed them (`closed_by:`)

With --results, each scenario is scored from the functional coverage JSONs
(dv/build/fcov, netstack/dv/build/fcov, beamformer/dv/build/fcov, the core's dv/build) and the
cocotb result XMLs (dv/results, netstack/dv/results, the core's dv/build/results_*.xml):
bins hit / total, and each referenced cocotb test passed / failed / not run. A scenario's
result is PASS (every bin hit, nothing failed), FAIL (a referenced test failed), HOLE (a bin
not hit although one of the scenario's tests ran), or NOT RUN (its tests or its models'
results aren't on disk). --strict fails on HOLE or FAIL in a scenario whose status is covered or
closed. Tests other than cocotb ones (formal, scripts, pytest) are listed but not scored.
"""
import argparse
import collections
import fnmatch
import glob
import importlib.util
import json
import os
import re
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
KINDS = {'feature', 'cross', 'concurrency', 'reset', 'error', 'flow', 'system', 'proof', 'perf'}
STATUSES = {'covered', 'closed', 'gap', 'pending'}


def rel(*p):
    return os.path.join(ROOT, *p)


# ---- the coverage models ------------------------------------------------------------------------

def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, rel(path))
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(rel(path)))
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.path.pop(0)
    return mod


def model_bins(models):
    """{model: [bin, ...]} for every model the plan names"""
    out = {}
    for m, spec in models.items():
        mod = _load(spec['file'], f'fcov_{m}')
        if spec.get('configs'):                      # the core: a bin list per memory config
            seen = []
            for cfg in spec['configs']:
                for b in mod.Coverage.all_bins(cfg):
                    if b not in seen:
                        seen.append(b)
            out[m] = seen
        else:
            out[m] = list(mod.ALL_BINS)
    return out


def expand(pattern, bins):
    """model:glob -> the bins it names"""
    m, _, g = pattern.partition(':')
    if not g:
        raise ValueError(f'bin pattern {pattern!r}: no model prefix')
    if m not in bins:
        raise ValueError(f'bin pattern {pattern!r}: unknown model {m!r}')
    if any(c in g for c in '*?['):
        return [(m, b) for b in bins[m] if fnmatch.fnmatchcase(b, g)]
    return [(m, g)] if g in set(bins[m]) else []


# ---- Makefiles and test files ---------------------------------------------------------------------

RUN_RE = re.compile(r'\$\(call run,([\w.]+),(\w+),(\w+)')


def make_targets(path):
    """{target: [(run name, module), ...]} from a Makefile's rules (run list empty if the rule
    doesn't call the cocotb run macro)"""
    out, cur = {}, None
    for line in open(rel(path)):
        m = re.match(r'^([\w%.-]+(?:\s+[\w%.-]+)*)\s*:(?!=)', line)
        if m and not line.startswith('\t'):
            names = m.group(1).split()
            for n in names:
                out.setdefault(n, [])
            cur = names
            continue
        if cur and line.startswith('\t'):
            for r in RUN_RE.finditer(line):
                for n in cur:
                    out[n].append((r.group(1), r.group(3)))
        elif line.strip() and not line.startswith('\t') and not line.startswith('#'):
            cur = None
    return out


def target_exists(targets, name):
    if name in targets:
        return True
    return any('%' in t and fnmatch.fnmatchcase(name, t.replace('%', '*')) for t in targets)


def defs(path, cocotb_only=True):
    """cocotb tests (@cocotb.test functions) and classes defined in a Python file: a helper
    function could never show up in a result"""
    txt = open(rel(path)).read()
    tests = re.findall(r'^@cocotb\.test\b[^\n]*\n(?:@[^\n]*\n)*(?:async\s+)?def\s+(\w+)', txt, re.M)
    if not cocotb_only:
        tests = re.findall(r'^(?:async\s+)?def\s+(\w+)', txt, re.M)
    return set(tests) | set(re.findall(r'^class\s+(\w+)', txt, re.M))


def sby_tasks(path):
    txt = open(rel(path)).read()
    m = re.search(r'^\[tasks\]\n(.*?)(?:^\[|\Z)', txt, re.M | re.S)
    return {ln.split()[0] for ln in m.group(1).splitlines() if ln.strip() and not ln.startswith('#')} if m else set()


def formal_tasks(makefile):
    return set(re.findall(r'([\w/]+\.sby:\w+)', open(rel(makefile)).read()))


class Repo:
    """What the test references can point at."""

    def __init__(self):
        self.dv = make_targets('dv/Makefile')
        self.net = make_targets('netstack/dv/Makefile')
        self.top = make_targets('Makefile')
        self.sub = {}
        self.formal = formal_tasks('formal/Makefile')
        self.netformal = formal_tasks('netstack/formal/Makefile')
        self.coreformal = sby_tasks('ip/riscv-core/formal/isa.sby')

    def resolve(self, ref):
        """-> None if the reference is good, else what is wrong"""
        kind, _, rest = ref.partition('/')
        if kind in ('dv', 'net'):
            targets, tdir = (self.dv, 'dv/tests') if kind == 'dv' else (self.net, 'netstack/dv')
            tgt, _, test = rest.partition('::')
            if tgt not in targets:
                return f'no target {tgt!r} in {kind} Makefile'
            if not targets[tgt]:
                return f'target {tgt!r} runs no cocotb test'
            if test:
                mods = {mod for _, mod in targets[tgt]}
                if not any(test in defs(f'{tdir}/{mod}.py') for mod in mods):
                    return f'no test {test!r} in {sorted(mods)}'
            return None
        if kind == 'make':
            d, _, tgt = rest.rpartition(':') if ':' in rest else ('', '', rest)
            if d and d not in self.sub and os.path.isfile(rel(d, 'Makefile')):
                self.sub[d] = make_targets(f'{d}/Makefile')
            t = self.top if not d else self.sub.get(d)
            if t is None:
                return f'no Makefile in {d!r}'
            return None if target_exists(t, tgt) else f'no target {tgt!r} in {d or "top-level"} Makefile'
        if kind == 'formal':
            return None if rest in self.formal else f'{rest!r} not in formal/Makefile TASKS'
        if kind == 'netformal':
            return None if rest in self.netformal else f'{rest!r} not in netstack/formal/Makefile'
        if kind == 'coreformal':
            return None if rest in self.coreformal else f'{rest!r} not a task of the core\'s isa.sby'
        if kind == 'core':
            return None if rest in defs('ip/riscv-core/dv/tests/test_core.py') else f'no core test {rest!r}'
        if kind == 'py':
            path, _, fn = rest.partition('::')
            if not os.path.isfile(rel(path)):
                return f'no file {path}'
            if fn and fn not in defs(path, cocotb_only=False):
                return f'no {fn!r} in {path}'
            return None
        return f'unknown reference kind {kind!r}'


# ---- results ------------------------------------------------------------------------------------

def load_hits(results):
    """{model: Counter(bin -> hits)} from the coverage JSONs on disk, and the run names seen"""
    hits = {}
    runs = set()
    for m, globs in results.items():
        files = [f for g in globs for f in glob.glob(rel(g))]
        if not files:
            continue
        c = collections.Counter()
        for f in files:
            try:
                with open(f) as fh:
                    d = json.load(fh)
            except (ValueError, OSError):
                continue
            c.update({k: v for k, v in d.get('bins', {}).items() if v})
            runs.add(d.get('run') or os.path.splitext(os.path.basename(f))[0])
        hits[m] = c
    return hits, runs


def load_xml(globs):
    """{(xml stem, test name): 'pass' | 'fail' | 'skip'}"""
    out = {}
    for g in globs:
        for f in glob.glob(rel(g)):
            stem = os.path.splitext(os.path.basename(f))[0]
            try:
                root = ET.parse(f).getroot()
            except ET.ParseError:
                continue
            for tc in root.iter('testcase'):
                st = 'pass'
                if tc.find('failure') is not None or tc.find('error') is not None:
                    st = 'fail'
                elif tc.find('skipped') is not None:
                    st = 'skip'
                out[(stem, tc.get('name'))] = st
    return out


def test_result(repo, xml, ref, runs=(), make_runs=None):
    """'pass' / 'fail' / 'not run' for a cocotb reference, or a make target whose coverage runs
    are known (plan results.make_runs: their JSONs are only written when the run passes);
    None for anything else"""
    kind, _, rest = ref.partition('/')
    if kind == 'make' and make_runs and rest in make_runs:
        return 'pass' if all(r in runs for r in make_runs[rest]) else 'not run'
    if kind not in ('dv', 'net', 'core'):
        return None
    if kind == 'core':
        sts = [v for (stem, name), v in xml.items() if stem.startswith('results_i') and name == rest]
    else:
        tgt, _, test = rest.partition('::')
        runs = [r for r, _ in (repo.dv if kind == 'dv' else repo.net).get(tgt, [])]
        sts = [v for (stem, name), v in xml.items() if stem in runs and (not test or name == test)]
    if 'fail' in sts:
        return 'fail'
    return 'pass' if 'pass' in sts else 'not run'     # none, or only skipped


# ---- the check ----------------------------------------------------------------------------------

def scenarios(plan):
    for sec in plan['sections']:
        for s in sec['scenarios']:
            yield sec, s


def check_plan(plan, bins, repo):
    errs = []
    ids = collections.Counter(s.get('id') for _, s in scenarios(plan))
    errs += [f'duplicate scenario id {i}' for i, n in ids.items() if n > 1]
    claimed = collections.defaultdict(set)
    builds = set(plan['builds'])
    used_refs = set()
    for sec, s in scenarios(plan):
        sid = s.get('id', '?')
        for k in ('id', 'title', 'kind', 'stimulus', 'check', 'status'):
            if not s.get(k):
                errs.append(f'{sid}: no {k}')
        if s.get('kind') not in KINDS:
            errs.append(f'{sid}: kind {s.get("kind")!r} not one of {sorted(KINDS)}')
        if s.get('status') not in STATUSES:
            errs.append(f'{sid}: status {s.get("status")!r} not one of {sorted(STATUSES)}')
        for b in s.get('builds', sec.get('builds', [])):
            if b not in builds:
                errs.append(f'{sid}: unknown build {b!r}')
        if s.get('status') == 'gap' and not s.get('open'):
            errs.append(f'{sid}: a gap must say why it is open (open:)')
        if s.get('status') == 'closed' and not s.get('closed_by'):
            errs.append(f'{sid}: closed, but closed_by is missing')
        if s.get('status') in ('covered', 'closed') and not s.get('tests'):
            errs.append(f'{sid}: {s["status"]} but names no test')
        if not s.get('bins') and not s.get('no_bins') and s.get('status') in ('covered', 'closed'):
            errs.append(f'{sid}: no bins and no no_bins reason')
        for p in s.get('bins', []):
            try:
                got = expand(p, bins)
            except ValueError as e:
                errs.append(f'{sid}: {e}')
                continue
            if not got:
                errs.append(f'{sid}: bin pattern {p!r} matches no bin')
            for m, b in got:
                claimed[m].add(b)
        for t in s.get('tests', []):
            used_refs.add(t)
            why = repo.resolve(t)
            if why:
                errs.append(f'{sid}: test {t!r}: {why}')
    for m, bl in bins.items():
        miss = [b for b in bl if b not in claimed[m]]
        if miss:
            errs.append(f'{len(miss)} {m} bins belong to no scenario, e.g. {miss[:6]}')
    # every simulation target, formal task file and fw test script is in the plan
    tg = {r.split('::')[0] for r in used_refs}
    for kind, targets in (('dv', repo.dv), ('net', repo.net)):
        for t, runs in targets.items():
            if runs and f'{kind}/{t}' not in tg:
                errs.append(f'{kind} target {t!r} is in no scenario')
    sbys = {r.split('/', 1)[1].split(':')[0] for r in used_refs if r.startswith('formal/')}
    for t in repo.formal:
        if t.split(':')[0] not in sbys:
            errs.append(f'formal file {t.split(":")[0]} is in no scenario')
    nsbys = {r.split('/', 1)[1].split(':')[0] for r in used_refs if r.startswith('netformal/')}
    for t in repo.netformal:
        if t.split(':')[0] not in nsbys:
            errs.append(f'netstack formal file {t.split(":")[0]} is in no scenario')
    pys = {r.split('/', 1)[1].split('::')[0] for r in used_refs if r.startswith('py/')}
    for f in sorted(glob.glob(rel('fw', 'test_*.py'))):
        r = os.path.relpath(f, ROOT)
        if r not in pys:
            errs.append(f'{r} is in no scenario')
    return sorted(set(errs), key=errs.index), claimed


def score(plan, bins, repo, hits, xml, runs=(), make_runs=None):
    rows = []
    for sec, s in scenarios(plan):
        pats = s.get('bins', [])
        want = [x for p in pats for x in expand(p, bins)]
        models = {m for m, _ in want}
        have = {m for m in models if m in hits}
        holes = [f'{m}:{b}' for m, b in want if m in hits and not hits[m][b]]
        tests = {t: test_result(repo, xml, t, runs, make_runs) for t in s.get('tests', [])}
        failed = [t for t, r in tests.items() if r == 'fail']
        ran = [t for t, r in tests.items() if r == 'pass']
        n_hit = sum(1 for m, b in want if m in hits and hits[m][b])
        # a scenario is judged only once every test of it that the results can show has run
        # (bins on disk from an unfinished or earlier run prove nothing on their own); a hole
        # then means its tests all passed and still missed the bin
        tracked = [t for t, r in tests.items() if r is not None]
        if failed:
            res = 'FAIL'
        elif tracked and len(ran) < len(tracked):
            res = 'NOT RUN'
        elif (models and have != models) or (not models and not tracked):
            res = 'NOT RUN'
        elif holes:
            res = 'HOLE'
        else:
            res = 'PASS'
        rows.append({'id': s['id'], 'section': sec['id'], 'status': s['status'], 'result': res,
                     'hit': n_hit, 'bins': len(want), 'holes': holes, 'failed': failed,
                     'tests': tests})
    return rows


# ---- Markdown ------------------------------------------------------------------------------------

def md_cell(v):
    if isinstance(v, list):
        v = '<br>'.join(str(x) for x in v)
    return str(v or '').replace('|', '\\|').replace('\n', ' ').strip()


def render(plan, bins, rows=None):
    res = {r['id']: r for r in rows or []}
    out = [f'# {plan["title"]}', '']
    out += [plan['intro'].rstrip(), '']
    out += ['## Builds', '', '| build | what it is | how it is selected |', '|---|---|---|']
    for b, d in plan['builds'].items():
        out.append(f'| `{b}` | {md_cell(d["what"])} | {md_cell(d["select"])} |')
    out += ['', '## How to read the tables', '', plan['legend'].rstrip(), '']
    tot = collections.Counter()
    for sec in plan['sections']:
        for s in sec['scenarios']:
            tot[s['status']] += 1
    nb = {m: len(v) for m, v in bins.items()}
    out += ['## Summary', '',
            f'{sum(tot.values())} scenarios: ' + ', '.join(f'{n} {k}' for k, n in sorted(tot.items())) + '. ' +
            'Coverage bins claimed: ' + ', '.join(f'{m} {n}' for m, n in nb.items()) + '.', '']
    out += ['| section | scenarios | covered | closed here | gap | pending |', '|---|---:|---:|---:|---:|---:|']
    for sec in plan['sections']:
        c = collections.Counter(s['status'] for s in sec['scenarios'])
        out.append(f'| [{sec["id"]}](#{sec["id"].lower()}) {sec["title"]} | {len(sec["scenarios"])} | '
                   f'{c["covered"]} | {c["closed"]} | {c["gap"]} | {c["pending"]} |')
    gaps = [(sec, s) for sec, s in scenarios(plan) if s['status'] in ('gap', 'closed', 'pending')]
    out += ['', '## Gaps', '', 'Closed by this plan\'s own work, still open, or waiting on an unmerged change.', '',
            '| id | scenario | status | why / what closed it |', '|---|---|---|---|']
    for sec, s in gaps:
        why = s.get('closed_by') if s['status'] == 'closed' else s.get('open') or s.get('note')
        out.append(f'| {s["id"]} | {md_cell(s["title"])} | {s["status"]} | {md_cell(why)} |')
    for sec in plan['sections']:
        out += ['', f'## {sec["id"]}', '', f'**{sec["title"]}**' +
                (f' (builds: {", ".join(sec.get("builds", []))})' if sec.get('builds') else ''), '']
        if sec.get('about'):
            out += [sec['about'].rstrip(), '']
        hdr = '| id | kind | scenario | stimulus | check | coverage | tests | status |'
        if rows:
            hdr += ' result |'
        out += [hdr, '|' + '---|' * (hdr.count('|') - 1)]
        for s in sec['scenarios']:
            cov = s.get('bins') and [f'`{p}`' for p in s['bins']] or (f'_{s.get("no_bins")}_' if s.get('no_bins') else '')
            st = s['status'] + (f': {s["open"]}' if s['status'] == 'gap' else '') + \
                (f' ({s["closed_by"]})' if s['status'] == 'closed' else '') + \
                (f'. Note: {s["note"]}' if s.get('note') else '')
            line = (f'| {s["id"]} | {s["kind"]} | {md_cell(s["title"])} | {md_cell(s["stimulus"])} | '
                    f'{md_cell(s["check"])} | {md_cell(cov)} | {md_cell([f"`{t}`" for t in s.get("tests", [])])} | '
                    f'{md_cell(st)} |')
            if rows:
                r = res.get(s['id'])
                line += f' {r["result"]} {r["hit"]}/{r["bins"]} |' if r else ' |'
            out.append(line)
    out += ['', '## Test reference forms', '']
    out += [f'- `{k}`: {v}' for k, v in plan['refs'].items()]
    return '\n'.join(out) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--plan', default=rel('dv', 'testplan.yaml'))
    ap.add_argument('--results', action='store_true', help='score against the results on disk')
    ap.add_argument('--strict', action='store_true', help='fail on holes / failures in covered scenarios')
    ap.add_argument('--md', help='write the plan as Markdown here')
    ap.add_argument('--json', help='write the scores here (with --results)')
    ap.add_argument('--show', default='', help='with --results: also list PASS (all) or NOT RUN (notrun) rows')
    a = ap.parse_args()
    import yaml
    plan = yaml.safe_load(open(a.plan))
    bins = model_bins(plan['models'])
    repo = Repo()
    errs, _ = check_plan(plan, bins, repo)
    n = sum(1 for _ in scenarios(plan))
    st = collections.Counter(s['status'] for _, s in scenarios(plan))
    print(f'plan: {n} scenarios ({", ".join(f"{v} {k}" for k, v in sorted(st.items()))}); '
          f'bins: {", ".join(f"{m} {len(v)}" for m, v in bins.items())}')
    for e in errs:
        print(f'  PLAN ERROR {e}')
    rows = None
    bad = []
    if a.results:
        hits, runs = load_hits(plan['results']['fcov'])
        xml = load_xml(plan['results']['xml'])
        print(f'results: coverage from {", ".join(sorted(hits)) or "nothing"} ({len(runs)} runs); '
              f'{len(xml)} cocotb test results')
        rows = score(plan, bins, repo, hits, xml, runs, plan['results'].get('make_runs'))
        cnt = collections.Counter(r['result'] for r in rows)
        print('scenarios: ' + ', '.join(f'{v} {k}' for k, v in sorted(cnt.items())))
        for r in rows:
            show = r['result'] in ('HOLE', 'FAIL') or a.show == 'all' or (a.show == 'notrun' and r['result'] == 'NOT RUN')
            if show:
                extra = ''
                if r['holes']:
                    extra += f' holes {r["holes"][:5]}{" ..." if len(r["holes"]) > 5 else ""}'
                if r['failed']:
                    extra += f' failed {r["failed"]}'
                print(f'  {r["result"]:7s} {r["id"]:14s} [{r["status"]}] bins {r["hit"]}/{r["bins"]}{extra}')
            if r['result'] in ('HOLE', 'FAIL') and r['status'] in ('covered', 'closed'):
                bad.append(r['id'])
        if a.json:
            with open(a.json, 'w') as f:
                json.dump(rows, f, indent=1)
    if a.md:
        with open(a.md, 'w') as f:
            f.write(render(plan, bins, rows))
        print(f'wrote {a.md}')
    if errs:
        return 1
    if a.strict and bad:
        print(f'STRICT: {len(bad)} covered scenarios with holes or failures: {bad}')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
