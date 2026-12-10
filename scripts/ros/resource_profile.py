"""Read-only CPU, GPU and RTF sampling for one running simulation session."""
import argparse
import json
from pathlib import Path
import statistics
import subprocess
import time

from performance_probe import snapshot, compare, latest_alignment


def gpu():
    result = subprocess.run(['nvidia-smi', '--query-gpu=name,utilization.gpu,memory.used,memory.total,power.draw',
        '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=4.)
    if result.returncode:
        return dict(error=result.stderr.strip())
    values = [v.strip() for v in result.stdout.splitlines()[0].split(',')]
    def number(value):
        try:
            return float(value)
        except ValueError:
            return None
    return dict(name=values[0], utilization_percent=number(values[1]),
        used_mib=number(values[2]), total_mib=number(values[3]), power_w=number(values[4]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session', type=Path, required=True)
    p.add_argument('--duration', type=float, default=30.)
    p.add_argument('--domain', type=int, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    if not 1 <= a.duration <= 300:
        p.error('duration must be 1..300 wall seconds')
    before = snapshot(a.domain)
    start_sim = latest_alignment(a.session).get('sim_time')
    started = time.monotonic()
    samples = []
    while time.monotonic()-started < a.duration:
        stamp = time.monotonic()
        samples.append(dict(wall_elapsed_s=stamp-started, gpu=gpu()))
        time.sleep(max(0., 1.-(time.monotonic()-stamp)))
    elapsed = time.monotonic()-started
    rows = compare(before, snapshot(a.domain), elapsed)
    end_sim = latest_alignment(a.session).get('sim_time')
    summary = {}
    for key in ('utilization_percent', 'used_mib', 'power_w'):
        values = [s['gpu'].get(key) for s in samples if s['gpu'].get(key) is not None]
        if values:
            summary[key] = dict(mean=statistics.mean(values), max=max(values), min=min(values))
    result = dict(session=str(a.session), domain=a.domain, sample_wall_s=elapsed,
        rtf=(end_sim-start_sim)/elapsed if start_sim is not None and end_sim is not None else None,
        total_cpu_percent=sum(r['cpu_percent'] for r in rows),
        process_rss_sum_mib=sum(r['rss_mib'] for r in rows), gpu=summary, processes=rows, samples=samples,
        note='100% CPU=one logical core; RSS sums double-count shared pages. GPU values cover entire GPU including LLM/other users. GPU utilization is busy-time, not FLOPS utilization.')
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(result, indent=2))
    print(json.dumps({k:v for k,v in result.items() if k not in ('processes', 'samples')}, indent=2))


if __name__ == '__main__':
    main()
