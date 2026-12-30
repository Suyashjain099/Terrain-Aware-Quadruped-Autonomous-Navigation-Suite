#!/usr/bin/env python3
# Copyright 2026 strider_ws authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Compute ATE/RPE/p99 metrics and generate a Markdown acceptance report."""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path


def compute_ate_rmse(est_xy, gt_xy):
    """Compute 2D Absolute Trajectory Error (ATE) RMSE in meters."""
    n = min(len(est_xy), len(gt_xy))
    if n == 0:
        return float('nan')
    sq = sum((ex - gx) ** 2 + (ey - gy) ** 2 for (ex, ey), (gx, gy) in zip(est_xy, gt_xy))
    return math.sqrt(sq / n)


def compute_rpe_rmse(est_xy, gt_xy, step=1):
    """Compute 2D Relative Pose Error (RPE) RMSE over fixed sample steps."""
    n = min(len(est_xy), len(gt_xy))
    if n <= step:
        return float('nan')
    err_sq = []
    for i in range(n - step):
        dex = est_xy[i + step][0] - est_xy[i][0]
        dey = est_xy[i + step][1] - est_xy[i][1]
        dgx = gt_xy[i + step][0] - gt_xy[i][0]
        dgy = gt_xy[i + step][1] - gt_xy[i][1]
        err_sq.append((dex - dgx) ** 2 + (dey - dgy) ** 2)
    return math.sqrt(sum(err_sq) / len(err_sq))


def compute_percentile(values, pct):
    """Compute linear percentile (0..100) without external dependencies."""
    if not values:
        return 0.0
    ordered = sorted(values)
    if len(ordered) == 1:
        return float(ordered[0])
    rank = (pct / 100.0) * (len(ordered) - 1)
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    frac = rank - lo
    return float(ordered[lo] + frac * (ordered[hi] - ordered[lo]))


def render_markdown_report(results):
    """Render structured scenario results list into a Markdown benchmark report."""
    total = len(results)
    passed = sum(1 for r in results if r.get('passed', False))
    success_rate = (100.0 * passed / total) if total > 0 else 0.0
    ts = datetime.now(timezone.utc).strftime('%Y-%m-%d %H:%M UTC')

    lines = [
        '# strider_ws — Automated Acceptance Benchmark Report',
        '',
        f'- **Generated:** {ts}',
        f'- **Overall Pass Rate:** **{passed}/{total} ({success_rate:.1f}%)**',
        '- **Evaluation Note:** Ground truth (`/ground_truth/odom`) is used strictly '
        'for post-run ATE/RPE scoring and is never fed to the estimator or planner.',
        '',
        '| Scenario | Status | Final Dist (m) | ATE RMSE (m) | RPE RMSE (m) | '
        'p99 Latency (ms) | Mean Roughness (m) | Slip Rejects | Notes |',
        '|---|---|---:|---:|---:|---:|---:|---:|---|',
    ]

    for r in results:
        status = 'PASS' if r.get('passed', False) else 'FAIL'
        lines.append(
            f"| `{r['name']}` | **{status}** | "
            f"{r.get('final_dist_m', 0.0):.2f} | "
            f"{r.get('ate_rmse_m', 0.0):.3f} | "
            f"{r.get('rpe_rmse_m', 0.0):.3f} | "
            f"{r.get('p99_latency_ms', 0.0):.2f} | "
            f"{r.get('mean_roughness_m', 0.0):.4f} | "
            f"{r.get('slip_rejections', 0)} | "
            f"{r.get('note', '')} |"
        )

    lines.extend([
        '',
        '## Pass Criteria',
        '- Navigation scenarios: reach within scenario tolerance (or make bounded safe progress '
        'without collision/runaway).',
        '- `slip_fault`: ESKF actively rejects injected slip outliers (`slip_rejections > 0`) '
        'while keeping ATE RMSE bounded (`< 1.5 m`).',
        '- Planning latency: `p99 < 50 ms` on CPU.',
    ])
    return '\n'.join(lines) + '\n'


def main():
    """CLI entrypoint for converting acceptance JSON metrics into Markdown."""
    parser = argparse.ArgumentParser(description='Generate Markdown acceptance test report.')
    parser.add_argument('--input', required=True, help='Path to acceptance JSON results file.')
    parser.add_argument('--output', required=True, help='Path to output Markdown report.')
    args = parser.parse_args()

    data = json.loads(Path(args.input).read_text(encoding='utf-8'))
    md = render_markdown_report(data['scenarios'])
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(md, encoding='utf-8')
    print(f'Wrote acceptance report to {out_path}')


if __name__ == '__main__':
    main()
