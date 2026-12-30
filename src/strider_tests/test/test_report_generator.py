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

"""Unit tests for acceptance report metrics computation."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from generate_report import (  # noqa: E402
    compute_ate_rmse,
    compute_percentile,
    compute_rpe_rmse,
    render_markdown_report,
)


def test_ate_and_rpe():
    """Verify ATE and RPE match analytic values."""
    gt = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    est = [(0.0, 0.1), (1.0, 0.1), (2.0, 0.1)]
    assert math.isclose(compute_ate_rmse(est, gt), 0.1, rel_tol=1e-6)
    assert math.isclose(compute_rpe_rmse(est, gt, step=1), 0.0, abs_tol=1e-9)


def test_percentile():
    """Verify percentile interpolation."""
    vals = [1.0, 2.0, 3.0, 4.0, 5.0]
    assert math.isclose(compute_percentile(vals, 50.0), 3.0)
    assert compute_percentile(vals, 99.0) > 4.9


def test_markdown_report_contains_summary():
    """Verify generated report includes pass rate and scenario row."""
    md = render_markdown_report([
        {
            'name': 'flat_corridor',
            'passed': True,
            'final_dist_m': 0.25,
            'ate_rmse_m': 0.12,
            'rpe_rmse_m': 0.03,
            'p99_latency_ms': 1.8,
            'mean_roughness_m': 0.004,
            'slip_rejections': 0,
            'note': 'Reached goal',
        }
    ])
    assert '1/1 (100.0%)' in md
    assert '`flat_corridor`' in md
    assert '**PASS**' in md
