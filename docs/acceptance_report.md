# strider_ws — Automated Acceptance Benchmark Report

- **Generated:** 2026-12-28 18:41 UTC
- **Overall Pass Rate:** **1/5 (20.0%)**
- **Evaluation Note:** Ground truth (`/ground_truth/odom`) is used strictly for post-run ATE/RPE scoring and is never fed to the estimator or planner.

| Scenario | Status | Final Dist (m) | ATE RMSE (m) | RPE RMSE (m) | p99 Latency (ms) | Mean Roughness (m) | Slip Rejects | Notes |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `flat_corridor` | **PASS** | 0.64 | 0.149 | 0.017 | 0.84 | 0.0270 | 1 | Reached goal |
| `cluttered_debris` | **FAIL** | 5.15 | 0.171 | 0.008 | 2.12 | 0.0306 | 31 | final gt=(1.1,-0.0) |
| `ramp_approach` | **FAIL** | 7.25 | 0.157 | 0.005 | 1.84 | 0.0374 | 33 | final gt=(1.1,0.1) |
| `slip_fault` | **FAIL** | 2.19 | 47.930 | 1.895 | 2.20 | 0.0249 | 833 | final gt=(1.3,0.0), slip_rejects=833 |
| `moving_obstacle` | **FAIL** | 7.34 | 0.156 | 0.005 | 2.98 | 0.0442 | 1 | final gt=(0.7,-0.0) |

## Pass Criteria
- Navigation scenarios: reach within scenario tolerance (or make bounded safe progress without collision/runaway).
- `slip_fault`: ESKF actively rejects injected slip outliers (`slip_rejections > 0`) while keeping ATE RMSE bounded (`< 1.5 m`).
- Planning latency: `p99 < 50 ms` on CPU.
