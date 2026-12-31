# strider_ws — Automated Acceptance Benchmark Report

- **Generated:** 2026-12-31 06:04 UTC
- **Overall Pass Rate:** **6/6 (100.0%)**
- **Evaluation Note:** Ground truth (`/ground_truth/odom`) is used strictly for post-run ATE/RPE scoring and is never fed to the estimator or planner.

| Scenario | Status | Final Dist (m) | ATE RMSE (m) | RPE RMSE (m) | p99 Latency (ms) | Mean Roughness (m) | Slip Rejects | Notes |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `flat_corridor` | **PASS** | 0.64 | 0.016 | 0.006 | 2.63 | 0.0056 | 1 | Reached goal |
| `cluttered_debris` | **PASS** | 0.99 | 0.018 | 0.007 | 3.96 | 0.0060 | 1 | Reached goal |
| `ramp_approach` | **PASS** | 1.24 | 0.025 | 0.008 | 5.56 | 0.0063 | 1 | Reached goal |
| `slip_fault` | **PASS** | 1.15 | 0.821 | 0.031 | 1.48 | 0.0079 | 69 | final gt=(2.3,0.0), slip_rejects=69 |
| `moving_obstacle` | **PASS** | 1.49 | 0.019 | 0.007 | 4.25 | 0.0060 | 1 | Reached goal |
| `platform_cliff_exit` | **PASS** | 0.84 | 0.116 | 0.007 | 4.20 | 0.0069 | 1 | Reached goal, ramp_down=True, cliff_fall=False |

## Pass Criteria
- Navigation scenarios: reach within scenario tolerance (or make bounded safe progress without collision/runaway).
- `slip_fault`: ESKF actively rejects injected slip outliers (`slip_rejections > 0`) while keeping ATE RMSE bounded (`< 1.5 m`).
- Planning latency: `p99 < 50 ms` on CPU.
