// Copyright 2026 strider_ws authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "strider_mission/mission_fsm.hpp"

namespace strider::mission {

MissionFsm::MissionFsm(const MissionFsmConfig& config) : config_(config) {}

void MissionFsm::reset() {
  state_ = MissionState::kIdle;
  state_enter_sec_ = 0.0;
  replan_count_ = 0;
  backup_active_ = false;
  backup_start_sec_ = 0.0;
  backups_used_ = 0;
}

void MissionFsm::transition_to(MissionState next, double now_sec) {
  if (state_ != next) {
    state_ = next;
    state_enter_sec_ = now_sec;
  }
}

MissionOutputs MissionFsm::step(const MissionInputs& in) {
  MissionOutputs out;
  const bool active_uncertainty = (in.consecutive_rejections >= config_.slip_rejection_threshold) ||
                                  (config_.fail_on_position_std_degraded && in.estimator_degraded);

  // Fresh goal always clears SAFE_STOP / IDLE and starts a new mission attempt
  if (in.new_goal && in.has_goal) {
    replan_count_ = 0;
    backup_active_ = false;
    backups_used_ = 0;
    transition_to(MissionState::kNavigating, in.now_sec);
    out = {state_, true, false, replan_count_, "Accepted new mission goal", false};
    return out;
  }

  switch (state_) {
    case MissionState::kIdle:
      if (in.has_goal) {
        replan_count_ = 0;
        transition_to(MissionState::kNavigating, in.now_sec);
        out = {state_, true, false, replan_count_, "Starting navigation"};
      } else {
        out = {state_, false, false, replan_count_, "Awaiting mission goal"};
      }
      break;

    case MissionState::kNavigating:
      if (!in.has_goal) {
        transition_to(MissionState::kIdle, in.now_sec);
        out = {state_, false, false, replan_count_, "No active goal"};
      } else if (in.distance_to_goal_m <= config_.goal_tolerance_m) {
        transition_to(MissionState::kIdle, in.now_sec);
        out = {state_, false, true, replan_count_, "Goal reached"};
      } else if (active_uncertainty) {
        transition_to(MissionState::kDegradedUncertainty, in.now_sec);
        out = {state_, false, false, replan_count_, "Active slip / estimator uncertainty"};
      } else if (in.path_blocked) {
        transition_to(MissionState::kWaitingObstacle, in.now_sec);
        out = {state_, false, false, replan_count_, "Obstacle blocking path; waiting"};
      } else {
        out = {state_, true, false, replan_count_, "Tracking safe path"};
      }
      break;

    case MissionState::kWaitingObstacle:
      if (active_uncertainty) {
        transition_to(MissionState::kDegradedUncertainty, in.now_sec);
        out = {state_, false, false, replan_count_, "Uncertainty spike while waiting"};
      } else if (!in.path_blocked) {
        transition_to(MissionState::kNavigating, in.now_sec);
        out = {state_, true, false, replan_count_, "Obstacle cleared; resuming"};
      } else if ((in.now_sec - state_enter_sec_) >= config_.wait_timeout_sec) {
        transition_to(MissionState::kReplanning, in.now_sec);
        ++replan_count_;
        out = {state_, false, false, replan_count_, "Wait timeout; requesting replan"};
      } else {
        out = {state_, false, false, replan_count_, "Waiting for dynamic obstacle"};
      }
      break;

    case MissionState::kReplanning:
      if (backup_active_ && active_uncertainty) {
        backup_active_ = false;
        transition_to(MissionState::kDegradedUncertainty, in.now_sec);
        out = {state_, false, false, replan_count_, "Uncertainty spike during backup", false};
      } else if (replan_count_ > config_.max_replans) {
        backup_active_ = false;
        transition_to(MissionState::kSafeStop, in.now_sec);
        out = {state_, false, false, replan_count_, "Max replans exceeded; SAFE_STOP", false};
      } else if (!in.path_blocked) {
        backup_active_ = false;
        backups_used_ = 0;
        transition_to(MissionState::kNavigating, in.now_sec);
        out = {state_, true, false, replan_count_, "Alternative path found", false};
      } else if (backup_active_) {
        if ((in.now_sec - backup_start_sec_) >= config_.backup_duration_sec) {
          backup_active_ = false;
          state_enter_sec_ = in.now_sec;
          out = {state_, false, false, replan_count_, "Backup complete; retrying replan", false};
        } else {
          out = {state_, false, false, replan_count_, "Backing up to clear blind spot", true};
        }
      } else if ((in.now_sec - state_enter_sec_) >= 1.0) {
        ++replan_count_;
        state_enter_sec_ = in.now_sec;
        if (replan_count_ > config_.max_replans) {
          transition_to(MissionState::kSafeStop, in.now_sec);
          out = {state_, false, false, replan_count_, "Unable to find path; SAFE_STOP", false};
        } else if (config_.enable_backup_recovery && backups_used_ < config_.max_backups &&
                   replan_count_ < config_.max_replans &&
                   replan_count_ >= config_.backup_trigger_replans &&
                   ((replan_count_ - config_.backup_trigger_replans) % 4 == 0)) {
          backup_active_ = true;
          backup_start_sec_ = in.now_sec;
          ++backups_used_;
          out = {state_, false, false, replan_count_, "Backing up to clear blind spot", true};
        } else {
          out = {state_, false, false, replan_count_, "Retrying global replan", false};
        }
      } else {
        out = {state_, false, false, replan_count_, "Replanning around obstacle", false};
      }
      break;

    case MissionState::kDegradedUncertainty:
      if (!active_uncertainty) {
        transition_to(MissionState::kNavigating, in.now_sec);
        out = {state_, true, false, replan_count_, "Estimator recovered; resuming"};
      } else if ((in.now_sec - state_enter_sec_) >= config_.degraded_timeout_sec) {
        transition_to(MissionState::kSafeStop, in.now_sec);
        out = {state_, false, false, replan_count_, "Prolonged uncertainty; SAFE_STOP"};
      } else {
        out = {state_, false, false, replan_count_, "Paused due to slip / uncertainty"};
      }
      break;

    case MissionState::kSafeStop:
    default:
      out = {MissionState::kSafeStop, false, false, replan_count_,
             "SAFE_STOP latched; send new goal to resume"};
      break;
  }

  return out;
}

}  // namespace strider::mission
