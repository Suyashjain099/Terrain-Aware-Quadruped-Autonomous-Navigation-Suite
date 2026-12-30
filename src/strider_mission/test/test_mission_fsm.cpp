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

#include <gtest/gtest.h>

using strider::mission::MissionFsm;
using strider::mission::MissionFsmConfig;
using strider::mission::MissionInputs;
using strider::mission::MissionState;

TEST(MissionFsmTest, CompletesHappyPathGoal) {
  MissionFsm fsm;
  auto out = fsm.step({0.0, false, false, 0.0, false, false, 0, false});
  EXPECT_EQ(out.state, MissionState::kIdle);
  EXPECT_FALSE(out.allow_motion);

  out = fsm.step({1.0, true, true, 5.0, false, false, 0, false});
  EXPECT_EQ(out.state, MissionState::kNavigating);
  EXPECT_TRUE(out.allow_motion);

  out = fsm.step({5.0, true, false, 0.2, false, false, 0, false});
  EXPECT_EQ(out.state, MissionState::kIdle);
  EXPECT_TRUE(out.goal_completed);
  EXPECT_FALSE(out.allow_motion);
}

TEST(MissionFsmTest, WaitsAndResumesWhenObstacleClears) {
  MissionFsmConfig cfg;
  cfg.wait_timeout_sec = 3.0;
  MissionFsm fsm(cfg);
  fsm.step({0.0, true, true, 5.0, false, false, 0, false});

  auto wait_out = fsm.step({1.0, true, false, 4.0, true, false, 0, false});
  EXPECT_EQ(wait_out.state, MissionState::kWaitingObstacle);
  EXPECT_FALSE(wait_out.allow_motion);

  auto resume_out = fsm.step({2.5, true, false, 4.0, false, false, 0, false});
  EXPECT_EQ(resume_out.state, MissionState::kNavigating);
  EXPECT_TRUE(resume_out.allow_motion);
}

TEST(MissionFsmTest, EscalatesPersistentObstacleToSafeStop) {
  MissionFsmConfig cfg;
  cfg.wait_timeout_sec = 1.0;
  cfg.max_replans = 2;
  MissionFsm fsm(cfg);
  fsm.step({0.0, true, true, 5.0, false, false, 0, false});

  fsm.step({1.0, true, false, 4.0, true, false, 0, false});            // -> WAITING
  auto r1 = fsm.step({2.5, true, false, 4.0, true, false, 0, false});  // -> REPLAN (1)
  EXPECT_EQ(r1.state, MissionState::kReplanning);
  fsm.step({3.6, true, false, 4.0, true, false, 0, false});              // retry (2)
  auto stop = fsm.step({4.7, true, false, 4.0, true, false, 0, false});  // > max -> SAFE_STOP
  EXPECT_EQ(stop.state, MissionState::kSafeStop);
  EXPECT_FALSE(stop.allow_motion);

  // Latched until a new goal arrives
  auto latched = fsm.step({6.0, true, false, 4.0, false, false, 0, false});
  EXPECT_EQ(latched.state, MissionState::kSafeStop);
  EXPECT_FALSE(latched.allow_motion);
}

TEST(MissionFsmTest, PausesOnSlipAndRecoversOrSafeStops) {
  MissionFsmConfig cfg;
  cfg.degraded_timeout_sec = 2.0;
  MissionFsm fsm(cfg);
  fsm.step({0.0, true, true, 5.0, false, false, 0, false});

  auto paused = fsm.step({1.0, true, false, 4.0, false, true, 4, true});
  EXPECT_EQ(paused.state, MissionState::kDegradedUncertainty);
  EXPECT_FALSE(paused.allow_motion);

  auto recovered = fsm.step({2.0, true, false, 4.0, false, false, 0, true});
  EXPECT_EQ(recovered.state, MissionState::kNavigating);
  EXPECT_TRUE(recovered.allow_motion);

  // Prolonged slip triggers SAFE_STOP
  fsm.step({3.0, true, false, 4.0, false, true, 5, true});
  auto stop = fsm.step({5.5, true, false, 4.0, false, true, 8, true});
  EXPECT_EQ(stop.state, MissionState::kSafeStop);
  EXPECT_FALSE(stop.allow_motion);
}

TEST(MissionFsmTest, RequestsBackupRecoveryDuringReplanning) {
  MissionFsmConfig cfg;
  cfg.wait_timeout_sec = 1.0;
  cfg.max_replans = 6;
  cfg.enable_backup_recovery = true;
  cfg.backup_duration_sec = 2.0;
  cfg.max_backups = 2;
  cfg.backup_trigger_replans = 2;
  MissionFsm fsm(cfg);
  fsm.step({0.0, true, true, 5.0, false, false, 0, false});

  fsm.step({1.0, true, false, 4.0, true, false, 0, false});             // -> WAITING
  auto r1 = fsm.step({2.2, true, false, 4.0, true, false, 0, false});   // -> REPLAN (1)
  EXPECT_EQ(r1.state, MissionState::kReplanning);
  EXPECT_FALSE(r1.request_backup);

  auto b1 = fsm.step({3.3, true, false, 4.0, true, false, 0, false});   // replan 2 -> backup!
  EXPECT_EQ(b1.state, MissionState::kReplanning);
  EXPECT_FALSE(b1.allow_motion);
  EXPECT_TRUE(b1.request_backup);

  // If blind spot clears mid-backup, immediately resume navigating
  auto cleared = fsm.step({4.0, true, false, 4.0, false, false, 0, false});
  EXPECT_EQ(cleared.state, MissionState::kNavigating);
  EXPECT_TRUE(cleared.allow_motion);
  EXPECT_FALSE(cleared.request_backup);

  // Persistent block completes backup timeout and stops reversing
  fsm.step({5.0, true, false, 4.0, true, false, 0, false});            // -> WAITING
  fsm.step({6.2, true, false, 4.0, true, false, 0, false});            // -> REPLAN (replan 3)
  fsm.step({7.3, true, false, 4.0, true, false, 0, false});            // replan 4
  fsm.step({8.4, true, false, 4.0, true, false, 0, false});            // replan 5
  auto b2 = fsm.step({9.5, true, false, 4.0, true, false, 0, false});  // replan 6? -> wait < max
  EXPECT_EQ(b2.state, MissionState::kReplanning);
  EXPECT_FALSE(b2.request_backup);  // replan_count == max_replans (6) -> no backup at final retry
}
