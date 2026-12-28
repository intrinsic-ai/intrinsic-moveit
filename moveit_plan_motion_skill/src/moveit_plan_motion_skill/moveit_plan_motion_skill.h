// Copyright 2026 Intrinsic Innovation LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MOVEIT_PLAN_MOTION_SKILL_H_
#define MOVEIT_PLAN_MOTION_SKILL_H_

#include <cstdint>
#include <memory>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/string_view.h"
#include "google/protobuf/message.h"
#include "intrinsic/skills/cc/skill_canceller.h"
#include "intrinsic/skills/cc/skill_interface.h"
#include "intrinsic/world/objects/object_world_client.h"
#include "intrinsic/world/proto/collision_settings.pb.h"
#include "moveit_plan_motion_skill.pb.h"
#include "moveit_planning_interfaces/action/plan_motion.hpp"

namespace ai::intrinsic::skills::moveit {

inline constexpr absl::string_view kSkillComponentId =
    "ai.intrinsic.moveit_plan_motion_skill";
inline constexpr uint32_t kCollisionErrorCode = 10201;
inline constexpr uint32_t kIkErrorCode = 10301;
inline constexpr uint32_t kLinearCartesianErrorCode = 10401;
inline constexpr uint32_t kJointLimitErrorCode = 10501;
inline constexpr uint32_t kPlanningErrorCode = 10601;
inline constexpr uint32_t kServiceUnavailableErrorCode = 10701;

// Translates CollisionSettings into PlanMotion.action exclusion fields.
// Rejects custom pairwise margins or global minimum_margin with Unimplemented.
absl::Status PopulateCollisionSettings(
    const intrinsic_proto::world::CollisionSettings& settings,
    moveit_planning_interfaces::action::PlanMotion::Goal& goal);

// Maps MoveIt error codes to structured absl::Status with ExtendedStatus code.
absl::Status MoveItErrorCodeToStatus(int32_t moveit_error_code,
                                     absl::string_view error_message,
                                     bool is_linear_motion);

// Converts a PlanMotion action result into MoveItPlanMotionResult.
absl::StatusOr<std::unique_ptr<MoveItPlanMotionResult>> BuildSkillResult(
    const moveit_planning_interfaces::action::PlanMotion::Result&
        action_result);

class MoveItPlanMotionSkill final : public ::intrinsic::skills::SkillInterface {
 public:
  static std::unique_ptr<::intrinsic::skills::SkillInterface> CreateSkill();

  absl::StatusOr<intrinsic_proto::skills::Footprint> GetFootprint(
      const ::intrinsic::skills::GetFootprintRequest& request,
      ::intrinsic::skills::GetFootprintContext& context) const override;

  absl::StatusOr<std::unique_ptr<google::protobuf::Message>> Preview(
      const ::intrinsic::skills::PreviewRequest& request,
      ::intrinsic::skills::PreviewContext& context) override;

  absl::StatusOr<std::unique_ptr<google::protobuf::Message>> Execute(
      const ::intrinsic::skills::ExecuteRequest& request,
      ::intrinsic::skills::ExecuteContext& context) override;

 private:
  absl::StatusOr<std::unique_ptr<google::protobuf::Message>> PlanImpl(
      const MoveItPlanMotionParams& params,
      ::intrinsic::world::ObjectWorldClient& object_world,
      ::intrinsic::skills::SkillCanceller& canceller);
};

}  // namespace ai::intrinsic::skills::moveit

#endif  // MOVEIT_PLAN_MOTION_SKILL_H_
