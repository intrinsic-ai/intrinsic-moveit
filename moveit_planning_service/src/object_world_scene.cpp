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

#include <eigen_stl_containers/eigen_stl_vector_container.h>
#include <geometric_shapes/shapes.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <future>
#include <geometry_msgs/msg/pose.hpp>
#include <limits>
#include <memory>
#include <moveit/collision_detection/allvalid/collision_detector_allocator_allvalid.hpp>
#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "absl/container/flat_hash_map.h"
#include "absl/container/flat_hash_set.h"
#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/match.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/str_split.h"
#include "absl/strings/string_view.h"
#include "absl/strings/strip.h"
#include "grpcpp/client_context.h"
#include "grpcpp/support/status.h"
#include "intrinsic/math/pose3.h"
#include "intrinsic/math/proto_conversion.h"
#include "intrinsic/world/objects/kinematic_object.h"
#include "intrinsic/world/objects/object_entity_filter.h"
#include "intrinsic/world/objects/object_world_ids.h"
#include "intrinsic/world/objects/world_object.h"
#include "moveit_planning_service/motion_planning_pipeline.hpp"

namespace moveit_planning_service {

using ::intrinsic::world::KinematicObject;
using ::moveit::core::RobotModelConstPtr;
using ::moveit::core::RobotState;
using ::moveit_msgs::msg::JointConstraint;

namespace {

constexpr std::chrono::seconds kObjectWorldRpcTimeout(10);
constexpr double kDefaultDenseValidationStepRad = 0.02;

absl::Status ValidateTrajectorySegment(
    const planning_scene::PlanningScene& scene,
    const moveit::core::RobotState& wp_a, const moveit::core::RobotState& wp_b,
    const moveit::core::JointModelGroup* arm_jmg, double step_rad,
    std::size_t seg_idx, const std::atomic<bool>& cancel_requested,
    moveit::core::RobotState& interp_state,
    const std::function<std::string(const moveit::core::RobotState&)>&
        format_pairs,
    int32_t& out_moveit_code) {
  const std::string& group_name = arm_jmg->getName();
  const double max_delta = MotionPlanningPipeline::MaxStateJointDelta(
      wp_a, wp_b, arm_jmg->getVariableIndexList());
  const std::size_t substeps = std::max<std::size_t>(
      1, static_cast<std::size_t>(std::ceil(max_delta / step_rad)));
  for (std::size_t s = 1; s <= substeps; ++s) {
    if (cancel_requested.load()) {
      out_moveit_code = moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
      return absl::CancelledError("Dense path validation canceled.");
    }
    if (s == substeps) {
      interp_state = wp_b;
    } else {
      const double alpha =
          static_cast<double>(s) / static_cast<double>(substeps);
      wp_a.interpolate(wp_b, alpha, interp_state, arm_jmg);
    }
    interp_state.update();
    if (!scene.isStateValid(interp_state, group_name)) {
      const std::string pairs = format_pairs(interp_state);
      out_moveit_code = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      return absl::InternalError(
          pairs.empty()
              ? absl::StrFormat(
                    "Dense path validation failed between waypoints %zu and "
                    "%zu.",
                    seg_idx, seg_idx + 1)
              : absl::StrFormat(
                    "Dense path validation collision between waypoints %zu and "
                    "%zu: %s",
                    seg_idx, seg_idx + 1, pairs));
    }
  }
  return absl::OkStatus();
}

absl::Status GrpcStatusToAbsl(const grpc::Status& status) {
  if (status.ok()) {
    return absl::OkStatus();
  }
  return absl::Status(static_cast<absl::StatusCode>(status.error_code()),
                      status.error_message());
}

Eigen::Isometry3d Pose3dToIsometry(const intrinsic::Pose3d& pose) {
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.translation() = pose.translation();
  iso.linear() = pose.rotationMatrix();
  return iso;
}

absl::StatusOr<intrinsic_proto::world::Object> CallGetObject(
    MotionPlanningPipeline::ObjectWorldStub& stub, const std::string& world_id,
    const intrinsic_proto::world::ObjectReference& ref) {
  grpc::ClientContext ctx;
  ctx.set_deadline(std::chrono::system_clock::now() + kObjectWorldRpcTimeout);
  intrinsic_proto::world::GetObjectRequest req;
  req.set_world_id(world_id);
  *req.mutable_object() = ref;
  req.set_view(intrinsic_proto::world::ObjectView::FULL);
  intrinsic_proto::world::Object resp;
  const grpc::Status rpc_status = stub.GetObject(&ctx, req, &resp);
  if (!rpc_status.ok()) {
    return GrpcStatusToAbsl(rpc_status);
  }
  return resp;
}

absl::StatusOr<intrinsic_proto::world::ListObjectsResponse> CallListObjects(
    MotionPlanningPipeline::ObjectWorldStub& stub,
    const std::string& world_id) {
  grpc::ClientContext ctx;
  ctx.set_deadline(std::chrono::system_clock::now() + kObjectWorldRpcTimeout);
  intrinsic_proto::world::ListObjectsRequest req;
  req.set_world_id(world_id);
  req.set_view(intrinsic_proto::world::ObjectView::FULL);
  intrinsic_proto::world::ListObjectsResponse resp;
  const grpc::Status rpc_status = stub.ListObjects(&ctx, req, &resp);
  if (!rpc_status.ok()) {
    return GrpcStatusToAbsl(rpc_status);
  }
  return resp;
}

absl::StatusOr<intrinsic::Pose3d> CallGetTransform(
    MotionPlanningPipeline::ObjectWorldStub& stub, const std::string& world_id,
    const std::string& node_a_id, const std::string& node_b_id,
    const intrinsic::world::ObjectEntityFilter& node_b_filter) {
  grpc::ClientContext ctx;
  ctx.set_deadline(std::chrono::system_clock::now() + kObjectWorldRpcTimeout);
  intrinsic_proto::world::GetTransformRequest req;
  req.set_world_id(world_id);
  req.mutable_node_a()->set_id(node_a_id);
  req.mutable_node_b()->set_id(node_b_id);
  *req.mutable_node_b_filter() = node_b_filter.ToProto();
  intrinsic_proto::world::GetTransformResponse resp;
  const grpc::Status rpc_status = stub.GetTransform(&ctx, req, &resp);
  if (!rpc_status.ok()) {
    return GrpcStatusToAbsl(rpc_status);
  }
  return intrinsic_proto::FromProto(resp.a_t_b());
}

absl::StatusOr<Eigen::Isometry3d> ParseGeometricTransform(
    const intrinsic_proto::geometry::v1::GeometricTransform& tf_proto) {
  if (!tf_proto.has_matrix4d()) {
    return Eigen::Isometry3d::Identity();
  }
  const absl::StatusOr<intrinsic::eigenmath::MatrixXd> mat =
      intrinsic_proto::FromProto(tf_proto.matrix4d());
  if (!mat.ok() || mat->rows() != 4 || mat->cols() != 4) {
    return absl::InvalidArgumentError(
        "GeometricTransform matrix4d is invalid or not 4x4.");
  }
  const Eigen::Matrix4d mat4 = *mat;
  Eigen::Isometry3d raw_iso(mat4);
  Eigen::Quaterniond q(raw_iso.linear());
  if (q.squaredNorm() > 1e-12) {
    q.normalize();
    raw_iso.linear() = q.toRotationMatrix();
  }
  return raw_iso;
}

absl::StatusOr<shapes::ShapeConstPtr> BuildInlinePrimitiveShape(
    const intrinsic_proto::geometry::v1::PrimitiveShape& shape) {
  if (shape.has_box()) {
    return std::make_shared<const shapes::Box>(
        shape.box().size().x(), shape.box().size().y(), shape.box().size().z());
  }
  if (shape.has_cylinder()) {
    // shapes::Cylinder takes (radius, length) in geometric_shapes/shapes.h.
    return std::make_shared<const shapes::Cylinder>(shape.cylinder().radius(),
                                                    shape.cylinder().length());
  }
  if (shape.has_sphere()) {
    return std::make_shared<const shapes::Sphere>(shape.sphere().radius());
  }
  if (shape.has_capsule()) {
    // Pad cylinder length by 2*radius to conservatively enclose capsule
    // hemispherical endcaps.
    return std::make_shared<const shapes::Cylinder>(
        shape.capsule().radius(),
        shape.capsule().length() + 2.0 * shape.capsule().radius());
  }
  return absl::UnimplementedError(
      "Unsupported inline primitive shape in collision geometry.");
}

absl::Status AppendInlinePrimitiveShapes(
    const intrinsic_proto::geometry::v1::Geometry& geometry,
    const Eigen::Isometry3d& shape_pose,
    std::vector<shapes::ShapeConstPtr>& shapes,
    EigenSTL::vector_Isometry3d& shape_poses) {
  if (!geometry.inline_geometry_data().exact_geometry().has_primitive_set()) {
    return absl::InvalidArgumentError(
        "Inline collision geometry lacks exact_geometry.primitive_set.");
  }
  const auto& primitive_set =
      geometry.inline_geometry_data().exact_geometry().primitive_set();
  for (const auto& transformed_primitive : primitive_set.primitives()) {
    if (!transformed_primitive.has_shape()) {
      return absl::InvalidArgumentError(
          "TransformedPrimitiveShape is missing shape field.");
    }
    Eigen::Isometry3d prim_rel_pose = Eigen::Isometry3d::Identity();
    if (transformed_primitive.has_ref_t_shape()) {
      const absl::StatusOr<Eigen::Isometry3d> tf =
          ParseGeometricTransform(transformed_primitive.ref_t_shape());
      if (!tf.ok()) {
        return tf.status();
      }
      prim_rel_pose = *tf;
    }
    absl::StatusOr<shapes::ShapeConstPtr> built =
        BuildInlinePrimitiveShape(transformed_primitive.shape());
    if (!built.ok()) {
      return built.status();
    }
    shapes.push_back(std::move(*built));
    shape_poses.push_back(shape_pose * prim_rel_pose);
  }
  return absl::OkStatus();
}

bool IsDescendantOf(
    const std::string& object_id, const std::string& ancestor_id,
    const absl::flat_hash_map<std::string, std::string>& parent_by_id) {
  std::string current = object_id;
  for (int depth = 0; depth < 64; ++depth) {
    auto it = parent_by_id.find(current);
    if (it == parent_by_id.end() || it->second.empty()) {
      return false;
    }
    if (it->second == ancestor_id) {
      return true;
    }
    current = it->second;
  }
  return false;
}

void AddGroupLinksToSet(const RobotModelConstPtr& robot_model,
                        const std::string& group,
                        std::unordered_set<std::string>& expanded) {
  if (!robot_model || !robot_model->hasJointModelGroup(group)) {
    return;
  }
  if (const auto* jmg = robot_model->getJointModelGroup(group)) {
    for (const auto& link : jmg->getLinkModelNames()) {
      expanded.insert(link);
    }
  }
}

void ExpandModelCollisionEntries(const std::string& name,
                                 const RobotModelConstPtr& robot_model,
                                 const CollisionAliasNames& aliases,
                                 std::unordered_set<std::string>& expanded) {
  if (!robot_model) {
    return;
  }
  if (robot_model->hasLinkModel(name)) {
    expanded.insert(name);
  }
  if (robot_model->hasJointModelGroup(name)) {
    AddGroupLinksToSet(robot_model, name, expanded);
  }
  if (name == aliases.robot_object_name) {
    AddGroupLinksToSet(robot_model, aliases.arm_group_name, expanded);
  }
}

void ExpandSceneCollisionEntries(const std::string& name,
                                 const planning_scene::PlanningScene& scene,
                                 std::unordered_set<std::string>& expanded) {
  const std::string prefix = name + "/";
  for (const auto& id : scene.getWorld()->getObjectIds()) {
    if (id == name || absl::StartsWith(id, prefix)) {
      expanded.insert(id);
    }
  }
  std::vector<const moveit::core::AttachedBody*> attached_bodies;
  scene.getCurrentState().getAttachedBodies(attached_bodies);
  for (const auto* body : attached_bodies) {
    const std::string& id = body->getName();
    if (id == name || absl::StartsWith(id, prefix)) {
      expanded.insert(id);
    }
  }
}

absl::Status ApplyStartJointPositions(
    const moveit::core::RobotModelConstPtr& robot_model,
    const std::vector<std::string>& canonical_joint_names,
    const std::vector<double>& start_vec,
    planning_scene::PlanningScene& scene) {
  if (start_vec.size() != canonical_joint_names.size()) {
    return absl::InvalidArgumentError(
        absl::StrFormat("Expected %zu start joints, got %zu.",
                        canonical_joint_names.size(), start_vec.size()));
  }
  moveit::core::RobotState start_state(robot_model);
  start_state.setToDefaultValues();
  for (std::size_t i = 0; i < canonical_joint_names.size(); ++i) {
    if (!std::isfinite(start_vec[i])) {
      return absl::InvalidArgumentError(
          absl::StrFormat("start_joint_positions[%zu] is non-finite.", i));
    }
    start_state.setJointPositions(canonical_joint_names[i], &start_vec[i]);
  }
  start_state.update();
  scene.setCurrentState(start_state);
  return absl::OkStatus();
}

absl::Status BuildEntityCollisionShapes(
    const intrinsic_proto::world::GeometryComponent::GeometrySet& geom_set,
    const std::string& object_id,
    const std::shared_ptr<MoveitSceneSynchronizer>& scene_synchronizer,
    std::vector<shapes::ShapeConstPtr>& shapes,
    EigenSTL::vector_Isometry3d& shape_poses) {
  for (const auto& [inner_name, transformed_geom] :
       geom_set.named_geometries()) {
    const absl::StatusOr<Eigen::Isometry3d> rel_pose =
        ParseGeometricTransform(transformed_geom.ref_t_shape());
    if (!rel_pose.ok()) {
      return absl::InvalidArgumentError(
          absl::StrCat("Invalid ref_t_shape transform for collision entity '",
                       object_id, "': ", rel_pose.status().message()));
    }
    const auto& geom = transformed_geom.geometry();
    if (geom.has_geo_ref()) {
      if (!scene_synchronizer) {
        return absl::FailedPreconditionError(absl::StrCat(
            "MoveitSceneSynchronizer unavailable to fetch collision mesh for '",
            object_id, "'."));
      }
      absl::StatusOr<shapes::ShapeConstPtr> shape =
          scene_synchronizer->getOrFetchCollisionShape(
              geom.geo_ref().exact_geometry_ref(),
              geom.geo_ref().renderable_ref());
      if (!shape.ok()) {
        return absl::InternalError(
            absl::StrCat("Failed to fetch collision mesh for '", object_id,
                         "': ", shape.status().message()));
      }
      shapes.push_back(std::move(*shape));
      shape_poses.push_back(*rel_pose);
    } else {
      const absl::Status prim_status =
          AppendInlinePrimitiveShapes(geom, *rel_pose, shapes, shape_poses);
      if (!prim_status.ok()) {
        return absl::InternalError(
            absl::StrCat("Failed to build inline collision primitive for '",
                         object_id, "': ", prim_status.message()));
      }
    }
  }
  return absl::OkStatus();
}

struct ObjectWorldPopulationContext {
  MotionPlanningPipeline::ObjectWorldStub* stub = nullptr;
  std::string world_id;
  std::string root_id;
  absl::StatusOr<intrinsic::world::Frame> flange =
      absl::NotFoundError("uninitialized");
  std::vector<std::string> hand_touch_links;
  std::shared_ptr<MoveitSceneSynchronizer> scene_synchronizer;
  Eigen::Isometry3d base_link_t_root = Eigen::Isometry3d::Identity();
  planning_scene::PlanningScene* scene = nullptr;
  std::unordered_map<std::string, std::string>* id_to_scene_names = nullptr;
};

absl::Status InsertEntityIntoScene(
    const ObjectWorldPopulationContext& ctx,
    const intrinsic_proto::world::Object& obj_proto,
    const intrinsic_proto::world::Entity& entity, const std::string& short_name,
    bool attached_to_robot, bool& attached_any) {
  if (!entity.has_geometry_component()) {
    return absl::OkStatus();
  }
  const auto& named_geoms = entity.geometry_component().named_geometries();
  auto geom_it = named_geoms.find("Intrinsic_Collision");
  if (geom_it == named_geoms.end()) {
    return absl::OkStatus();
  }

  const std::string object_id =
      absl::StrFormat("%s/%s", short_name, entity.name());
  (*ctx.id_to_scene_names)[entity.id()] = object_id;
  std::vector<shapes::ShapeConstPtr> shapes;
  EigenSTL::vector_Isometry3d shape_poses;
  const absl::Status shape_status = BuildEntityCollisionShapes(
      geom_it->second, object_id, ctx.scene_synchronizer, shapes, shape_poses);
  if (!shape_status.ok()) {
    return shape_status;
  }
  if (shapes.empty()) {
    if (geom_it->second.named_geometries().empty()) {
      return absl::OkStatus();
    }
    return absl::InternalError(
        absl::StrCat("Collision component 'Intrinsic_Collision' on '",
                     object_id, "' produced zero shapes."));
  }

  intrinsic::world::ObjectEntityFilter entity_filter;
  entity_filter.IncludeEntityId(intrinsic::ObjectWorldResourceId(entity.id()));

  if (attached_to_robot) {
    if (!ctx.flange.ok()) {
      return absl::FailedPreconditionError(
          absl::StrCat("Cannot attach carried object '", object_id,
                       "': robot flange frame unavailable: ",
                       ctx.flange.status().message()));
    }
    const absl::StatusOr<intrinsic::Pose3d> flange_t_entity =
        CallGetTransform(*ctx.stub, ctx.world_id, ctx.flange->Id().value(),
                         obj_proto.id(), entity_filter);
    if (!flange_t_entity.ok()) {
      return absl::InternalError(
          absl::StrCat("Failed to query flange transform for attached object '",
                       object_id, "': ", flange_t_entity.status().message()));
    }
    ctx.scene->getCurrentStateNonConst().attachBody(
        object_id, Pose3dToIsometry(*flange_t_entity), shapes, shape_poses,
        ctx.hand_touch_links, "flange");
    attached_any = true;
    return absl::OkStatus();
  }

  const absl::StatusOr<intrinsic::Pose3d> root_t_entity = CallGetTransform(
      *ctx.stub, ctx.world_id, ctx.root_id, obj_proto.id(), entity_filter);
  if (!root_t_entity.ok()) {
    return absl::InternalError(
        absl::StrCat("Failed to query root transform for obstacle '", object_id,
                     "': ", root_t_entity.status().message()));
  }
  const Eigen::Isometry3d base_link_t_entity =
      ctx.base_link_t_root * Pose3dToIsometry(*root_t_entity);
  ctx.scene->getWorldNonConst()->addToObject(object_id, base_link_t_entity,
                                             shapes, shape_poses);
  return absl::OkStatus();
}

absl::Status PopulateWorldObjectsIntoScene(
    const ObjectWorldPopulationContext& ctx,
    const intrinsic_proto::world::ListObjectsResponse& objects_resp,
    const std::string& robot_id,
    const std::vector<std::string>& strip_tf_prefixes,
    const std::vector<std::string>& excluded_collision_namespaces) {
  absl::flat_hash_map<std::string, std::string> parent_by_id;
  for (const auto& obj : objects_resp.objects()) {
    parent_by_id.emplace(obj.id(), obj.parent().id());
  }
  absl::flat_hash_set<std::string> excluded_ns(
      excluded_collision_namespaces.begin(),
      excluded_collision_namespaces.end());

  bool attached_any = false;
  for (const auto& obj : objects_resp.objects()) {
    if (obj.name().empty() || obj.id() == robot_id) {
      continue;
    }
    const std::string stripped =
        MoveitSceneSynchronizer::StripTfPrefixes(obj.name(), strip_tf_prefixes);
    const std::vector<absl::string_view> parts = absl::StrSplit(stripped, '/');
    const std::string short_name(parts.back());
    (*ctx.id_to_scene_names)[obj.id()] = short_name;
    if (excluded_ns.contains(short_name)) {
      continue;
    }

    const bool attached_to_robot =
        IsDescendantOf(obj.id(), robot_id, parent_by_id);
    for (const auto& [entity_key, entity] : obj.entities()) {
      const absl::Status entity_status = InsertEntityIntoScene(
          ctx, obj, entity, short_name, attached_to_robot, attached_any);
      if (!entity_status.ok()) {
        return entity_status;
      }
    }
  }
  if (attached_any) {
    ctx.scene->getCurrentStateNonConst().update();
  }
  return absl::OkStatus();
}

absl::StatusOr<WorldJointPositionLimits> ExtractWorldApplicationLimits(
    const KinematicObject& robot_ko, std::size_t expected_dof) {
  const intrinsic::JointLimitsXd& app_limits =
      robot_ko.JointApplicationLimits();
  const std::size_t min_n =
      static_cast<std::size_t>(app_limits.min_position.size());
  const std::size_t max_n =
      static_cast<std::size_t>(app_limits.max_position.size());
  if (min_n == 0 && max_n == 0) {
    return WorldJointPositionLimits{};
  }
  if (min_n != expected_dof || max_n != expected_dof) {
    return absl::InvalidArgumentError(absl::StrFormat(
        "ObjectWorld joint_application_limits size mismatch (min=%zu, max=%zu, "
        "expected=%zu).",
        min_n, max_n, expected_dof));
  }
  std::vector<double> min_pos(expected_dof);
  std::vector<double> max_pos(expected_dof);
  for (std::size_t i = 0; i < expected_dof; ++i) {
    const double lo = app_limits.min_position[i];
    const double hi = app_limits.max_position[i];
    if (std::isnan(lo) || std::isnan(hi) || lo > hi) {
      return absl::InvalidArgumentError(absl::StrFormat(
          "ObjectWorld joint_application_limits invalid on joint %zu "
          "[%.6f, %.6f].",
          i, lo, hi));
    }
    min_pos[i] = lo;
    max_pos[i] = hi;
  }
  return WorldJointPositionLimits{std::move(min_pos), std::move(max_pos)};
}

std::optional<JointConstraint> BuildTightenedJointConstraint(
    const RobotModelConstPtr& robot_model, const std::string& joint_name,
    double world_lo, double world_hi) {
  if (!robot_model->hasJointModel(joint_name)) {
    return std::nullopt;
  }
  const auto* jm = robot_model->getJointModel(joint_name);
  if (jm == nullptr || jm->getVariableCount() != 1) {
    return std::nullopt;
  }
  const auto& bounds = jm->getVariableBounds(joint_name);
  const double model_lo = bounds.position_bounded_
                              ? bounds.min_position_
                              : -std::numeric_limits<double>::infinity();
  const double model_hi = bounds.position_bounded_
                              ? bounds.max_position_
                              : std::numeric_limits<double>::infinity();
  const double eff_lo = std::max(model_lo, world_lo);
  const double eff_hi = std::min(model_hi, world_hi);
  constexpr double kTightenEps = 1e-6;
  const bool tightens = (world_lo > model_lo + kTightenEps) ||
                        (world_hi < model_hi - kTightenEps);
  if (!tightens || !std::isfinite(eff_lo) || !std::isfinite(eff_hi) ||
      eff_lo > eff_hi) {
    return std::nullopt;
  }
  JointConstraint jc;
  jc.joint_name = joint_name;
  jc.position = 0.5 * (eff_lo + eff_hi);
  const double half_span = 0.5 * (eff_hi - eff_lo);
  jc.tolerance_above = half_span;
  jc.tolerance_below = half_span;
  jc.weight = 1.0;
  return jc;
}

absl::Status ValidateAndClampSingleStartJoint(
    RobotState& state, std::size_t idx, const std::string& name,
    const WorldJointPositionLimits& limits, double clamp_tolerance_rad,
    bool& clamped) {
  const RobotModelConstPtr& model = state.getRobotModel();
  const auto* jm =
      model->hasJointModel(name) ? model->getJointModel(name) : nullptr;
  if (jm == nullptr || jm->getVariableCount() != 1) {
    return absl::InvalidArgumentError(absl::StrCat(
        "Canonical joint '", name, "' missing or non-1-DOF in model."));
  }
  const int var_idx = jm->getFirstVariableIndex();
  const double q = state.getVariablePosition(var_idx);
  const double lo = limits.min_positions[idx];
  const double hi = limits.max_positions[idx];
  if (!(lo <= hi)) {
    return absl::InvalidArgumentError(absl::StrFormat(
        "ObjectWorld joint_application_limits invalid on joint %zu (%s) "
        "[%.6f, %.6f].",
        idx, name, lo, hi));
  }
  if (!std::isfinite(q) || q < lo - clamp_tolerance_rad ||
      q > hi + clamp_tolerance_rad) {
    return absl::InvalidArgumentError(absl::StrFormat(
        "Start state joint %zu (%s) value %.6f rad is outside ObjectWorld "
        "application limits [%.6f, %.6f] rad.",
        idx, name, q, lo, hi));
  }
  if (q < lo || q > hi) {
    state.setVariablePosition(var_idx, std::clamp(q, lo, hi));
    clamped = true;
  }
  return absl::OkStatus();
}

}  // namespace

absl::Status MotionPlanningPipeline::ValidateTrajectoryJointLimits(
    const trajectory_msgs::msg::JointTrajectory& trajectory,
    const WorldJointPositionLimits& limits) {
  if (limits.min_positions.empty() && limits.max_positions.empty()) {
    return absl::OkStatus();
  }
  const std::size_t dof = trajectory.joint_names.size();
  if (limits.min_positions.size() != dof ||
      limits.max_positions.size() != dof) {
    return absl::InvalidArgumentError(absl::StrFormat(
        "World joint limits size mismatch (min=%zu, max=%zu, dof=%zu).",
        limits.min_positions.size(), limits.max_positions.size(), dof));
  }
  for (std::size_t w = 0; w < trajectory.points.size(); ++w) {
    const auto& pos = trajectory.points[w].positions;
    if (pos.size() != dof) {
      return absl::InvalidArgumentError(absl::StrFormat(
          "Waypoint %zu has %zu joints, expected %zu.", w, pos.size(), dof));
    }
    for (std::size_t j = 0; j < dof; ++j) {
      if (!std::isfinite(pos[j]) || pos[j] < limits.min_positions[j] ||
          pos[j] > limits.max_positions[j]) {
        return absl::InvalidArgumentError(absl::StrFormat(
            "Waypoint %zu joint %zu (%s) value %.6f rad is outside "
            "ObjectWorld application limits [%.6f, %.6f] rad.",
            w, j, trajectory.joint_names[j], pos[j], limits.min_positions[j],
            limits.max_positions[j]));
      }
    }
  }
  return absl::OkStatus();
}

absl::Status MotionPlanningPipeline::ValidateAndClampStartJointLimits(
    planning_scene::PlanningScene& scene,
    const std::vector<std::string>& canonical_joint_names,
    const WorldJointPositionLimits& limits, double clamp_tolerance_rad) {
  if (limits.min_positions.empty() && limits.max_positions.empty()) {
    return absl::OkStatus();
  }
  const std::size_t dof = canonical_joint_names.size();
  if (limits.min_positions.size() != dof ||
      limits.max_positions.size() != dof) {
    return absl::InvalidArgumentError(absl::StrFormat(
        "World joint limits size mismatch (min=%zu, max=%zu, dof=%zu).",
        limits.min_positions.size(), limits.max_positions.size(), dof));
  }
  const auto& model = scene.getRobotModel();
  if (!model) {
    return absl::FailedPreconditionError("PlanningScene has null RobotModel.");
  }
  const double effective_tolerance_rad =
      (std::isfinite(clamp_tolerance_rad) && clamp_tolerance_rad >= 0.0)
          ? clamp_tolerance_rad
          : 0.0;
  auto& state = scene.getCurrentStateNonConst();
  bool clamped = false;
  for (std::size_t i = 0; i < dof; ++i) {
    const absl::Status status = ValidateAndClampSingleStartJoint(
        state, i, canonical_joint_names[i], limits, effective_tolerance_rad,
        clamped);
    if (!status.ok()) {
      return status;
    }
  }
  if (clamped) {
    state.update();
  }
  return absl::OkStatus();
}

void MotionPlanningPipeline::PopulateWorldJointPathConstraints(
    const RobotModelConstPtr& robot_model,
    const std::vector<std::string>& canonical_joint_names,
    const WorldJointPositionLimits& limits,
    planning_interface::MotionPlanRequest& req) {
  if (!robot_model ||
      limits.min_positions.size() != canonical_joint_names.size() ||
      limits.max_positions.size() != canonical_joint_names.size()) {
    return;
  }
  for (std::size_t i = 0; i < canonical_joint_names.size(); ++i) {
    if (auto jc = BuildTightenedJointConstraint(
            robot_model, canonical_joint_names[i], limits.min_positions[i],
            limits.max_positions[i]);
        jc.has_value()) {
      req.path_constraints.joint_constraints.push_back(std::move(*jc));
    }
  }
}

Eigen::Isometry3d MotionPlanningPipeline::ComputeBaseLinkTRoot(
    const Eigen::Isometry3d& root_t_robot_base, bool publish_robot_base_tf) {
  Eigen::Isometry3d robot_base_t_base_link = Eigen::Isometry3d::Identity();
  if (publish_robot_base_tf) {
    // Matches PublishStaticTransforms (publish_static_transforms.cpp:47-59).
    robot_base_t_base_link.linear() =
        Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  }
  return (root_t_robot_base * robot_base_t_base_link).inverse();
}

Eigen::Isometry3d MotionPlanningPipeline::PoseMsgToIsometry(
    const geometry_msgs::msg::Pose& pose) {
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.translation() =
      Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x,
                       pose.orientation.y, pose.orientation.z);
  if (q.squaredNorm() > 1e-12) {
    q.normalize();
    iso.linear() = q.toRotationMatrix();
  }
  return iso;
}

geometry_msgs::msg::Pose MotionPlanningPipeline::IsometryToPoseMsg(
    const Eigen::Isometry3d& iso) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = iso.translation().x();
  pose.position.y = iso.translation().y();
  pose.position.z = iso.translation().z();
  Eigen::Quaterniond q(iso.linear());
  q.normalize();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

double MotionPlanningPipeline::MaxStateJointDelta(
    const moveit::core::RobotState& state_a,
    const moveit::core::RobotState& state_b,
    const std::vector<int>& var_indices) {
  double max_delta = 0.0;
  for (int idx : var_indices) {
    max_delta = std::max(max_delta, std::abs(state_b.getVariablePosition(idx) -
                                             state_a.getVariablePosition(idx)));
  }
  return max_delta;
}

std::string MotionPlanningPipeline::FormatCollidingPairs(
    const planning_scene::PlanningScene& scene,
    const moveit::core::RobotState& state, const std::string& group_name) {
  collision_detection::CollisionResult::ContactMap contacts;
  scene.getCollidingPairs(contacts, state, group_name);
  if (contacts.empty()) {
    return "";
  }
  std::string out;
  constexpr std::size_t kMaxPairs = 8;
  std::size_t shown = 0;
  for (const auto& [pair, unused_contacts] : contacts) {
    if (shown > 0) {
      absl::StrAppend(&out, ", ");
    }
    if (shown >= kMaxPairs) {
      absl::StrAppend(&out, "...");
      break;
    }
    absl::StrAppend(&out, pair.first, " <-> ", pair.second);
    ++shown;
  }
  return out;
}

absl::Status MotionPlanningPipeline::ValidateTrajectoryDenseCollisions(
    const planning_scene::PlanningScene& scene,
    const robot_trajectory::RobotTrajectory& trajectory,
    const moveit::core::JointModelGroup* arm_jmg, double max_joint_step_rad,
    const std::atomic<bool>& cancel_requested, int32_t& out_moveit_code) {
  const std::size_t count = trajectory.getWayPointCount();
  if (count == 0 || arm_jmg == nullptr) {
    out_moveit_code = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
    return absl::InvalidArgumentError(
        "Cannot densely validate an empty trajectory or null joint group.");
  }

  const double step_rad =
      (std::isfinite(max_joint_step_rad) && max_joint_step_rad > 0.0)
          ? max_joint_step_rad
          : kDefaultDenseValidationStepRad;
  const std::string& group_name = arm_jmg->getName();
  const auto format_pairs = [&](const moveit::core::RobotState& st) {
    return FormatCollidingPairs(scene, st, group_name);
  };

  moveit::core::RobotState interp_state(trajectory.getWayPoint(0));
  interp_state.update();
  if (!scene.isStateValid(interp_state, group_name)) {
    const std::string pairs = format_pairs(interp_state);
    out_moveit_code = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
    return absl::InternalError(
        pairs.empty()
            ? "Dense path validation failed at waypoint 0."
            : absl::StrCat("Dense path validation collision at waypoint 0: ",
                           pairs));
  }

  for (std::size_t i = 0; i + 1 < count; ++i) {
    if (cancel_requested.load()) {
      out_moveit_code = moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
      return absl::CancelledError("Dense path validation canceled.");
    }
    const absl::Status seg_status = ValidateTrajectorySegment(
        scene, trajectory.getWayPoint(i), trajectory.getWayPoint(i + 1),
        arm_jmg, step_rad, i, cancel_requested, interp_state, format_pairs,
        out_moveit_code);
    if (!seg_status.ok()) {
      return seg_status;
    }
  }
  return absl::OkStatus();
}

std::vector<std::string> MotionPlanningPipeline::ExpandCollisionEntryNames(
    const std::string& raw_name,
    const moveit::core::RobotModelConstPtr& robot_model,
    const planning_scene::PlanningScene& scene,
    const CollisionAliasNames& aliases,
    const std::unordered_map<std::string, std::string>& id_to_scene_names) {
  std::string name(absl::StripPrefix(raw_name, "/"));
  if (name.empty()) {
    return {};
  }
  if (auto id_it = id_to_scene_names.find(name);
      id_it != id_to_scene_names.end()) {
    name = id_it->second;
  }

  std::unordered_set<std::string> expanded;
  ExpandModelCollisionEntries(name, robot_model, aliases, expanded);
  ExpandSceneCollisionEntries(name, scene, expanded);
  if (expanded.empty()) {
    expanded.insert(name);
  }
  return std::vector<std::string>(expanded.begin(), expanded.end());
}

void MotionPlanningPipeline::ApplyCollisionExclusions(
    const PlanMotionAction::Goal& goal,
    const moveit::core::RobotModelConstPtr& robot_model,
    const std::string& arm_group_name, planning_scene::PlanningScene& scene,
    const std::unordered_map<std::string, std::string>& id_to_scene_names)
    const {
  if (goal.disable_collision_checking) {
    // Replaces FCL with CollisionEnvAllValid (zero broadphase/narrowphase).
    scene.allocateCollisionDetector(
        collision_detection::CollisionDetectorAllocatorAllValid::create());
    return;
  }
  const CollisionAliasNames aliases{goal.robot_object_name.empty()
                                        ? config_.default_robot_object_name
                                        : goal.robot_object_name,
                                    arm_group_name};
  auto& acm = scene.getAllowedCollisionMatrixNonConst();
  for (const auto& pair : goal.excluded_collision_pairs) {
    const auto names_a = ExpandCollisionEntryNames(
        pair.object_a, robot_model, scene, aliases, id_to_scene_names);
    const auto names_b = ExpandCollisionEntryNames(
        pair.object_b, robot_model, scene, aliases, id_to_scene_names);
    if (!names_a.empty() && !names_b.empty()) {
      acm.setEntry(names_a, names_b, /*allowed=*/true);
    }
  }
}

absl::StatusOr<MotionPlanningPipeline::SceneBuildResult>
MotionPlanningPipeline::BuildSceneForRequest(
    const PlanMotionAction::Goal& goal,
    const planning_scene::PlanningSceneConstPtr& base_scene) {
  if (!base_scene) {
    return absl::FailedPreconditionError("Base PlanningScene is unavailable.");
  }
  SceneBuildResult out;
  // Share immutable padded and unpadded robot FCL BVHs from base_scene.
  out.scene = base_scene->diff();
  const RobotModelConstPtr robot_model = base_scene->getRobotModel();
  const absl::Status status =
      config_.use_mock_hardware
          ? PopulateSceneFromMoveGroup(goal, robot_model, out)
          : PopulateSceneFromObjectWorld(goal, robot_model, out);
  if (!status.ok()) {
    return status;
  }
  return out;
}

absl::Status MotionPlanningPipeline::PopulateSceneFromObjectWorld(
    const PlanMotionAction::Goal& goal,
    const moveit::core::RobotModelConstPtr& robot_model,
    SceneBuildResult& out) {
  if (!object_world_stub_) {
    return absl::FailedPreconditionError(
        "ObjectWorld gRPC stub is unavailable in connected mode.");
  }

  const std::string world_id = goal.world_id.empty() ? "world" : goal.world_id;
  const std::string robot_name = goal.robot_object_name.empty()
                                     ? config_.default_robot_object_name
                                     : goal.robot_object_name;

  intrinsic_proto::world::ObjectReference root_ref;
  root_ref.set_id(intrinsic::RootObjectId().value());
  const absl::StatusOr<intrinsic_proto::world::Object> root_proto =
      CallGetObject(*object_world_stub_, world_id, root_ref);
  if (!root_proto.ok()) {
    return root_proto.status();
  }

  intrinsic_proto::world::ObjectReference robot_ref;
  robot_ref.mutable_by_name()->set_object_name(robot_name);
  const absl::StatusOr<intrinsic_proto::world::Object> robot_proto =
      CallGetObject(*object_world_stub_, world_id, robot_ref);
  if (!robot_proto.ok()) {
    return robot_proto.status();
  }
  const absl::StatusOr<KinematicObject> robot_ko =
      KinematicObject::Create(*robot_proto);
  if (!robot_ko.ok()) {
    return robot_ko.status();
  }

  // 1. Compute base_link_T_root without relying on /tf (Preview-safe).
  const absl::StatusOr<intrinsic::Pose3d> root_t_robot = CallGetTransform(
      *object_world_stub_, world_id, root_proto->id(), robot_ko->Id().value(),
      intrinsic::world::ObjectEntityFilter::BaseEntity());
  if (!root_t_robot.ok()) {
    return root_t_robot.status();
  }
  out.base_link_t_root = ComputeBaseLinkTRoot(Pose3dToIsometry(*root_t_robot),
                                              config_.publish_robot_base_tf);
  out.scene->getTransformsNonConst().setTransform(out.base_link_t_root,
                                                  "world");
  out.scene->getTransformsNonConst().setTransform(out.base_link_t_root, "root");

  // 2. Capture start joint positions, application limits, and apply start
  // state before attaching objects.
  const intrinsic::eigenmath::VectorXd world_q = robot_ko->JointPositions();
  std::vector<double> world_start_joints(world_q.data(),
                                         world_q.data() + world_q.size());
  absl::StatusOr<WorldJointPositionLimits> limits =
      ExtractWorldApplicationLimits(*robot_ko,
                                    config_.canonical_joint_names.size());
  if (!limits.ok()) {
    return limits.status();
  }
  out.world_joint_limits = std::move(*limits);
  const auto& start_vec = goal.start_joint_positions.empty()
                              ? world_start_joints
                              : goal.start_joint_positions;
  const absl::Status start_status = ApplyStartJointPositions(
      robot_model, config_.canonical_joint_names, start_vec, *out.scene);
  if (!start_status.ok()) {
    return start_status;
  }

  // 3. Fetch all world objects and insert cached ShapeConstPtrs directly.
  const absl::StatusOr<intrinsic_proto::world::ListObjectsResponse> objects =
      CallListObjects(*object_world_stub_, world_id);
  if (!objects.ok()) {
    return objects.status();
  }

  ObjectWorldPopulationContext ctx;
  ctx.stub = object_world_stub_.get();
  ctx.world_id = world_id;
  ctx.root_id = root_proto->id();
  ctx.flange = robot_ko->GetSingleIsoFlangeFrame();
  if (robot_model->hasJointModelGroup(config_.default_eef_group_name)) {
    if (const auto* eef_jmg =
            robot_model->getJointModelGroup(config_.default_eef_group_name)) {
      ctx.hand_touch_links = eef_jmg->getLinkModelNames();
    }
  }
  ctx.hand_touch_links.push_back("flange");
  ctx.scene_synchronizer = scene_synchronizer_;
  ctx.base_link_t_root = out.base_link_t_root;
  ctx.scene = out.scene.get();
  ctx.id_to_scene_names = &out.id_to_scene_names;

  return PopulateWorldObjectsIntoScene(ctx, *objects, robot_ko->Id().value(),
                                       config_.strip_tf_prefixes,
                                       config_.excluded_collision_namespaces);
}

absl::Status MotionPlanningPipeline::PopulateSceneFromMoveGroup(
    const PlanMotionAction::Goal& goal,
    const moveit::core::RobotModelConstPtr& /*robot_model*/,
    SceneBuildResult& out) {
  if (!planning_scene_client_) {
    return absl::FailedPreconditionError(
        "GetPlanningScene client unavailable in mock hardware mode.");
  }
  const std::chrono::milliseconds timeout(
      static_cast<int64_t>(config_.ros_service_call_timeout_sec * 1000.0));
  if (!planning_scene_client_->wait_for_service(timeout)) {
    return absl::UnavailableError("/get_planning_scene service unavailable.");
  }

  using Components = moveit_msgs::msg::PlanningSceneComponents;
  auto req = std::make_shared<GetPlanningScene::Request>();
  req->components.components =
      Components::SCENE_SETTINGS | Components::ROBOT_STATE |
      Components::ROBOT_STATE_ATTACHED_OBJECTS |
      Components::WORLD_OBJECT_NAMES | Components::WORLD_OBJECT_GEOMETRY |
      Components::TRANSFORMS | Components::ALLOWED_COLLISION_MATRIX;

  auto future = planning_scene_client_->async_send_request(req);
  if (future.wait_for(timeout) != std::future_status::ready) {
    planning_scene_client_->remove_pending_request(future);
    return absl::DeadlineExceededError("/get_planning_scene call timed out.");
  }
  const auto resp = future.get();
  const auto saved_padding = out.scene->getCollisionEnv()->getLinkPadding();
  // usePlanningSceneMsg dispatches safely on both is_diff=true and false.
  if (!out.scene->usePlanningSceneMsg(resp->scene)) {
    return absl::InternalError("Failed to apply PlanningScene message.");
  }
  if (!saved_padding.empty()) {
    out.scene->getCollisionEnvNonConst()->setLinkPadding(saved_padding);
  }
  out.base_link_t_root = Eigen::Isometry3d::Identity();
  out.scene->getTransformsNonConst().setTransform(out.base_link_t_root,
                                                  "world");
  out.scene->getTransformsNonConst().setTransform(out.base_link_t_root, "root");

  if (!goal.start_joint_positions.empty()) {
    if (goal.start_joint_positions.size() !=
        config_.canonical_joint_names.size()) {
      return absl::InvalidArgumentError("Invalid start_joint_positions size.");
    }
    moveit::core::RobotState state = out.scene->getCurrentState();
    for (std::size_t i = 0; i < config_.canonical_joint_names.size(); ++i) {
      if (!std::isfinite(goal.start_joint_positions[i])) {
        return absl::InvalidArgumentError(
            absl::StrFormat("start_joint_positions[%zu] is non-finite.", i));
      }
      state.setJointPositions(config_.canonical_joint_names[i],
                              &goal.start_joint_positions[i]);
    }
    state.update();
    out.scene->setCurrentState(state);
  }
  return absl::OkStatus();
}

}  // namespace moveit_planning_service
