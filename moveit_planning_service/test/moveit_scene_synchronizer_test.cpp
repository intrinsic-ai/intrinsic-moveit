// Copyright 2026 Intrinsic Innovation LLC

#include "moveit_planning_service/moveit_scene_synchronizer.hpp"

#include <geometric_shapes/shapes.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <string>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "rclcpp/rclcpp.hpp"

namespace moveit_planning_service {
namespace {

void AppendUint32Le(std::string& out, uint32_t value) {
  const std::array<char, 4> bytes = {
      static_cast<char>(value & 0xFFu),
      static_cast<char>((value >> 8) & 0xFFu),
      static_cast<char>((value >> 16) & 0xFFu),
      static_cast<char>((value >> 24) & 0xFFu),
  };
  out.append(bytes.data(), bytes.size());
}

// Builds a minimal valid glTF 2.0 binary (GLB) containing a single triangle.
std::string MakeMinimalTriangleGlb(float scale = 1.0f) {
  const std::array<float, 9> vertices = {
      0.0f, 0.0f, 0.0f, scale, 0.0f, 0.0f, 0.0f, scale, 0.0f,
  };
  const uint32_t bin_size = static_cast<uint32_t>(sizeof(vertices));
  std::string json =
      R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],)"
      R"("nodes":[{"mesh":0}],"meshes":[{"primitives":[{"attributes":)"
      R"({"POSITION":0}}]}],"buffers":[{"byteLength":36}],)"
      R"("bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36}],)"
      R"("accessors":[{"bufferView":0,"componentType":5126,"count":3,)"
      R"("type":"VEC3"}]})";
  while (json.size() % 4 != 0) {
    json.push_back(' ');
  }

  const uint32_t json_size = static_cast<uint32_t>(json.size());
  const uint32_t total_size = 12u + 8u + json_size + 8u + bin_size;

  std::string glb;
  glb.reserve(total_size);
  AppendUint32Le(glb, 0x46546C67u);  // "glTF"
  AppendUint32Le(glb, 2u);
  AppendUint32Le(glb, total_size);
  AppendUint32Le(glb, json_size);
  AppendUint32Le(glb, 0x4E4F534Au);  // "JSON"
  glb.append(json);
  AppendUint32Le(glb, bin_size);
  AppendUint32Le(glb, 0x004E4942u);  // "BIN\0"
  const std::size_t bin_offset = glb.size();
  glb.resize(bin_offset + bin_size);
  std::memcpy(glb.data() + bin_offset, vertices.data(), bin_size);
  return glb;
}

class MoveitSceneSynchronizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(MoveitSceneSynchronizerTest,
       StripTfPrefixesMatchesFirstApplicablePrefix) {
  const std::vector<std::string> prefixes = {"/flowstate/", "/intrinsic/", ""};

  EXPECT_EQ(MoveitSceneSynchronizer::StripTfPrefixes(
                "/flowstate/ur_module/base_link", prefixes),
            "ur_module/base_link");
  EXPECT_EQ(MoveitSceneSynchronizer::StripTfPrefixes("/intrinsic/table/surface",
                                                     prefixes),
            "table/surface");
  EXPECT_EQ(
      MoveitSceneSynchronizer::StripTfPrefixes("ur_module/base_link", prefixes),
      "ur_module/base_link");
  EXPECT_EQ(MoveitSceneSynchronizer::StripTfPrefixes("", prefixes), "");
}

TEST_F(MoveitSceneSynchronizerTest, StripTfPrefixesWithEmptyPrefixList) {
  const std::vector<std::string> empty_prefixes = {};
  EXPECT_EQ(
      MoveitSceneSynchronizer::StripTfPrefixes("some_frame", empty_prefixes),
      "some_frame");
}

TEST_F(MoveitSceneSynchronizerTest, UninitializedStateSafeOperations) {
  MoveitSceneSynchronizer synchronizer;

  EXPECT_EQ(synchronizer.getTrackedCollisionObjectsCount(), 0u);

  const auto status = synchronizer.fetchAndSynchronizeCollisionObjects();
  EXPECT_FALSE(status.ok());
  EXPECT_EQ(status.code(), absl::StatusCode::kFailedPrecondition);

  // Calling modifying methods before initialization should not throw or crash
  EXPECT_NO_THROW(synchronizer.addCollisionObjectsToScene());
  EXPECT_NO_THROW(synchronizer.removeCollisionObject("non_existent_frame"));
  EXPECT_NO_THROW(synchronizer.updateCollisionObjects({}));
}

TEST_F(MoveitSceneSynchronizerTest, ConfigDefaultValues) {
  MoveitSceneSynchronizerConfig config;
  EXPECT_EQ(config.tf_prefix, "");
  EXPECT_EQ(config.strip_tf_prefixes.size(), 1u);
  EXPECT_EQ(config.strip_tf_prefixes[0], "");
  EXPECT_GE(config.excluded_collision_namespaces.size(), 3u);
  EXPECT_TRUE(std::find(config.excluded_collision_namespaces.begin(),
                        config.excluded_collision_namespaces.end(),
                        "gripper") !=
              config.excluded_collision_namespaces.end());
  EXPECT_TRUE(std::find(config.excluded_collision_namespaces.begin(),
                        config.excluded_collision_namespaces.end(),
                        "camera_mount") !=
              config.excluded_collision_namespaces.end());
  EXPECT_TRUE(std::find(config.excluded_collision_namespaces.begin(),
                        config.excluded_collision_namespaces.end(),
                        "orbbec_camera") !=
              config.excluded_collision_namespaces.end());
  EXPECT_DOUBLE_EQ(config.collision_objects_update_rate_hz, 10.0);
  EXPECT_DOUBLE_EQ(config.collision_objects_min_position_delta, 0.001);
  EXPECT_DOUBLE_EQ(config.collision_objects_min_rotation_delta, 0.01);
}

TEST_F(MoveitSceneSynchronizerTest, InitializeFailsWithNullNodeOrWorldClient) {
  MoveitSceneSynchronizer synchronizer;
  MoveitSceneSynchronizerConfig config;

  // Null node and null world client
  EXPECT_FALSE(synchronizer.initialize(nullptr, nullptr, config));

  // Valid node, null world client
  auto node = std::make_shared<rclcpp::Node>("test_synchronizer_node");
  EXPECT_FALSE(synchronizer.initialize(node, nullptr, config));
}

TEST_F(MoveitSceneSynchronizerTest,
       GetOrFetchCollisionShapeReturnsFailedPreconditionWhenUninitialized) {
  MoveitSceneSynchronizer synchronizer;
  const absl::StatusOr<shapes::ShapeConstPtr> shape =
      synchronizer.getOrFetchCollisionShape("exact-geometry-ref",
                                            "renderable-ref");
  EXPECT_FALSE(shape.ok());
  EXPECT_EQ(shape.status().code(), absl::StatusCode::kFailedPrecondition);

  MoveitSceneSynchronizer empty_fetcher_sync(
      MoveitSceneSynchronizer::GltfFetcher{});
  const absl::StatusOr<shapes::ShapeConstPtr> empty_shape =
      empty_fetcher_sync.getOrFetchCollisionShape("exact-geometry-ref",
                                                  "renderable-ref");
  EXPECT_FALSE(empty_shape.ok());
  EXPECT_EQ(empty_shape.status().code(), absl::StatusCode::kFailedPrecondition);
}

TEST_F(MoveitSceneSynchronizerTest,
       GetOrFetchCollisionShapeCachesParsedMeshByRefPair) {
  int fetch_count = 0;
  MoveitSceneSynchronizer synchronizer(
      [&fetch_count](
          const std::string& exact_ref,
          const std::string& renderable_ref) -> absl::StatusOr<std::string> {
        ++fetch_count;
        EXPECT_EQ(exact_ref, "exact-a");
        EXPECT_EQ(renderable_ref, "render-a");
        return MakeMinimalTriangleGlb(1.0f);
      });

  const absl::StatusOr<shapes::ShapeConstPtr> first =
      synchronizer.getOrFetchCollisionShape("exact-a", "render-a");
  ASSERT_TRUE(first.ok()) << first.status();
  ASSERT_NE(*first, nullptr);
  ASSERT_EQ((*first)->type, shapes::MESH);
  const auto* mesh = static_cast<const shapes::Mesh*>(first->get());
  EXPECT_EQ(mesh->triangle_count, 1u);
  EXPECT_EQ(mesh->vertex_count, 3u);
  EXPECT_EQ(fetch_count, 1);

  const absl::StatusOr<shapes::ShapeConstPtr> second =
      synchronizer.getOrFetchCollisionShape("exact-a", "render-a");
  ASSERT_TRUE(second.ok()) << second.status();
  EXPECT_EQ(second->get(), first->get());
  EXPECT_EQ(fetch_count, 1);
}

TEST_F(MoveitSceneSynchronizerTest,
       GetOrFetchCollisionShapeSeparatesDistinctKeysWithoutDelimiterCollision) {
  int fetch_count = 0;
  MoveitSceneSynchronizer synchronizer(
      [&fetch_count](
          const std::string& exact_ref,
          const std::string& renderable_ref) -> absl::StatusOr<std::string> {
        ++fetch_count;
        const float scale =
            (exact_ref == "a|b" && renderable_ref == "c") ? 1.0f : 2.0f;
        return MakeMinimalTriangleGlb(scale);
      });

  const absl::StatusOr<shapes::ShapeConstPtr> shape_ab_c =
      synchronizer.getOrFetchCollisionShape("a|b", "c");
  const absl::StatusOr<shapes::ShapeConstPtr> shape_a_bc =
      synchronizer.getOrFetchCollisionShape("a", "b|c");
  const absl::StatusOr<shapes::ShapeConstPtr> shape_ab_d =
      synchronizer.getOrFetchCollisionShape("a|b", "d");
  const absl::StatusOr<shapes::ShapeConstPtr> shape_other_c =
      synchronizer.getOrFetchCollisionShape("other", "c");
  ASSERT_TRUE(shape_ab_c.ok()) << shape_ab_c.status();
  ASSERT_TRUE(shape_a_bc.ok()) << shape_a_bc.status();
  ASSERT_TRUE(shape_ab_d.ok()) << shape_ab_d.status();
  ASSERT_TRUE(shape_other_c.ok()) << shape_other_c.status();
  EXPECT_EQ(fetch_count, 4);
  EXPECT_NE(shape_ab_c->get(), shape_a_bc->get());
  EXPECT_NE(shape_ab_c->get(), shape_ab_d->get());
  EXPECT_NE(shape_a_bc->get(), shape_ab_d->get());
  EXPECT_NE(shape_other_c->get(), shape_ab_c->get());

  const absl::StatusOr<shapes::ShapeConstPtr> cached_ab_c =
      synchronizer.getOrFetchCollisionShape("a|b", "c");
  ASSERT_TRUE(cached_ab_c.ok()) << cached_ab_c.status();
  EXPECT_EQ(cached_ab_c->get(), shape_ab_c->get());
  EXPECT_EQ(fetch_count, 4);
}

TEST_F(MoveitSceneSynchronizerTest,
       GetOrFetchCollisionShapeDoesNotCacheFetchErrors) {
  int fetch_count = 0;
  MoveitSceneSynchronizer synchronizer(
      [&fetch_count](const std::string& /*exact_ref*/,
                     const std::string& /*renderable_ref*/)
          -> absl::StatusOr<std::string> {
        ++fetch_count;
        if (fetch_count == 1) {
          return absl::UnavailableError("transient geometry service error");
        }
        return MakeMinimalTriangleGlb(1.0f);
      });

  const absl::StatusOr<shapes::ShapeConstPtr> failed =
      synchronizer.getOrFetchCollisionShape("exact-retry", "render-retry");
  EXPECT_FALSE(failed.ok());
  EXPECT_EQ(failed.status().code(), absl::StatusCode::kUnavailable);
  EXPECT_EQ(fetch_count, 1);

  const absl::StatusOr<shapes::ShapeConstPtr> recovered =
      synchronizer.getOrFetchCollisionShape("exact-retry", "render-retry");
  ASSERT_TRUE(recovered.ok()) << recovered.status();
  ASSERT_NE(*recovered, nullptr);
  EXPECT_EQ(fetch_count, 2);

  const absl::StatusOr<shapes::ShapeConstPtr> cached =
      synchronizer.getOrFetchCollisionShape("exact-retry", "render-retry");
  ASSERT_TRUE(cached.ok()) << cached.status();
  EXPECT_EQ(cached->get(), recovered->get());
  EXPECT_EQ(fetch_count, 2);
}

TEST_F(MoveitSceneSynchronizerTest,
       GetOrFetchCollisionShapeRejectsCorruptGlbWithoutCaching) {
  int fetch_count = 0;
  MoveitSceneSynchronizer synchronizer(
      [&fetch_count](const std::string& /*exact_ref*/,
                     const std::string& /*renderable_ref*/)
          -> absl::StatusOr<std::string> {
        ++fetch_count;
        if (fetch_count == 1) {
          return std::string("not-a-valid-glb");
        }
        return MakeMinimalTriangleGlb(1.0f);
      });

  const absl::StatusOr<shapes::ShapeConstPtr> corrupt =
      synchronizer.getOrFetchCollisionShape("exact-corrupt", "render-corrupt");
  EXPECT_FALSE(corrupt.ok());
  EXPECT_EQ(corrupt.status().code(), absl::StatusCode::kInternal);
  EXPECT_EQ(fetch_count, 1);

  const absl::StatusOr<shapes::ShapeConstPtr> valid =
      synchronizer.getOrFetchCollisionShape("exact-corrupt", "render-corrupt");
  ASSERT_TRUE(valid.ok()) << valid.status();
  ASSERT_NE(*valid, nullptr);
  EXPECT_EQ(fetch_count, 2);
}

}  // namespace
}  // namespace moveit_planning_service
