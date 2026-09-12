#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <thread>

#include <gtest/gtest.h>
#include <ignition/gazebo/Server.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/World.hh>
#include <ignition/msgs/laserscan.pb.h>
#include <ignition/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Capsule.hh>
#include <sdf/Mesh.hh>

#include "obstacle_scan_geometry.hpp"

namespace sim = ignition::gazebo;
namespace components = sim::components;
using ignition::math::AxisAlignedBox;
using ignition::math::Pose3d;
using ignition::math::Vector3d;
using vector_rosbot_simulation::projectedHit;
using vector_rosbot_simulation::worldBounds;

TEST(ObstacleGeometry, SmallLowObstacleAndHeightLimits)
{
  const AxisAlignedBox box({0.95, -0.05, 0.0}, {1.05, 0.05, 0.1});
  EXPECT_NEAR(projectedHit(box, {}, 0, 0.03, 0.6, 3.5), 0.95, 1e-9);
  EXPECT_TRUE(std::isinf(projectedHit(box, {}, M_PI, 0.03, 0.6, 3.5)));
  EXPECT_TRUE(std::isinf(projectedHit(box, {}, M_PI_2, 0.03, 0.6, 3.5)));
  EXPECT_TRUE(std::isinf(projectedHit(box, {}, 0, 0.2, 0.6, 3.5)));
  EXPECT_TRUE(std::isinf(projectedHit(box, {}, 0, 0.03, 0.6, 0.5)));
}

TEST(ObstacleGeometry, TransformedBoundsContainRotatedCorners)
{
  const AxisAlignedBox local({-0.1, -0.2, 0}, {0.1, 0.2, 0.1});
  const auto box = worldBounds(local, Pose3d(2, 3, 0.1, 0, 0, M_PI_4));
  const double extent = 0.3 / std::sqrt(2.0);
  EXPECT_NEAR(box.Min().X(), 2 - extent, 1e-9);
  EXPECT_NEAR(box.Max().Y(), 3 + extent, 1e-9);
  EXPECT_NEAR(box.Min().Z(), 0.1, 1e-9);
  EXPECT_NEAR(box.Max().Z(), 0.2, 1e-9);
  EXPECT_NEAR(projectedHit(box, {2, 3, 0}, 0, 0.03, 0.6, 3.5), 0.0, 1e-9);
}

class EditScene : public sim::System, public sim::ISystemPreUpdate
{
public:
  std::function<void(sim::EntityComponentManager &)> edit;
  void PreUpdate(const sim::UpdateInfo &, sim::EntityComponentManager &ecm) override
  {
    if (edit) {
      edit(ecm);
      edit = nullptr;
    }
  }
};

TEST(ObstacleScan, LiveInsertionMovementRemovalAndRobotExclusion)
{
  sim::ServerConfig config;
  config.SetSdfString(std::string(R"(
    <sdf version="1.8"><world name="obstacle_scan_test">
      <plugin filename=")") + OBSTACLE_PLUGIN_PATH + R"("
        name="vector_rosbot_simulation::ObstacleScan"/>
      <model name="rosbot"><static>true</static><link name="base_link">
        <collision name="self"><geometry><box><size>0.6 0.6 0.3</size></box></geometry></collision>
      </link></model>
    </world></sdf>)");
  sim::Server server(config);
  auto editor = std::make_shared<EditScene>();
  ASSERT_TRUE(server.AddSystem(editor).value_or(false));
  ignition::transport::Node transport;
  std::mutex mutex;
  ignition::msgs::LaserScan latest;
  std::function<void(const ignition::msgs::LaserScan &)> callback =
    [&](const ignition::msgs::LaserScan &scan) {
      std::lock_guard<std::mutex> guard(mutex);
      latest = scan;
    };
  ASSERT_TRUE(transport.Subscribe("/vector/scan_obstacles", callback));
  auto nextScan = [&]() {
      {
        std::lock_guard<std::mutex> guard(mutex);
        latest.Clear();
      }
      // Also gives transport discovery a bounded opportunity to finish.
      for (int attempt = 0; attempt < 100; ++attempt) {
        server.Run(true, 100, false);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        std::lock_guard<std::mutex> guard(mutex);
        if (latest.ranges_size() == 720) {
          return latest;
        }
      }
      return ignition::msgs::LaserScan();
    };
  auto scan = nextScan();
  ASSERT_EQ(scan.ranges_size(), 720);
  EXPECT_EQ(scan.frame(), "base_link");
  EXPECT_TRUE(std::isinf(scan.ranges(360)));  // own body must not block every ray

  sim::Entity obstacle = sim::kNullEntity;
  editor->edit = [&](sim::EntityComponentManager &ecm) {
      // Reproduces the GUI-inserted capsule which previously stopped all scan
      // publication as an unsupported geometry type.
      obstacle = ecm.CreateEntity();
      sdf::Capsule capsule;
      capsule.SetRadius(0.05);
      capsule.SetLength(0.1);
      sdf::Geometry geometry;
      geometry.SetType(sdf::GeometryType::CAPSULE);
      geometry.SetCapsuleShape(capsule);
      ecm.CreateComponent(obstacle, components::Collision());
      ecm.CreateComponent(obstacle, components::Geometry(geometry));
      ecm.CreateComponent(obstacle, components::Pose(Pose3d(1, 0, 0.1, 0, 0, 0)));
      ecm.CreateComponent(obstacle, components::ParentEntity(
        ecm.EntityByComponents(components::World())));
    };
  scan = nextScan();
  ASSERT_EQ(scan.ranges_size(), 720);
  EXPECT_NEAR(scan.ranges(360), 0.95, 1e-6);

  editor->edit = [&](sim::EntityComponentManager &ecm) {
      ecm.SetComponentData<components::Pose>(obstacle, Pose3d(0, 1, 0.1, 0, 0, 0));
    };
  scan = nextScan();
  ASSERT_EQ(scan.ranges_size(), 720);
  EXPECT_TRUE(std::isinf(scan.ranges(360)));
  EXPECT_NEAR(scan.ranges(540), 0.95, 1e-6);

  editor->edit = [&](sim::EntityComponentManager &ecm) {
      ecm.RequestRemoveEntity(obstacle);
    };
  scan = nextScan();
  ASSERT_EQ(scan.ranges_size(), 720);
  EXPECT_TRUE(std::isinf(scan.ranges(540)));

  // A broken / not-yet-downloaded mesh must become a conservative obstacle,
  // rather than stopping the complete sensor and the robot watchdog.
  editor->edit = [&](sim::EntityComponentManager &ecm) {
      obstacle = ecm.CreateEntity();
      sdf::Mesh mesh;
      mesh.SetUri("/definitely_missing/vector_obstacle_mesh.stl");
      sdf::Geometry geometry;
      geometry.SetType(sdf::GeometryType::MESH);
      geometry.SetMeshShape(mesh);
      ecm.CreateComponent(obstacle, components::Collision());
      ecm.CreateComponent(obstacle, components::Geometry(geometry));
      ecm.CreateComponent(obstacle, components::Pose(Pose3d(2, 0, 0.5, 0, 0, 0)));
      ecm.CreateComponent(obstacle, components::ParentEntity(
        ecm.EntityByComponents(components::World())));
    };
  scan = nextScan();
  ASSERT_EQ(scan.ranges_size(), 720);
  EXPECT_NEAR(scan.ranges(360), 1.5, 1e-6);
}
