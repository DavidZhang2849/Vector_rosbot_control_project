// Idealised simulation-only obstacle sensor; no renderer or saved map needed.
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/common/Mesh.hh>
#include <ignition/common/MeshManager.hh>
#include <ignition/common/Util.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/msgs/laserscan.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Heightmap.hh>
#include <sdf/Mesh.hh>
#include <sdf/Plane.hh>
#include <sdf/Polyline.hh>
#include <sdf/Sphere.hh>

#include "obstacle_scan_geometry.hpp"

namespace vector_rosbot_simulation
{
namespace sim = ignition::gazebo;
namespace components = sim::components;
using Box = ignition::math::AxisAlignedBox;
using Vector = ignition::math::Vector3d;

class ObstacleScan : public sim::System, public sim::ISystemConfigure,
  public sim::ISystemPostUpdate
{
public:
  void Configure(const sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
    sim::EntityComponentManager &, sim::EventManager &) override
  {
    model_name_ = sdf->Get<std::string>("model_name", "rosbot").first;
    frame_ = sdf->Get<std::string>("frame_id", "base_link").first;
    rate_ = sdf->Get<double>("rate", 20.0).first;
    samples_ = sdf->Get<int>("samples", 720).first;
    max_range_ = sdf->Get<double>("max_range", 3.5).first;
    min_height_ = sdf->Get<double>("min_height", 0.03).first;
    max_height_ = sdf->Get<double>("max_height", 0.6).first;
    unknown_geometry_size_ = sdf->Get<double>("unknown_geometry_size", 1.0).first;
    if (!std::isfinite(rate_) || rate_ <= 0 || samples_ < 4 ||
      !std::isfinite(max_range_) || max_range_ <= 0.05 ||
      !std::isfinite(min_height_) || !std::isfinite(max_height_) ||
      min_height_ >= max_height_ || !std::isfinite(unknown_geometry_size_) ||
      unknown_geometry_size_ <= 0.0)
    {
      throw std::runtime_error("Invalid obstacle scan rate/range/samples/height band");
    }
    publisher_ = transport_.Advertise<ignition::msgs::LaserScan>(
      sdf->Get<std::string>("topic", "/vector/scan_obstacles").first);
    ignmsg << "CPU obstacle scan: live collision bounds, " << samples_ << " rays at "
           << rate_ << " Hz; height band " << min_height_ << ".." << max_height_
           << " m relative to " << frame_ << std::endl;
  }

  void PostUpdate(const sim::UpdateInfo &info,
    const sim::EntityComponentManager &ecm) override
  {
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (info.paused || (now >= last_time_ && now - last_time_ < 1.0 / rate_)) {
      return;
    }
    last_time_ = now;
    const auto robot = ecm.EntityByComponents(
      components::Model(), components::Name(model_name_));
    if (robot == sim::kNullEntity) {
      return;
    }
    const auto base = ecm.EntityByComponents(components::Link(),
      components::Name(frame_), components::ParentEntity(robot));
    if (base == sim::kNullEntity) {
      return;
    }
    const auto pose = sim::worldPose(base, ecm);
    std::vector<Box> boxes;
    std::unordered_set<sim::Entity> live;
    ecm.Each<components::Collision, components::Geometry>(
      [&](const sim::Entity &entity, const components::Collision *,
        const components::Geometry *geometry) {
        // Exclude every descendant of the robot, including arm/payload links.
        auto ancestor = entity;
        while (ancestor != sim::kNullEntity) {
          if (ancestor == robot) {
            return true;
          }
          auto parent = ecm.Component<components::ParentEntity>(ancestor);
          ancestor = parent ? parent->Data() : sim::kNullEntity;
        }
        const auto &shape = geometry->Data();
        // An empty SDF geometry has no collision surface to observe.
        if (shape.Type() == sdf::GeometryType::EMPTY) {
          return true;
        }
        live.insert(entity);
        auto cached = bounds_.find(entity);
        if (cached == bounds_.end()) {
          Box local;
          if (!LocalBounds(shape, local)) {
            if (reported_.insert(entity).second) {
              ignwarn << "Cannot resolve exact bounds for collision ["
                      << sim::scopedName(entity, ecm) << "] (entity " << entity
                      << ", geometry type " << static_cast<int>(shape.Type())
                      << "); using a conservative " << unknown_geometry_size_
                      << " m fallback box."
                     << std::endl;
            }
            const Vector half = Vector::One * (unknown_geometry_size_ * 0.5);
            local = Box(-half, half);
          }
          cached = bounds_.emplace(entity, local).first;
        }
        const Box world = worldBounds(cached->second, sim::worldPose(entity, ecm));
        if (world.Max().X() >= pose.Pos().X() - max_range_ &&
          world.Min().X() <= pose.Pos().X() + max_range_ &&
          world.Max().Y() >= pose.Pos().Y() - max_range_ &&
          world.Min().Y() <= pose.Pos().Y() + max_range_ &&
          world.Max().Z() >= pose.Pos().Z() + min_height_ &&
          world.Min().Z() <= pose.Pos().Z() + max_height_)
        {
          boxes.push_back(world);
        }
        return true;
      });
    // Rebuild world bounds each scan, and forget removed entities.
    for (auto it = bounds_.begin(); it != bounds_.end();) {
      it = live.count(it->first) ? std::next(it) : bounds_.erase(it);
    }
    for (auto it = reported_.begin(); it != reported_.end();) {
      it = live.count(*it) ? std::next(it) : reported_.erase(it);
    }
    ignition::msgs::LaserScan scan;
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(info.simTime);
    scan.mutable_header()->mutable_stamp()->set_sec(seconds.count());
    scan.mutable_header()->mutable_stamp()->set_nsec(
      std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime - seconds).count());
    auto frame = scan.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value(frame_);
    scan.set_frame(frame_);
    const double increment = 2.0 * M_PI / samples_;
    scan.set_angle_min(-M_PI);
    scan.set_angle_max(-M_PI + (samples_ - 1) * increment);
    scan.set_angle_step(increment);
    scan.set_range_min(0.05);
    scan.set_range_max(max_range_);
    scan.set_count(samples_);
    scan.set_vertical_count(1);
    for (int i = 0; i < samples_; ++i) {
      double distance = std::numeric_limits<double>::infinity();
      const double yaw = pose.Rot().Yaw() - M_PI + i * increment;
      for (const auto &box : boxes) {
        distance = std::min(distance, projectedHit(
          box, pose.Pos(), yaw, min_height_, max_height_, max_range_));
      }
      scan.add_ranges(std::max(0.05, distance));
      scan.add_intensities(0.0);
    }
    publisher_.Publish(scan);
  }

private:
  bool LocalBounds(const sdf::Geometry &geometry, Box &box)
  {
    Vector half;
    if (auto shape = geometry.BoxShape()) {
      half = shape->Size() * 0.5;
    } else if (auto shape = geometry.CapsuleShape()) {
      // SDF capsule length is the cylindrical section between hemispheres.
      half = Vector(
        shape->Radius(), shape->Radius(), shape->Length() * 0.5 + shape->Radius());
    } else if (auto shape = geometry.CylinderShape()) {
      half = Vector(shape->Radius(), shape->Radius(), shape->Length() * 0.5);
    } else if (auto shape = geometry.SphereShape()) {
      half = Vector::One * shape->Radius();
    } else if (auto shape = geometry.EllipsoidShape()) {
      half = shape->Radii();
    } else if (auto shape = geometry.PlaneShape()) {
      half = Vector(shape->Size().X() * 0.5, shape->Size().Y() * 0.5, 0.001);
      ignition::math::Quaterniond rotation;
      rotation.From2Axes(Vector::UnitZ, shape->Normal());
      box = worldBounds(Box(-half, half), ignition::math::Pose3d(Vector::Zero, rotation));
      return true;
    } else if (geometry.Type() == sdf::GeometryType::POLYLINE) {
      const auto &polylines = geometry.PolylineShape();
      if (polylines.empty()) {
        return false;
      }
      bool first = true;
      Vector minimum;
      Vector maximum;
      for (const auto &polyline : polylines) {
        for (const auto &point : polyline.Points()) {
          const Vector bottom(point.X(), point.Y(), 0.0);
          const Vector top(point.X(), point.Y(), polyline.Height());
          if (first) {
            minimum = bottom;
            maximum = top;
            first = false;
          } else {
            minimum.Min(bottom);
            maximum.Max(top);
          }
        }
      }
      if (first) {
        return false;
      }
      box = Box(minimum, maximum);
      return true;
    } else if (auto shape = geometry.HeightmapShape()) {
      half = shape->Size() * 0.5;
      box = Box(shape->Position() - half, shape->Position() + half);
      return true;
    } else if (auto shape = geometry.MeshShape()) {
      auto path = sim::asFullPath(shape->Uri(), shape->FilePath());
      const auto resolved = ignition::common::findFile(path);
      if (!resolved.empty()) {
        path = resolved;
      }
      const auto mesh = ignition::common::MeshManager::Instance()->Load(path);
      if (!mesh) {
        return false;
      }
      // Whole-mesh bounds conservatively include any named submesh as well.
      const Vector a = mesh->Min() * shape->Scale();
      const Vector b = mesh->Max() * shape->Scale();
      Vector minimum = a;
      Vector maximum = a;
      minimum.Min(b);
      maximum.Max(b);
      box = Box(minimum, maximum);
      return true;
    } else {
      return false;
    }
    box = Box(-half, half);
    return true;
  }

  ignition::transport::Node transport_;
  ignition::transport::Node::Publisher publisher_;
  std::unordered_map<sim::Entity, Box> bounds_;
  std::unordered_set<sim::Entity> reported_;
  std::string model_name_, frame_;
  double rate_{20.0}, max_range_{3.5}, min_height_{0.03}, max_height_{0.6};
  double unknown_geometry_size_{1.0};
  double last_time_{-1.0};
  int samples_{720};
};
}  // namespace vector_rosbot_simulation

IGNITION_ADD_PLUGIN(vector_rosbot_simulation::ObstacleScan,
  ignition::gazebo::System, vector_rosbot_simulation::ObstacleScan::ISystemConfigure,
  vector_rosbot_simulation::ObstacleScan::ISystemPostUpdate)
