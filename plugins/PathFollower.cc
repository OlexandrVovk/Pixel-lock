// PathFollower: moves a model along a closed polyline at constant speed (gz-sim 8).
//
// Used for the moving CV targets in the FPV world (cars, a walker). Kinematic: the pose is
// commanded every step and the model faces its direction of travel, so physics never pushes
// it around. Give such models no collisions and gravity off.
//
// SDF:
//   <speed>10</speed>          m/s along the path
//   <start>0.25</start>        initial position as a fraction of the path length (0..1)
//   <z>0</z>                   height of the model origin
//   <path>x0 y0 x1 y1 ...</path>  closed loop in world coordinates (the last point joins the first)

#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector2.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace fpvsim
{
class PathFollower : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    this->model = gz::sim::Model(_entity);
    auto sdf = _sdf->Clone();
    this->speed = sdf->Get<double>("speed", this->speed).first;
    this->z = sdf->Get<double>("z", this->z).first;
    const double start = sdf->Get<double>("start", 0.0).first;

    std::istringstream in(sdf->Get<std::string>("path", "").first);
    double x, y;
    while (in >> x >> y)
      this->points.emplace_back(x, y);
    if (this->points.size() < 2)
    {
      gzerr << "[PathFollower] " << this->model.Name(_ecm) << ": <path> needs 2+ points\n";
      return;
    }
    // Cumulative length at each point, closing the loop back to the first one.
    this->cumulative.push_back(0.0);
    for (size_t i = 0; i < this->points.size(); ++i)
    {
      const auto &a = this->points[i];
      const auto &b = this->points[(i + 1) % this->points.size()];
      this->cumulative.push_back(this->cumulative.back() + a.Distance(b));
    }
    this->length = this->cumulative.back();
    this->s = std::fmod(start, 1.0) * this->length;
    this->ready = this->length > 0.0;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    this->s = std::fmod(this->s + this->speed * dt, this->length);

    // Segment containing s (paths are short: a linear scan is fine).
    size_t i = 0;
    while (i + 1 < this->cumulative.size() - 1 && this->cumulative[i + 1] <= this->s)
      ++i;
    const auto &a = this->points[i];
    const auto &b = this->points[(i + 1) % this->points.size()];
    const double segLen = this->cumulative[i + 1] - this->cumulative[i];
    const double t = segLen > 0 ? (this->s - this->cumulative[i]) / segLen : 0.0;
    const gz::math::Vector2d p = a + (b - a) * t;
    const double yaw = std::atan2(b.Y() - a.Y(), b.X() - a.X());
    this->model.SetWorldPoseCmd(_ecm, gz::math::Pose3d(p.X(), p.Y(), this->z, 0, 0, yaw));
  }

private:
  gz::sim::Model model;
  std::vector<gz::math::Vector2d> points;
  std::vector<double> cumulative;
  double length{0.0};
  double s{0.0};
  double speed{5.0};
  double z{0.0};
  bool ready{false};
};
}  // namespace fpvsim

GZ_ADD_PLUGIN(fpvsim::PathFollower,
              gz::sim::System,
              fpvsim::PathFollower::ISystemConfigure,
              fpvsim::PathFollower::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(fpvsim::PathFollower, "fpvsim::PathFollower")
