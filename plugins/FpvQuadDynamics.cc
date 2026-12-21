// FpvQuadDynamics: rotor and airframe aerodynamics for a small FPV quadcopter (gz-sim 8).
//
// ArduPilotPlugin (control type COMMAND) publishes a normalized throttle 0..1 per motor on a
// gz.msgs.Double topic. This system turns it into forces on the base link every physics step:
//
//   rotor speed   first-order lag towards cmd * max_rot_velocity (separate up/down time constants),
//                 plus an angular acceleration limit (motor torque limit)
//   thrust        k_T * w^2 * inflow, inflow = 1 - v_axial / pitch_speed (clamped): static thrust
//                 drops as air comes through the disk faster (climb, fast forward flight)
//   rotor drag    H-force opposing in-plane airflow, proportional to rotor speed
//   yaw reaction  k_Q * thrust (aerodynamic) + J_rotor * dw/dt (spin-up), against rotor spin
//   body drag     0.5 * rho * CdA * v|v| per body axis, linear angular damping
//
// Rotor joints are only spun for visuals (w / visual_slowdown). All forces are applied to the
// base link, whose centre of mass must be at its origin.
//
// Reset: a message on /model/<model>/reset (gz.msgs.Empty) puts the vehicle back at the pose it
// was spawned at, level and at rest, motors stopped (tools/reset_flight.py, key r in the FPV view).
//
// SDF (all values optional except <motor>):
//   <base_link>base_link</base_link>
//   <air_density>1.225</air_density>                     kg/m^3
//   <max_rot_velocity>3500</max_rot_velocity>            rad/s at cmd = 1
//   <thrust_constant>1.04e-6</thrust_constant>           N / (rad/s)^2
//   <torque_constant>0.016</torque_constant>             m (yaw torque per newton of thrust)
//   <time_constant_up>0.02</time_constant_up>            s
//   <time_constant_down>0.03</time_constant_down>        s
//   <max_rot_accel>40000</max_rot_accel>                 rad/s^2
//   <rotor_inertia>8e-6</rotor_inertia>                  kg m^2 (prop + motor bell)
//   <prop_pitch>0.109</prop_pitch>                       m per revolution
//   <rotor_drag>3e-5</rotor_drag>                        N / (rad/s * m/s)
//   <body_drag_area>0.010 0.012 0.025</body_drag_area>   Cd*A per body axis, m^2
//   <angular_drag>0 0 0</angular_drag>                   N m / (rad/s) per body axis
//   <visual_slowdown>20</visual_slowdown>
//   <motor>                                              one per rotor
//     <topic>/model/fpv_quad/motor_0/cmd</topic>
//     <joint>rotor_0_joint</joint>                       optional, for visuals
//     <position>0.0795 -0.0795 0.008</position>          rotor hub in base link frame, m
//     <direction>ccw</direction>                         spin seen from above: ccw | cw
//   </motor>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace fpvsim
{
using gz::math::Vector3d;

struct Motor
{
  std::string topic;
  std::string jointName;
  gz::sim::Entity joint{gz::sim::kNullEntity};
  Vector3d position;      // rotor hub, base link frame
  double direction{1.0};  // +1: spins about +z (CCW seen from above), -1: CW
  double cmd{0.0};        // normalized throttle 0..1 (written by transport callback)
  double omega{0.0};      // rotor speed, rad/s, >= 0
};

class FpvQuadDynamics : public gz::sim::System,
                        public gz::sim::ISystemConfigure,
                        public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    gz::sim::Model model(_entity);
    if (!model.Valid(_ecm))
    {
      gzerr << "[FpvQuadDynamics] must be attached to a model\n";
      return;
    }
    this->model = model;
    this->spawnPose = gz::sim::worldPose(_entity, _ecm);

    auto sdf = _sdf->Clone();
    const auto linkName = sdf->Get<std::string>("base_link", "base_link").first;
    this->link = gz::sim::Link(model.LinkByName(_ecm, linkName));
    if (!this->link.Valid(_ecm))
    {
      gzerr << "[FpvQuadDynamics] link [" << linkName << "] not found\n";
      return;
    }
    this->link.EnableVelocityChecks(_ecm, true);

    this->rho = sdf->Get<double>("air_density", this->rho).first;
    this->maxOmega = sdf->Get<double>("max_rot_velocity", this->maxOmega).first;
    this->kT = sdf->Get<double>("thrust_constant", this->kT).first;
    this->kQ = sdf->Get<double>("torque_constant", this->kQ).first;
    this->tauUp = sdf->Get<double>("time_constant_up", this->tauUp).first;
    this->tauDown = sdf->Get<double>("time_constant_down", this->tauDown).first;
    this->maxAccel = sdf->Get<double>("max_rot_accel", this->maxAccel).first;
    this->rotorInertia = sdf->Get<double>("rotor_inertia", this->rotorInertia).first;
    this->propPitch = sdf->Get<double>("prop_pitch", this->propPitch).first;
    this->rotorDrag = sdf->Get<double>("rotor_drag", this->rotorDrag).first;
    this->bodyDragArea = sdf->Get<Vector3d>("body_drag_area", this->bodyDragArea).first;
    this->angularDrag = sdf->Get<Vector3d>("angular_drag", this->angularDrag).first;
    this->visualSlowdown = sdf->Get<double>("visual_slowdown", this->visualSlowdown).first;

    for (auto elem = sdf->FindElement("motor"); elem; elem = elem->GetNextElement("motor"))
    {
      Motor m;
      m.topic = elem->Get<std::string>("topic");
      m.jointName = elem->Get<std::string>("joint", "").first;
      m.position = elem->Get<Vector3d>("position");
      const auto dir = elem->Get<std::string>("direction", "ccw").first;
      m.direction = (dir == "cw") ? -1.0 : 1.0;
      if (!m.jointName.empty())
      {
        m.joint = model.JointByName(_ecm, m.jointName);
        if (m.joint == gz::sim::kNullEntity)
          gzwarn << "[FpvQuadDynamics] joint [" << m.jointName << "] not found\n";
      }
      this->motors.push_back(m);
    }
    if (this->motors.empty())
    {
      gzerr << "[FpvQuadDynamics] no <motor> elements\n";
      return;
    }

    for (size_t i = 0; i < this->motors.size(); ++i)
    {
      std::function<void(const gz::msgs::Double &)> cb =
          [this, i](const gz::msgs::Double &_msg)
      {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->motors[i].cmd = _msg.data();
      };
      if (!this->node.Subscribe(this->motors[i].topic, cb))
        gzerr << "[FpvQuadDynamics] cannot subscribe to " << this->motors[i].topic << "\n";
    }

    const std::string resetTopic = "/model/" + model.Name(_ecm) + "/reset";
    std::function<void(const gz::msgs::Empty &)> resetCb =
        [this](const gz::msgs::Empty &) { this->resetRequested = true; };
    this->node.Subscribe(resetTopic, resetCb);

    gzmsg << "[FpvQuadDynamics] " << this->motors.size() << " motors, max "
          << this->maxOmega << " rad/s, static thrust "
          << this->kT * this->maxOmega * this->maxOmega << " N per motor\n";
    this->ready = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (dt <= 0.0)
      return;

    // Reset: hold the spawn pose at rest for a few steps (contacts and residual motion settle),
    // with the motors stopped.
    if (this->resetRequested.exchange(false))
    {
      this->resetSteps = 50;
      this->releaseAfterReset = true;
      gzmsg << "[FpvQuadDynamics] reset to spawn pose" << std::endl;
    }
    if (this->resetSteps > 0)
    {
      --this->resetSteps;
      this->model.SetWorldPoseCmd(_ecm, this->spawnPose);
      this->link.SetLinearVelocity(_ecm, Vector3d::Zero);
      this->link.SetAngularVelocity(_ecm, Vector3d::Zero);
      for (auto &m : this->motors)
      {
        m.omega = 0.0;
        if (m.joint != gz::sim::kNullEntity)
          this->SetJointVelocity(_ecm, m.joint, 0.0);
      }
      return;
    }
    if (this->releaseAfterReset)
    {
      // The velocity commands are components that stay on the link and keep pinning it at
      // zero velocity until removed (despite "current time step" in the API docs).
      _ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(this->link.Entity());
      _ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(this->link.Entity());
      this->releaseAfterReset = false;
    }

    const auto pose = this->link.WorldPose(_ecm);
    const auto linVel = this->link.WorldLinearVelocity(_ecm);
    const auto angVel = this->link.WorldAngularVelocity(_ecm);
    if (!pose || !linVel || !angVel)
      return;  // velocity components appear after the first physics step

    const auto &rot = pose->Rot();
    const Vector3d omegaBody = rot.RotateVectorReverse(*angVel);
    const Vector3d velBody = rot.RotateVectorReverse(*linVel);  // airspeed, no wind

    std::vector<double> cmds(this->motors.size());
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      for (size_t i = 0; i < this->motors.size(); ++i)
        cmds[i] = this->motors[i].cmd;
    }

    Vector3d force;   // body frame, about base link origin
    Vector3d torque;
    for (size_t i = 0; i < this->motors.size(); ++i)
    {
      auto &m = this->motors[i];

      // Motor/ESC response.
      const double target = std::clamp(cmds[i], 0.0, 1.0) * this->maxOmega;
      const double tau = target > m.omega ? this->tauUp : this->tauDown;
      double dOmega = (target - m.omega) * (1.0 - std::exp(-dt / tau));
      dOmega = std::clamp(dOmega, -this->maxAccel * dt, this->maxAccel * dt);
      m.omega = std::max(0.0, m.omega + dOmega);
      const double omegaDot = dOmega / dt;

      // Airflow through this rotor (body frame).
      const Vector3d vRotor = velBody + omegaBody.Cross(m.position);
      const double vAxial = vRotor.Z();  // > 0: air enters from above (climb, fast cruise)
      const double pitchSpeed = m.omega * this->propPitch / (2.0 * GZ_PI);
      double inflow = 1.0;
      if (pitchSpeed > 1e-3)
        inflow = std::clamp(1.0 - vAxial / pitchSpeed, 0.0, 1.3);

      const double thrust = this->kT * m.omega * m.omega * inflow;
      Vector3d f(0, 0, thrust);
      f -= this->rotorDrag * m.omega * Vector3d(vRotor.X(), vRotor.Y(), 0.0);

      force += f;
      torque += m.position.Cross(f);
      torque.Z() -= m.direction * (this->kQ * thrust + this->rotorInertia * omegaDot);

      if (m.joint != gz::sim::kNullEntity)
        this->SetJointVelocity(_ecm, m.joint, m.direction * m.omega / this->visualSlowdown);
    }

    // Airframe drag.
    for (int a = 0; a < 3; ++a)
    {
      force[a] -= 0.5 * this->rho * this->bodyDragArea[a] * velBody[a] * std::abs(velBody[a]);
      torque[a] -= this->angularDrag[a] * omegaBody[a];
    }

    this->link.AddWorldWrench(_ecm, rot.RotateVector(force), rot.RotateVector(torque));
  }

private:
  static void SetJointVelocity(gz::sim::EntityComponentManager &_ecm,
                               gz::sim::Entity _joint, double _vel)
  {
    auto comp = _ecm.Component<gz::sim::components::JointVelocityCmd>(_joint);
    if (comp)
      comp->Data() = {_vel};
    else
      _ecm.CreateComponent(_joint, gz::sim::components::JointVelocityCmd({_vel}));
  }

  gz::sim::Model model;
  gz::sim::Link link;
  gz::math::Pose3d spawnPose;
  std::atomic<bool> resetRequested{false};
  int resetSteps{0};
  bool releaseAfterReset{false};
  gz::transport::Node node;
  std::mutex mutex;
  std::vector<Motor> motors;
  bool ready{false};

  double rho{1.225};
  double maxOmega{3500.0};
  double kT{1.04e-6};
  double kQ{0.016};
  double tauUp{0.02};
  double tauDown{0.03};
  double maxAccel{40000.0};
  double rotorInertia{8e-6};
  double propPitch{0.109};
  double rotorDrag{3e-5};
  Vector3d bodyDragArea{0.010, 0.012, 0.025};
  Vector3d angularDrag{0.0, 0.0, 0.0};
  double visualSlowdown{20.0};
};
}  // namespace fpvsim

GZ_ADD_PLUGIN(fpvsim::FpvQuadDynamics,
              gz::sim::System,
              fpvsim::FpvQuadDynamics::ISystemConfigure,
              fpvsim::FpvQuadDynamics::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(fpvsim::FpvQuadDynamics, "fpvsim::FpvQuadDynamics")
