#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>

namespace wolf_sim = gz::sim;
#define WOLF_ADD_PLUGIN GZ_ADD_PLUGIN
#define WOLF_ADD_PLUGIN_ALIAS GZ_ADD_PLUGIN_ALIAS

namespace wolf::sim::systems
{

class JointPositionReset final
    : public wolf_sim::System,
      public wolf_sim::ISystemConfigure,
      public wolf_sim::ISystemPreUpdate
{
  public: void Configure(
              const wolf_sim::Entity &_entity,
              const std::shared_ptr<const sdf::Element> &_sdf,
              wolf_sim::EntityComponentManager &_ecm,
              wolf_sim::EventManager & /*_eventMgr*/) override
  {
    this->model = wolf_sim::Model(_entity);
    if (!this->model.Valid(_ecm))
    {
      std::cerr << "[wolf_joint_position_reset_system] Attached entity is not a model."
                << std::endl;
      this->done = true;
      return;
    }

    if (!_sdf)
    {
      std::cerr << "[wolf_joint_position_reset_system] Missing plugin SDF."
                << std::endl;
      this->done = true;
      return;
    }

    if (!_sdf->HasElement("joint"))
    {
      this->done = true;
      return;
    }

    for (auto jointElem = _sdf->FindElement("joint");
         jointElem;
         jointElem = jointElem->GetNextElement("joint"))
    {
      if (!jointElem->HasElement("name") || !jointElem->HasElement("position"))
      {
        std::cerr << "[wolf_joint_position_reset_system] Ignoring malformed joint entry."
                  << std::endl;
        continue;
      }

      const auto jointName = jointElem->Get<std::string>("name");
      const auto position = jointElem->Get<double>("position");
      const bool releaseWithBase = jointElem->Get<bool>("release_with_base", false).first;
      this->jointPositions.emplace(jointName, JointReset{position, releaseWithBase});
    }

    if (this->jointPositions.empty())
    {
      this->done = true;
      return;
    }

    if (_sdf->HasElement("hold_iterations"))
    {
      auto holdIterations = _sdf->Get<int>("hold_iterations");
      if (holdIterations > 0)
      {
        this->holdIterations = static_cast<std::size_t>(holdIterations);
      }
    }

    if (_sdf->HasElement("settle_iterations"))
    {
      auto settleIterations = _sdf->Get<int>("settle_iterations");
      if (settleIterations > 0)
      {
        this->settleIterations = static_cast<std::size_t>(settleIterations);
      }
    }

    if (_sdf->HasElement("position_tolerance"))
    {
      auto tolerance = _sdf->Get<double>("position_tolerance");
      if (tolerance > 0.0)
      {
        this->positionTolerance = tolerance;
      }
    }

    this->maxApplyIterations = std::max(this->holdIterations * 2u, this->holdIterations + this->settleIterations);
    if (_sdf->HasElement("base_reset_pose"))
    {
      this->spawnPose = _sdf->Get<gz::math::Pose3d>("base_reset_pose");
      this->stagedReset = true;
    }
  }

  public: void PreUpdate(
              const wolf_sim::UpdateInfo &_info,
              wolf_sim::EntityComponentManager &_ecm) override
  {
    if (this->done || (this->stagedReset && _info.paused))
    {
      return;
    }

    std::vector<std::string> missingJoints;
    for (const auto &[jointName, reset] : this->jointPositions)
    {
      (void) reset;
      const auto jointEntity = this->model.JointByName(_ecm, jointName);
      if (jointEntity == wolf_sim::kNullEntity)
      {
        missingJoints.push_back(jointName);
        continue;
      }
    }

    if (missingJoints.empty())
    {
      if (this->spawnPose && !this->holdBase(_info.simTime, _ecm))
      {
        std::cerr << "[wolf_joint_position_reset_system] Base and leg reset could not settle in time." << std::endl;
        this->finish(_ecm);
        return;
      }

      bool allWithinTolerance = true;

      for (const auto &[jointName, reset] : this->jointPositions)
      {
        const auto jointEntity = this->model.JointByName(_ecm, jointName);
        if (jointEntity == wolf_sim::kNullEntity)
        {
          allWithinTolerance = false;
          continue;
        }

        wolf_sim::Joint joint(jointEntity);
        joint.EnablePositionCheck(_ecm, true);
        joint.ResetPosition(_ecm, {reset.position});
        joint.ResetVelocity(_ecm, {0.0});

        const auto currentPosition = joint.Position(_ecm);
        if (!currentPosition || currentPosition->empty())
        {
          allWithinTolerance = false;
          continue;
        }

        const auto error = std::abs(currentPosition->front() - reset.position);
        if (!std::isfinite(error) || error > this->positionTolerance)
        {
          allWithinTolerance = false;
        }
      }

      if (!this->startedApplying)
      {
        std::clog << "[wolf_joint_position_reset_system] Applying "
                  << this->jointPositions.size()
                  << " initial joint position reset(s) for "
                  << this->holdIterations << " iteration(s) minimum."
                  << " Tolerance: " << this->positionTolerance
                  << ", settle iterations: " << this->settleIterations
                  << "." << std::endl;
        this->startedApplying = true;
      }

      ++this->appliedIterations;
      if (allWithinTolerance)
      {
        ++this->convergedIterations;
      }
      else
      {
        this->convergedIterations = 0;
      }

      if (this->spawnPose && this->convergedIterations >= this->settleIterations)
      {
        this->releaseBase(_ecm);
        for (auto joint = this->jointPositions.begin(); joint != this->jointPositions.end();)
        {
          if (joint->second.releaseWithBase)
          {
            joint = this->jointPositions.erase(joint);
          }
          else
          {
            ++joint;
          }
        }
        std::clog << "[wolf_joint_position_reset_system] Released base and legs at simulation time "
                  << std::chrono::duration<double>(_info.simTime).count() << " s." << std::endl;
      }

      if (this->appliedIterations >= this->holdIterations &&
          this->convergedIterations >= this->settleIterations)
      {
        std::clog << "[wolf_joint_position_reset_system] Applied "
                  << this->jointPositions.size()
                  << " initial joint position reset(s)." << std::endl;
        this->finish(_ecm);
      }
      else if (this->appliedIterations >= this->maxApplyIterations)
      {
        std::cerr << "[wolf_joint_position_reset_system] Stopping after "
                  << this->appliedIterations
                  << " iterations without stable convergence." << std::endl;
        this->finish(_ecm);
      }
      return;
    }

    if (this->heldBase != wolf_sim::kNullEntity)
    {
      std::cerr << "[wolf_joint_position_reset_system] A joint disappeared during the base and leg reset." << std::endl;
      this->finish(_ecm);
      return;
    }

    ++this->attempts;
    if (this->attempts == 1 || this->attempts % 50 == 0)
    {
      std::cerr << "[wolf_joint_position_reset_system] Waiting for "
                << missingJoints.size()
                << " joint(s) to appear in the model." << std::endl;
    }

    if (this->attempts >= 1000)
    {
      std::cerr << "[wolf_joint_position_reset_system] Giving up after "
                << this->attempts << " attempts." << std::endl;
      this->finish(_ecm);
    }
  }

  private: struct JointReset
  {
    double position;
    bool releaseWithBase;
  };

  private: bool holdBase(std::chrono::steady_clock::duration _simTime,
                         wolf_sim::EntityComponentManager &_ecm)
  {
    if (this->heldBase == wolf_sim::kNullEntity)
    {
      const auto base = this->model.CanonicalLink(_ecm);
      if (!wolf_sim::Link(base).Valid(_ecm) ||
          _ecm.Component<wolf_sim::components::LinearVelocityCmd>(base) ||
          _ecm.Component<wolf_sim::components::AngularVelocityCmd>(base))
      {
        return false;
      }
      this->heldBase = base;
      this->baseHoldStarted = _simTime;
    }
    // The controller needs 500 ms of settled measurements before INIT.
    if (_simTime < this->baseHoldStarted ||
        _simTime - this->baseHoldStarted >= std::chrono::milliseconds(250))
    {
      return false;
    }

    // Keep the body at the requested pose while the leg resets override
    // contact response. Once the legs converge, let physics settle the body.
    const wolf_sim::Link base(this->heldBase);
    base.SetLinearVelocity(_ecm, gz::math::Vector3d::Zero);
    base.SetAngularVelocity(_ecm, gz::math::Vector3d::Zero);
    this->model.SetWorldPoseCmd(_ecm, *this->spawnPose);
    return true;
  }

  private: void releaseBase(wolf_sim::EntityComponentManager &_ecm)
  {
    if (this->heldBase != wolf_sim::kNullEntity)
    {
      // Gazebo clears velocity values but retains the command components.
      _ecm.RemoveComponent<wolf_sim::components::LinearVelocityCmd>(this->heldBase);
      _ecm.RemoveComponent<wolf_sim::components::AngularVelocityCmd>(this->heldBase);
      this->heldBase = wolf_sim::kNullEntity;
    }
    this->spawnPose.reset();
  }

  private: void finish(wolf_sim::EntityComponentManager &_ecm)
  {
    this->releaseBase(_ecm);
    this->done = true;
  }

  private: wolf_sim::Model model;
  private: wolf_sim::Entity heldBase{wolf_sim::kNullEntity};
  private: std::chrono::steady_clock::duration baseHoldStarted{};
  private: std::optional<gz::math::Pose3d> spawnPose;
  private: std::unordered_map<std::string, JointReset> jointPositions;
  private: std::size_t attempts{0};
  private: std::size_t holdIterations{10000};
  private: std::size_t settleIterations{100};
  private: std::size_t maxApplyIterations{20000};
  private: std::size_t appliedIterations{0};
  private: std::size_t convergedIterations{0};
  private: double positionTolerance{0.02};
  private: bool stagedReset{false};
  private: bool startedApplying{false};
  private: bool done{false};
};

}  // namespace wolf::sim::systems

WOLF_ADD_PLUGIN(
    wolf::sim::systems::JointPositionReset,
    wolf_sim::System,
    wolf_sim::ISystemConfigure,
    wolf_sim::ISystemPreUpdate)

WOLF_ADD_PLUGIN_ALIAS(
    wolf::sim::systems::JointPositionReset,
    "wolf::sim::systems::JointPositionReset")
