// Keep a freely orbiting, zoomable user camera centered on the drone.
#include <atomic>
#include <cmath>
#include <functional>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/rendering/rendering.hh>
#include <gazebo/transport/transport.hh>

namespace gazebo
{
class DroneOrbitCameraPlugin : public VisualPlugin
{
  public: void Load(rendering::VisualPtr visual, sdf::ElementPtr) override
  {
    this->visual = visual;
    this->node.reset(new transport::Node());
    this->node->Init(visual->GetScene()->Name());
    this->guiSub = this->node->Subscribe("~/gui", &DroneOrbitCameraPlugin::OnGui, this);
    this->update = event::Events::ConnectPreRender(
        std::bind(&DroneOrbitCameraPlugin::OnFrame, this));
  }

  private: void OnGui(ConstGUIPtr &msg)
  {
    if (msg->has_camera() && msg->camera().has_track() &&
        msg->camera().track().name() == "iris_demo")
      this->reset = true;
  }

  private: void OnFrame()
  {
    const auto scene = this->visual->GetScene();
    if (scene->UserCameraCount() == 0)
      return;  // Never affect headless / sensor cameras.
    const auto camera = scene->GetUserCamera(0);
    if (!camera || !camera->Initialized())
      return;
    const auto target = this->visual->WorldPose().Pos();
    // Native fixed-distance tracking undoes mouse zoom. Own translation only;
    // Gazebo's normal orbit controller continues to handle mouse movements.
    if (camera->TrackedVisual())
      camera->TrackVisual("");
    if (this->reset.exchange(false))
    {
      camera->SetViewController("orbit");
      const auto offset = ignition::math::Vector3d(-2.5, -2.5, 1.8);
      const double yaw = std::atan2(-offset.Y(), -offset.X());
      const double pitch = std::atan2(offset.Z(), std::hypot(offset.X(), offset.Y()));
      camera->SetWorldPose(ignition::math::Pose3d(target + offset,
          ignition::math::Quaterniond(0, pitch, yaw)));
      this->previousTarget = target;
    }
    auto position = camera->WorldPosition() + target - this->previousTarget;
    auto offset = position - target;
    if (offset.Length() < 0.35)
    {
      offset = ignition::math::Vector3d(-0.25, -0.25, 0.2);
      position = target + offset;
    }
    camera->SetWorldPosition(position);
    camera->SetFocalPoint(target);
    const auto direction = target - position;
    camera->SetWorldRotation(ignition::math::Quaterniond(0,
        std::atan2(-direction.Z(), std::hypot(direction.X(), direction.Y())),
        std::atan2(direction.Y(), direction.X())));
    this->previousTarget = target;
  }

  private: rendering::VisualPtr visual;
  private: transport::NodePtr node;
  private: transport::SubscriberPtr guiSub;
  private: event::ConnectionPtr update;
  private: ignition::math::Vector3d previousTarget;
  private: std::atomic<bool> reset{true};
};
GZ_REGISTER_VISUAL_PLUGIN(DroneOrbitCameraPlugin)
}
