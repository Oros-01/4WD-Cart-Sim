// Gazebo Classic client plugin. Only the rendered view depends on the camera mode.
#include <fstream>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/rendering/RenderingIface.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <gazebo/rendering/Visual.hh>

namespace gazebo {
class RoverView : public SystemPlugin {
 public:
  void Load(int, char **) override {
    connection = event::Events::ConnectPreRender([this]() { Update(); });
  }

 private:
  void Update() {
    if (frame++ % 5 == 0) {
      std::ifstream input("/tmp/rover_view_mode");
      int value;
      if (input >> value) mode = value;
    }
    if (mode == 3) return;
    auto scene = rendering::get_scene();
    if (!scene || !scene->UserCameraCount()) return;
    auto rover = scene->GetVisual("rover::base_link");
    if (!rover) return;
    auto camera = scene->GetUserCamera(0);
    if (!camera) return;
    auto body = rover->WorldPose();
    ignition::math::Quaterniond heading(0, 0, body.Rot().Yaw());
    ignition::math::Vector3d target(0.08, 0, -0.035);
    ignition::math::Vector3d offset(-1.28, -1.60, 0.79);
    if (mode == 1 || mode == 2) {
      double side = mode == 1 ? 1.0 : -1.0;
      target.Set(side * 0.5, -0.14, -0.065);
      offset.Set(side * 0.82, -0.34, 0.20);
    }
    auto eye = body.Pos() + heading.RotateVector(target + offset);
    auto ray = heading.RotateVector(-offset);
    camera->SetWorldPose(ignition::math::Pose3d(eye,
        ignition::math::Quaterniond(0, atan2(-ray.Z(), hypot(ray.X(), ray.Y())),
                                    atan2(ray.Y(), ray.X()))));
  }

  event::ConnectionPtr connection;
  int mode = 0;
  unsigned frame = 0;
};
GZ_REGISTER_SYSTEM_PLUGIN(RoverView)
}
