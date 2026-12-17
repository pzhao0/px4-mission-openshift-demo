#include "Footprint.hh"

#include <atomic>
#include <cmath>
#include <mutex>

#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Marker.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/gui/GuiSystem.hh>
#include <sdf/Camera.hh>

using namespace gz;

constexpr char cameraLink[] = "x500_mono_cam_down_0::camera_link";

struct CameraProjection
{
  math::Pose3d sensorInLink;
  double halfWidth;
  double halfHeight;
};

class CameraFov : public sim::GuiSystem
{
  Q_OBJECT

public:
  void LoadConfig(const tinyxml2::XMLElement *) override
  {
    gui::App()->findChild<gui::MainWindow *>()->installEventFilter(this);
  }

  Q_INVOKABLE void setShown(bool value) { shown = value; }

  void Update(const sim::UpdateInfo &, sim::EntityComponentManager &ecm) override
  {
    // Read the live sensor configuration; the simulator resizes the camera at startup.
    std::optional<CameraProjection> current;
    ecm.Each<sim::components::Camera, sim::components::Pose>(
        [&](sim::Entity entity, const sim::components::Camera *sensor,
            const sim::components::Pose *pose)
        {
          const auto *camera = sensor->Data().CameraSensor();
          const auto name = sim::scopedName(entity, ecm, "::", false);
          if (!camera || !camera->ImageWidth() || !camera->ImageHeight() ||
              sim::removeParentScope(name, "::") != std::string(cameraLink) + "::camera")
            return true;
          const double w = std::tan(camera->HorizontalFov().Radian() / 2);
          current = CameraProjection{pose->Data(), w, w * camera->ImageHeight() / camera->ImageWidth()};
          return false;
        });
    std::lock_guard<std::mutex> lock(mutex);
    projection = current;
  }

protected:
  bool eventFilter(QObject *object, QEvent *event) override
  {
    if (event->type() == gui::events::Render::kType)
      render();
    return GuiSystem::eventFilter(object, event);
  }

private:
  void render()
  {
    std::optional<CameraProjection> camera;
    {
      std::lock_guard<std::mutex> lock(mutex);
      camera = projection;
    }
    if (visual)
      visual->SetVisible(false);
    if (!shown || !camera)
      return;
    const auto scene = rendering::sceneFromFirstRenderEngine();
    const auto link = scene ? scene->VisualByName(cameraLink) : nullptr;
    if (!link)
      return;
    const auto pose = link->WorldPose() * camera->sensorInLink;
    auto corners = groundFootprint(pose, camera->halfWidth, camera->halfHeight);
    if (!corners)
      return;

    const math::Color cyan(0, 1, 1);
    if (!visual)
    {
      visual = scene->CreateVisual();
      lines = scene->CreateMarker();
      auto material = scene->CreateMaterial();
      material->SetEmissive(cyan);
      material->SetDiffuse(cyan);
      material->SetLightingEnabled(false);
      lines->SetType(rendering::MT_LINE_LIST);
      lines->SetMaterial(material, false);
      visual->AddGeometry(lines);
      scene->RootVisual()->AddChild(visual);
    }
    // A small rendering offset keeps the perimeter above the textured floor.
    for (auto &corner : *corners)
      corner.Z() += 0.002;
    lines->ClearPoints();
    for (size_t i = 0; i < corners->size(); ++i)
    {
      lines->AddPoint(pose.Pos(), cyan);
      lines->AddPoint((*corners)[i], cyan);
      lines->AddPoint((*corners)[i], cyan);
      lines->AddPoint((*corners)[(i + 1) % corners->size()], cyan);
    }
    visual->SetVisible(true);
  }

  std::atomic<bool> shown{false};
  std::mutex mutex;
  std::optional<CameraProjection> projection;
  rendering::VisualPtr visual;
  rendering::MarkerPtr lines;
};

GZ_ADD_PLUGIN(CameraFov, gz::gui::Plugin)
#include "CameraFov.moc"
