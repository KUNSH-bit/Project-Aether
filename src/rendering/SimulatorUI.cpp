#include "rendering/SimulatorUI.hpp"
#include "simulation/SceneFactory.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

void SimulatorUI::setSelectedId(int id) { selectedId = id; }

int SimulatorUI::getSelectedId() const { return selectedId; }

void SimulatorUI::loadBody(const CelBody &body) {
  editingId = body.id;
  std::snprintf(bodyName, sizeof(bodyName), "%s", body.name.c_str());
  mass = body.mass;
  radius = body.radius;
  position[0] = body.position.x;
  position[1] = body.position.y;
  position[2] = body.position.z;
  velocity[0] = body.velocity.x;
  velocity[1] = body.velocity.y;
  velocity[2] = body.velocity.z;
}

void SimulatorUI::resetEditor() {
  editingId = -1;
  std::snprintf(bodyName, sizeof(bodyName), "%s", "New Body");
  mass = 1.0;
  radius = 0.5;
  for (int i = 0; i < 3; ++i) {
    position[i] = 0.0;
    velocity[i] = 0.0;
  }
}

void SimulatorUI::drawControls(Simulation &simulation) {
  if (!showControls)
    return;

  ImGui::SetNextWindowSize(ImVec2(330, 250), ImGuiCond_FirstUseEver);

  if (ImGui::Begin("Simulation Controls", &showControls)) {
    ImGui::Text("Elapsed time: %.3f", simulation.getElapsedTime());
    ImGui::Text("Bodies: %zu", simulation.getBodies().size());
    ImGui::Separator();

    if (ImGui::Button(simulation.isPaused() ? "Resume" : "Pause")) {
      simulation.togglePause();
    }

    ImGui::SameLine();
    ImGui::BeginDisabled(!simulation.isPaused());

    if (ImGui::Button("Step"))
      simulation.stepOnce();

    ImGui::EndDisabled();
    ImGui::SameLine();

    if (ImGui::Button("Reset")) {
      simulation.reset();
      selectedId = -1;
      editingId = -1;
    }

    float timeScale = static_cast<float>(simulation.getTimeScale());

    if (ImGui::SliderFloat("Time scale", &timeScale, 0.1f, 10.0f, "%.2fx")) {
      simulation.setTimeScale(timeScale);
    }

    ImGui::Separator();

    if (ImGui::Button("0.5x"))
      simulation.setTimeScale(0.5);

    ImGui::SameLine();

    if (ImGui::Button("1x"))
      simulation.setTimeScale(1.0);

    ImGui::SameLine();

    if (ImGui::Button("2x"))
      simulation.setTimeScale(2.0);

    ImGui::SameLine();

    if (ImGui::Button("5x"))
      simulation.setTimeScale(5.0);
  }

  ImGui::End();
}

void SimulatorUI::drawBodyList(Simulation &simulation) {
  ImGui::SetNextWindowSize(ImVec2(290, 320), ImGuiCond_FirstUseEver);

  if (ImGui::Begin("Celestial Bodies")) {
    if (ImGui::Button("Create Body")) {
      resetEditor();
      showCreateWindow = true;
    }

    ImGui::Separator();

    for (const auto &body : simulation.getBodies()) {
      ImGui::PushID(body.id);
      const bool selected = selectedId == body.id;
      if (ImGui::Selectable(body.name.c_str(), selected)) {
        selectedId = body.id;
        editingId = -1;
        showInspector = true;
      }
      ImGui::PopID();
    }
  }

  ImGui::End();
}

static bool validVector(const double v[3]) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

static void editVector(const char *label, double v[3], float speed) {
  ImGui::DragScalarN(label, ImGuiDataType_Double, v, 3, speed, nullptr, nullptr,
                     "%.3f");
}

void SimulatorUI::drawCreateWindow(Simulation &simulation) {
  if (!showCreateWindow)
    return;

  ImGui::SetNextWindowSize(ImVec2(420, 340), ImGuiCond_FirstUseEver);

  if (ImGui::Begin("Create Celestial Body", &showCreateWindow)) {
    ImGui::InputText("Name", bodyName, sizeof(bodyName));

    ImGui::InputDouble("Mass", &mass, 0.1, 1.0, "%.3f");
    ImGui::InputDouble("Radius", &radius, 0.1, 1.0, "%.3f");

    ImGui::Separator();

    editVector("Position", position, 0.1f);
    editVector("Velocity", velocity, 0.01f);

    const bool valid = bodyName[0] != '\0' && std::isfinite(mass) &&
                       std::isfinite(radius) && mass > 0.0 && radius > 0.0 &&
                       validVector(position) && validVector(velocity);

    if (!valid) {
      ImGui::TextUnformatted(
          "Enter a name and valid positive mass and radius.");
    }

    ImGui::BeginDisabled(!valid);

    if (ImGui::Button("Add Body")) {
      const int id = simulation.getNextBodyId();
      const Vec3 pos{position[0], position[1], position[2]};
      const Vec3 vel{velocity[0], velocity[1], velocity[2]};

      CelBody body(id, bodyName, mass, radius, pos, vel);
      simulation.addBody(body);

      selectedId = id;
      editingId = -1;
      showInspector = true;
      showCreateWindow = false;
    }

    ImGui::EndDisabled();
    ImGui::SameLine();

    if (ImGui::Button("Cancel"))
      showCreateWindow = false;
  }

  ImGui::End();
}