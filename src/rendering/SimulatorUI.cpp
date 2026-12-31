#include "rendering/SimulatorUI.hpp"
#include "simulation/CollisionSettings.hpp"
#include "simulation/SceneFactory.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
bool showCollisionsPanel = true;
} // namespace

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

void SimulatorUI::drawInspector(Simulation &simulation) {
  if (!showInspector)
    return;

  const auto &bodies = simulation.getBodies();

  auto it =
      std::find_if(bodies.begin(), bodies.end(), [this](const CelBody &body) {
        return body.id == selectedId;
      });

  ImGui::SetNextWindowSize(ImVec2(380, 400), ImGuiCond_FirstUseEver);

  if (ImGui::Begin("Body Inspector", &showInspector)) {
    if (it == bodies.end()) {
      ImGui::TextUnformatted("Select a body to inspect.");
      ImGui::End();
      return;
    }

    const CelBody &body = *it;

    if (editingId != body.id)
      loadBody(body);

    ImGui::Text("ID: %d", body.id);
    ImGui::Text("Selected: %s", body.name.c_str());

    ImGui::Separator();

    ImGui::TextUnformatted("Live telemetry");

    ImGui::Text("Position: %.3f, %.3f, %.3f", body.position.x, body.position.y,
                body.position.z);

    ImGui::Text("Velocity: %.3f, %.3f, %.3f", body.velocity.x, body.velocity.y,
                body.velocity.z);

    ImGui::Text("Acceleration: %.3f, %.3f, %.3f", body.acceleration.x,
                body.acceleration.y, body.acceleration.z);

    ImGui::Separator();

    ImGui::TextUnformatted("Edit properties");

    ImGui::InputText("Name", bodyName, sizeof(bodyName));

    ImGui::InputDouble("Mass", &mass, 0.1, 1.0, "%.3f");
    ImGui::InputDouble("Radius", &radius, 0.1, 1.0, "%.3f");

    editVector("Position", position, 0.1f);
    editVector("Velocity", velocity, 0.01f);

    const bool valid = bodyName[0] != '\0' && std::isfinite(mass) &&
                       std::isfinite(radius) && mass > 0.0 && radius > 0.0 &&
                       validVector(position) && validVector(velocity);

    ImGui::BeginDisabled(!valid);

    if (ImGui::Button("Apply Changes")) {
      CelBody updated = body;

      updated.name = bodyName;
      updated.mass = mass;
      updated.radius = radius;

      updated.position = Vec3{position[0], position[1], position[2]};

      updated.velocity = Vec3{velocity[0], velocity[1], velocity[2]};

      simulation.updateBody(selectedId, updated);
    }

    ImGui::EndDisabled();

    ImGui::SameLine();

    if (ImGui::Button("Reload Values"))
      loadBody(body);

    ImGui::Separator();

    if (ImGui::Button("Delete Body"))
      ImGui::OpenPopup("Confirm deletion");

    if (ImGui::BeginPopupModal("Confirm deletion", nullptr,
                               ImGuiWindowFlags_AlwaysAutoResize)) {
      ImGui::TextUnformatted("Remove this body from the simulation?");

      if (ImGui::Button("Delete")) {
        simulation.removeBody(selectedId);
        selectedId = -1;
        editingId = -1;

        ImGui::CloseCurrentPopup();
      }

      ImGui::SameLine();

      if (ImGui::Button("Cancel"))
        ImGui::CloseCurrentPopup();

      ImGui::EndPopup();
    }
  }

  ImGui::End();
}

static void drawCollisionsPanel(Simulation &simulation) {
  if (!showCollisionsPanel)
    return;

  ImGui::SetNextWindowSize(ImVec2(360, 310), ImGuiCond_FirstUseEver);

  if (ImGui::Begin("Collisions", &showCollisionsPanel)) {
    CollisionSettings settings = simulation.getCollisionSettings();
    bool changed = false;

    if (ImGui::Checkbox("Collision Detection", &settings.enabled)) {
      changed = true;
    }

    ImGui::BeginDisabled(!settings.enabled);

    const char *modeLabels[] = {
        "Automatic",
        "Always Merge",
        "Always Bounce",
        "Always Fragment",
    };
    int modeIndex = static_cast<int>(settings.responseMode);
    if (ImGui::Combo("Response Mode", &modeIndex, modeLabels,
                     IM_ARRAYSIZE(modeLabels))) {
      settings.responseMode = static_cast<CollisionResponseMode>(modeIndex);
      changed = true;
    }

    float restitution = static_cast<float>(settings.restitution);
    if (ImGui::SliderFloat("Restitution", &restitution, 0.0f, 1.0f, "%.2f")) {
      settings.restitution = static_cast<double>(restitution);
      changed = true;
    }

    float fragThreshold = static_cast<float>(settings.fragmentationThreshold);
    if (ImGui::SliderFloat("Fragmentation Threshold", &fragThreshold, 0.5f,
                           10.0f, "%.2f")) {
      settings.fragmentationThreshold = static_cast<double>(fragThreshold);
      changed = true;
    }

    int maxIterations = settings.maxCollisionIterations;
    if (ImGui::SliderInt("Max Iterations", &maxIterations, 1, 64)) {
      settings.maxCollisionIterations = maxIterations;
      changed = true;
    }

    ImGui::EndDisabled();

    if (changed) {
      simulation.setCollisionSettings(settings);
    }

    ImGui::Separator();
    ImGui::Text("Dropped Iterations: %zu",
                simulation.getDroppedCollisionIterations());

    const auto &events = simulation.getCollisionEvents();
    ImGui::Text("Events Recorded: %zu", events.size());

    if (ImGui::Button("Clear Events")) {
      simulation.clearCollisionEvents();
    }

    if (!events.empty()) {
      const auto &last = events.back();
      ImGui::Separator();
      ImGui::Text("Last: %s + %s (t=%.2f)", last.bodyAName.c_str(),
                  last.bodyBName.c_str(), last.time);
      ImGui::Text("Impact Param b_n: %.3f", last.impact.impactParameter);
      ImGui::Text("dKE: %.3f", last.impact.kineticEnergyDelta);
      const Vec3 dP =
          last.impact.totalMomentumAfter - last.impact.totalMomentumBefore;
      ImGui::Text("|dP|: %.3f", dP.length());
    }
  }

  ImGui::End();
}

void SimulatorUI::draw(Simulation &simulation) {
  drawControls(simulation);
  drawBodyList(simulation);
  drawInspector(simulation);
  drawCreateWindow(simulation);
  drawCollisionsPanel(simulation);
  if (ImGui::BeginMainMenuBar()) {
    if (ImGui::BeginMenu("Scene")) {
      if (ImGui::MenuItem("Starter System")) {
        loadPreset(simulation, ScenePreset::StarterSystem);
      }

      if (ImGui::MenuItem("Binary Star")) {
        loadPreset(simulation, ScenePreset::BinaryStar);
      }

      ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Panels")) {
      ImGui::MenuItem("Controls", nullptr, &showControls);
      ImGui::MenuItem("Inspector", nullptr, &showInspector);
      ImGui::MenuItem("Collisions", nullptr, &showCollisionsPanel);

      ImGui::EndMenu();
    }

    ImGui::EndMainMenuBar();
  }
}

void SimulatorUI::loadPreset(Simulation &simulation, ScenePreset preset) {
  const auto newBodies = SceneFactory::createScene(preset);

  std::vector<int> ids;

  for (const auto &body : simulation.getBodies())
    ids.push_back(body.id);

  for (int id : ids)
    simulation.removeBody(id);

  for (const auto &body : newBodies)
    simulation.addBody(body);

  simulation.saveInitialState();
  simulation.reset();
  selectedId = -1;
  editingId = -1;
}