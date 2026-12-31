#include "rendering/Renderer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <SFML/Window/Context.hpp>
#include <imgui-SFML.h>
#include <imgui.h>

namespace {

float smoothstepFloat(float edge0, float edge1, float x) {
  const float t =
      std::clamp((x - edge0) / std::max(edge1 - edge0, 1e-6f), 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}

Mat4 buildTidalScaleMatrix(const Vec3 &primaryPos, const Vec3 &secondaryPos,
                           double baseRadius, double progress) {
  const Vec3 axis = primaryPos - secondaryPos;
  const double dist = axis.length();
  const Vec3 dir = (dist > 1e-6) ? (axis / dist) : Vec3{1.0, 0.0, 0.0};

  // Stretch along the tidal axis mid-infall, then compress as it sinks into the
  // core.
  const double tidalEnvelope =
      std::sin(std::clamp(progress, 0.0, 1.0) * 3.14159265);
  const double stretch = 1.0 + 0.85 * tidalEnvelope;
  const double squash = 1.0 / std::sqrt(stretch);
  const double shrink = std::max(0.15, 1.0 - 0.75 * progress * progress);

  const double r = std::max(baseRadius * shrink, 0.25);
  const Vec3 scaleVec{r * squash, r * squash, r * stretch};

  // Align local +Z with the tidal infall direction using a safe reference axis.
  const Vec3 upRef =
      (std::abs(dir.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
  const Vec3 right = upRef.cross(dir).normalized();
  const Vec3 up = dir.cross(right).normalized();

  // Build column-major basis; replace with Mat4 setters/constructor if
  // available.
  float m[16] = {
      static_cast<float>(right.x * scaleVec.x),
      static_cast<float>(right.y * scaleVec.x),
      static_cast<float>(right.z * scaleVec.x),
      0.0f,
      static_cast<float>(up.x * scaleVec.y),
      static_cast<float>(up.y * scaleVec.y),
      static_cast<float>(up.z * scaleVec.y),
      0.0f,
      static_cast<float>(dir.x * scaleVec.z),
      static_cast<float>(dir.y * scaleVec.z),
      static_cast<float>(dir.z * scaleVec.z),
      0.0f,
      0.0f,
      0.0f,
      0.0f,
      1.0f,
  };

  Mat4 basis = Mat4::identity();
  std::copy(std::begin(m), std::end(m), const_cast<float *>(basis.valuePtr()));

  return Mat4::translation(secondaryPos) * basis;
}

sf::ContextSettings createOpenGLSettings() {
  sf::ContextSettings settings;

  settings.depthBits = 24;
  settings.stencilBits = 8;
  settings.antiAliasingLevel = 4;

  settings.majorVersion = 3;
  settings.minorVersion = 3;

  settings.attributeFlags = sf::ContextSettings::Default;

  return settings;
}

GLADapiproc loadOpenGLFunction(const char *name) {
  return reinterpret_cast<GLADapiproc>(sf::Context::getFunction(name));
}

constexpr std::size_t MaxActiveFlashes = 32;
constexpr float MaxFlashRingRadiusPx = 220.0f;

} // namespace

Renderer::Renderer(unsigned int width, unsigned int height)
    : window(sf::VideoMode({width, height}), "Project Aether",
             sf::Style::Titlebar | sf::Style::Close, sf::State::Windowed,
             createOpenGLSettings()),
      selectedBodyId(-1), followSelected(false), showTrails(true),
      fontLoaded(false) {
  if (!window.setActive(true)) {
    throw std::runtime_error("Failed to activate OpenGL context.");
  }

  if (!gladLoadGL(loadOpenGLFunction)) {
    throw std::runtime_error("Failed to initialize GLAD.");
  }

  std::cout << "\n========== OpenGL Information ==========\n";
  std::cout << "OpenGL Version: "
            << reinterpret_cast<const char *>(glGetString(GL_VERSION)) << '\n';
  std::cout << "GPU Vendor: "
            << reinterpret_cast<const char *>(glGetString(GL_VENDOR)) << '\n';
  std::cout << "GPU Renderer: "
            << reinterpret_cast<const char *>(glGetString(GL_RENDERER)) << '\n';
  std::cout << "========================================\n\n";

  window.setFramerateLimit(60);

  fontLoaded = font.openFromFile("assets/fonts/DejaVuSans.ttf");

  if (!fontLoaded) {
    std::cerr << "Warning: Failed to load UI font.\n";
  }

  if (!ImGui::SFML::Init(window)) {
    throw std::runtime_error("Failed to initialize ImGui-SFML.");
  }
  imguiInitialized = true;
  ImGui::StyleColorsDark();
  ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

  shader = std::make_unique<Shader>("assets/shaders/basic.vert",
                                    "assets/shaders/basic.frag");

  sphereMesh.reset(Mesh::createSphere(48, 32));

  glGenVertexArrays(1, &trailVAO);
  glGenBuffers(1, &trailVBO);
  glBindVertexArray(trailVAO);
  glBindBuffer(GL_ARRAY_BUFFER, trailVBO);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
  glEnableVertexAttribArray(0);
  glBindVertexArray(0);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  glEnable(GL_CULL_FACE);
  glCullFace(GL_BACK);
  glFrontFace(GL_CCW);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void Renderer::releaseGLResources() {
  if (!window.isOpen())
    return;

  if (!window.setActive(true)) {
    return;
  }
  sphereMesh.reset();
  shader.reset();

  if (trailVBO) {
    glDeleteBuffers(1, &trailVBO);
    trailVBO = 0;
  }

  if (imguiInitialized) {
    ImGui::SFML::Shutdown(window);
    imguiInitialized = false;
  }

  if (trailVAO) {
    glDeleteVertexArrays(1, &trailVAO);
    trailVAO = 0;
  }
}

Renderer::~Renderer() { releaseGLResources(); }

bool Renderer::isOpen() const { return window.isOpen(); }

std::optional<ProjectedPoint> Renderer::project(const Vec3 &position) const {
  return camera.project(position, window.getSize());
}

float Renderer::getVisualRadius(const CelBody &body,
                                const ProjectedPoint &point) const {
  return std::max(4.0f, static_cast<float>(body.radius * point.pixelsPerUnit));
}

Mat4 Renderer::getViewMatrix() const {
  return Mat4::view(camera.getPosition(), camera.getRight(), camera.getUp(),
                    camera.getForward());
}

Mat4 Renderer::getProjectionMatrix() const {
  const sf::Vector2u size = window.getSize();
  const float aspect = static_cast<float>(size.x) / static_cast<float>(size.y);

  return Mat4::perspective(static_cast<float>(camera.getFov()), aspect, 0.1f,
                           10000.0f);
}

void Renderer::updateTrails(const Simulation &simulation) {
  if (!showTrails)
    return;

  for (const CelBody &body : simulation.getBodies()) {
    auto &history = trails[body.id];
    if (history.empty()) {
      history.push_back(body.position);
      continue;
    }
    const Vec3 difference = body.position - history.back();
    const double minimumDistance = 0.5;

    if (difference.lengthSquared() >= minimumDistance * minimumDistance) {
      history.push_back(body.position);
    }
    while (history.size() > MaxTrailPoints) {
      history.pop_front();
    }
  }
}

void Renderer::drawGLBodies(const Simulation &simulation) {
  if (!shader || !sphereMesh)
    return;

  shader->use();

  const Mat4 view = getViewMatrix();
  const Mat4 projection = getProjectionMatrix();

  shader->setInt("uUseLighting", 1);

  for (const CelBody &body : simulation.getBodies()) {
    const Vec3 scaleValue{std::max(body.radius, 1.0),
                          std::max(body.radius, 1.0),
                          std::max(body.radius, 1.0)};

    const Mat4 model =
        Mat4::translation(body.position) * Mat4::scale(scaleValue);

    const Mat4 mvp = projection * view * model;

    shader->setMat4("uModel", model.valuePtr());
    shader->setMat4("uMVP", mvp.valuePtr());

    const bool star = body.mass >= 100.0;

    if (star) {
      shader->setVec4("uColor", 1.0f, 0.67f, 0.20f, 1.0f);
    } else {
      shader->setVec4("uColor", 0.20f, 0.48f, 0.95f, 1.0f);
    }

    sphereMesh->draw();
  }
}

void Renderer::drawGLMergeTransitions(const Simulation &simulation) {
  if (!shader || !sphereMesh)
    return;

  const auto &transitions = simulation.getMergeTransitions();
  if (transitions.empty())
    return;

  const auto &bodies = simulation.getBodies();
  shader->use();

  const Mat4 view = getViewMatrix();
  const Mat4 projection = getProjectionMatrix();
  shader->setInt("uUseLighting", 1);

  glDepthMask(GL_FALSE);

  for (const auto &tr : transitions) {
    auto primaryIt = std::find_if(
        bodies.begin(), bodies.end(),
        [id = tr.primaryBodyId](const CelBody &b) { return b.id == id; });
    if (primaryIt == bodies.end())
      continue;

    const float rawProgress =
        (tr.duration > 0.0)
            ? static_cast<float>(std::clamp(tr.elapsed / tr.duration, 0.0, 1.0))
            : 1.0f;
    const float blend = smoothstepFloat(0.0f, 1.0f, rawProgress);

    const Vec3 ballisticPos =
        tr.secondaryStartPos + tr.secondaryVelocity * tr.elapsed;
    const Vec3 infallingPos =
        ballisticPos + (primaryIt->position - ballisticPos) * blend;

    const Mat4 model = buildTidalScaleMatrix(primaryIt->position, infallingPos,
                                             tr.secondaryRadius, rawProgress);
    const Mat4 mvp = projection * view * model;

    shader->setMat4("uModel", model.valuePtr());
    shader->setMat4("uMVP", mvp.valuePtr());

    const float alpha = std::clamp(1.0f - rawProgress * 0.85f, 0.15f, 1.0f);
    shader->setVec4("uColor", 1.0f, 0.45f + 0.35f * rawProgress, 0.20f, alpha);

    sphereMesh->draw();
  }

  glDepthMask(GL_TRUE);
}

void Renderer::drawMergeOverlay(const Simulation &simulation) {
  const auto &transitions = simulation.getMergeTransitions();
  if (transitions.empty())
    return;

  const auto &bodies = simulation.getBodies();

  for (const auto &tr : transitions) {
    auto primaryIt = std::find_if(
        bodies.begin(), bodies.end(),
        [id = tr.primaryBodyId](const CelBody &b) { return b.id == id; });
    if (primaryIt == bodies.end())
      continue;

    const float progress =
        (tr.duration > 0.0)
            ? static_cast<float>(std::clamp(tr.elapsed / tr.duration, 0.0, 1.0))
            : 1.0f;
    const Vec3 ballisticPos =
        tr.secondaryStartPos + tr.secondaryVelocity * tr.elapsed;
    const Vec3 infallingPos =
        ballisticPos + (primaryIt->position - ballisticPos) * progress;

    const auto pPrimary = project(primaryIt->position);
    const auto pSecondary = project(infallingPos);
    if (!pPrimary || !pSecondary)
      continue;

    const std::uint8_t alpha = static_cast<std::uint8_t>(
        std::clamp((1.0f - progress) * 190.0f, 0.0f, 255.0f));

    const sf::Vertex line[2]{
        sf::Vertex{pPrimary->screen, sf::Color(255, 195, 110, alpha)},
        sf::Vertex{pSecondary->screen, sf::Color(255, 110, 70, alpha)},
    };
    window.draw(line, 2, sf::PrimitiveType::Lines);
  }
}

void Renderer::drawGLTrails() {
  if (!showTrails || trails.empty())
    return;
  if (!shader)
    return;
  shader->use();
  const Mat4 identity = Mat4::identity();
  const Mat4 mvp = getProjectionMatrix() * getViewMatrix();
  shader->setMat4("uModel", identity.valuePtr());
  shader->setMat4("uMVP", mvp.valuePtr());
  shader->setInt("uUseLighting", 0);
  glBindVertexArray(trailVAO);
  glBindBuffer(GL_ARRAY_BUFFER, trailVBO);
  glDepthMask(GL_FALSE);

  for (const auto &[id, history] : trails) {
    if (history.size() < 2)
      continue;

    std::vector<float> positions;
    positions.reserve(history.size() * 3);

    for (const Vec3 &point : history) {
      positions.push_back(static_cast<float>(point.x));
      positions.push_back(static_cast<float>(point.y));
      positions.push_back(static_cast<float>(point.z));
    }

    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(positions.size() * sizeof(float)),
                 positions.data(), GL_DYNAMIC_DRAW);

    const float alpha = 0.75f;
    shader->setVec4("uColor", 0.29f, 0.63f, 1.0f, alpha);

    glDrawArrays(GL_LINE_STRIP, 0, static_cast<GLsizei>(history.size()));
  }

  glDepthMask(GL_TRUE);

  glBindVertexArray(0);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void Renderer::drawBodyOverlay(const CelBody &body) {
  const auto point = project(body.position);

  if (!point)
    return;

  const float radius = getVisualRadius(body, *point);

  if (body.id == selectedBodyId) {
    const float ringRadius = radius + 7.0f;

    sf::CircleShape ring(ringRadius, 64);
    ring.setOrigin({ringRadius, ringRadius});
    ring.setPosition(point->screen);
    ring.setFillColor(sf::Color::Transparent);
    ring.setOutlineColor(sf::Color::White);
    ring.setOutlineThickness(1.5f);
    window.draw(ring);
  }

  if (fontLoaded) {
    sf::Text label(font, body.name, 14);
    label.setPosition(
        {point->screen.x + radius + 7.0f, point->screen.y - 10.0f});
    label.setFillColor(sf::Color(220, 225, 240));
    window.draw(label);
  }
}

void Renderer::selectBodyAt(sf::Vector2f mousePosition,
                            const Simulation &simulation) {
  int bestId = -1;
  double bestDepth = std::numeric_limits<double>::infinity();

  for (const CelBody &body : simulation.getBodies()) {
    const auto point = project(body.position);
    if (!point)
      continue;

    const float dx = mousePosition.x - point->screen.x;
    const float dy = mousePosition.y - point->screen.y;
    const float radius = std::max(12.0f, getVisualRadius(body, *point) + 5.0f);

    if (dx * dx + dy * dy <= radius * radius && point->depth < bestDepth) {
      bestDepth = point->depth;
      bestId = body.id;
    }
  }

  selectedBodyId = bestId;
  if (bestId == -1)
    followSelected = false;
  simulatorUI.setSelectedId(selectedBodyId);
}

const CelBody *Renderer::getSelectedBody(const Simulation &simulation) const {
  for (const CelBody &body : simulation.getBodies()) {
    if (body.id == selectedBodyId)
      return &body;
  }
  return nullptr;
}

void Renderer::updateCamera(const Simulation &simulation) {
  if (!followSelected)
    return;

  const CelBody *selected = getSelectedBody(simulation);
  if (!selected) {
    followSelected = false;
    return;
  }
  camera.setTarget(selected->position);
}

void Renderer::drawUI(const Simulation &simulation) {
  if (!fontLoaded)
    return;
  std::ostringstream information;
  information << std::fixed << std::setprecision(3);
  information << "Project Aether\n";
  information << "Simulation Time: " << simulation.getElapsedTime() << "\n";
  information << "State: " << (simulation.isPaused() ? "PAUSED" : "RUNNING")
              << "\n";
  information << "Time Scale: " << simulation.getTimeScale() << "x\n";
  information << "Trails: " << (showTrails ? "ON" : "OFF") << "\n";
  information << "Camera: " << (followSelected ? "FOLLOWING" : "FREE") << "\n";
  const CelBody *selected = getSelectedBody(simulation);

  if (selected) {
    const Vec3 &p = selected->position;
    const Vec3 &v = selected->velocity;
    information << "\nSELECTED BODY\n";
    information << "Name: " << selected->name << "\n";
    information << "Mass: " << selected->mass << "\n";
    information << "Radius: " << selected->radius << "\n";
    information << "Position: (" << p.x << ", " << p.y << ", " << p.z << ")\n";
    information << "Velocity: (" << v.x << ", " << v.y << ", " << v.z << ")\n";
  } else {
    information << "\nSelected Body: None\n";
  }
  sf::RectangleShape panel(sf::Vector2f(390.0f, selected ? 260.0f : 170.0f));
  panel.setPosition({12.0f, 12.0f});
  panel.setFillColor(sf::Color(15, 20, 35, 220));
  panel.setOutlineColor(sf::Color(70, 85, 115, 180));
  panel.setOutlineThickness(1.0f);
  window.draw(panel);
  sf::Text text(font, information.str(), 14);
  text.setPosition({24.0f, 22.0f});
  text.setFillColor(sf::Color(225, 230, 245));
  text.setLineSpacing(1.15f);
  window.draw(text);
}

void Renderer::processEvents(Simulation &simulation) {
  while (const auto event = window.pollEvent()) {
    ImGui::SFML::ProcessEvent(window, *event);
    if (event->is<sf::Event::Closed>()) {
      releaseGLResources();
      window.close();
    } else if (const auto *key = event->getIf<sf::Event::KeyPressed>()) {
      if (ImGui::GetIO().WantCaptureKeyboard)
        continue;
      using K = sf::Keyboard::Key;
      const double currentScale = simulation.getTimeScale();
      switch (key->code) {
      case K::Space:
        simulation.togglePause();
        break;
      case K::Equal:
      case K::Add:
        simulation.setTimeScale(currentScale == 0.0
                                    ? 0.125
                                    : std::min(currentScale * 2.0, 10000.0));
        break;
      case K::Hyphen:
      case K::Subtract:
        simulation.setTimeScale(std::max(currentScale * 0.5, 0.0));
        break;
      case K::Num0:
        simulation.setTimeScale(0.0);
        break;
      case K::Num1:
      case K::R:
        simulation.setTimeScale(1.0);
        break;
      case K::Num2:
        simulation.setTimeScale(2.0);
        break;
      case K::Num3:
        simulation.setTimeScale(4.0);
        break;
      case K::Num4:
        simulation.setTimeScale(8.0);
        break;
      case K::W:
        camera.pan(0.0, 12.0);
        followSelected = false;
        break;
      case K::S:
        camera.pan(0.0, -12.0);
        followSelected = false;
        break;
      case K::A:
        camera.pan(-12.0, 0.0);
        followSelected = false;
        break;
      case K::D:
        camera.pan(12.0, 0.0);
        followSelected = false;
        break;
      case K::Home:
        camera.reset();
        followSelected = false;
        break;
      case K::F:
        if (selectedBodyId != -1)
          followSelected = !followSelected;
        break;
      case K::Escape:
        selectedBodyId = -1;
        followSelected = false;
        break;
      case K::T:
        showTrails = !showTrails;
        break;
      default:
        break;
      }
    } else if (const auto *mouse =
                   event->getIf<sf::Event::MouseButtonPressed>()) {
      if (!ImGui::GetIO().WantCaptureMouse) {
        if (mouse->button == sf::Mouse::Button::Left) {
          selectBodyAt({static_cast<float>(mouse->position.x),
                        static_cast<float>(mouse->position.y)},
                       simulation);
        }
        if (mouse->button == sf::Mouse::Button::Right) {
          rightDragging = true;
          lastMousePosition = mouse->position;
        }
      }
    } else if (const auto *mouse =
                   event->getIf<sf::Event::MouseButtonReleased>()) {
      if (mouse->button == sf::Mouse::Button::Right)
        rightDragging = false;
    } else if (const auto *move = event->getIf<sf::Event::MouseMoved>()) {
      if (rightDragging) {
        const auto delta = move->position - lastMousePosition;
        camera.orbit(-delta.x * 0.006, -delta.y * 0.006);
        lastMousePosition = move->position;
      }
    } else if (const auto *wheel =
                   event->getIf<sf::Event::MouseWheelScrolled>()) {
      if (!ImGui::GetIO().WantCaptureMouse &&
          wheel->wheel == sf::Mouse::Wheel::Vertical) {
        camera.zoom(std::pow(1.15, -wheel->delta));
      }
    } else if (event->is<sf::Event::FocusLost>()) {
      rightDragging = false;
    }
  }
}

void Renderer::drawImGuiUI(const Simulation &simulation) {
  ImGui::SetNextWindowSize(ImVec2(360.0f, 190.0f), ImGuiCond_FirstUseEver);
  ImGui::Begin("Project Aether");
  ImGui::TextUnformatted("Interactive Simulator");
  ImGui::Separator();
  ImGui::Text("Celestial Bodies: %zu", simulation.getBodies().size());
  ImGui::Text("Simulation Time: %.3f", simulation.getElapsedTime());
  ImGui::Text("Time Scale: %.2fx", simulation.getTimeScale());
  ImGui::Text("Simulation State: %s",
              simulation.isPaused() ? "PAUSED" : "RUNNING");
  ImGui::Separator();
  ImGui::TextUnformatted("ImGui integration successful.");
  ImGui::End();
}

void Renderer::render(Simulation &simulation, sf::Time frameTime) {
  if (lastSceneRevision != simulation.getSceneRevision()) {
    trails.clear();
    lastSceneRevision = simulation.getSceneRevision();
  }
  ImGui::SFML::Update(window, frameTime);
  updateCamera(simulation);
  updateTrails(simulation);

  const sf::Vector2u size = window.getSize();
  if (size.x == 0 || size.y == 0)
    return;

  window.clear(sf::Color(8, 10, 18));

  glViewport(0, 0, static_cast<GLsizei>(size.x), static_cast<GLsizei>(size.y));
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  glEnable(GL_CULL_FACE);
  glCullFace(GL_BACK);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glClear(GL_DEPTH_BUFFER_BIT);

  drawGLBodies(simulation);
  drawGLMergeTransitions(simulation);
  drawGLTrails();

  window.resetGLStates();
  drawImpactFlashes();

  for (const CelBody &body : simulation.getBodies()) {
    drawBodyOverlay(body);
  }
  drawUI(simulation);
  simulatorUI.setSelectedId(selectedBodyId);
  simulatorUI.draw(simulation);
  selectedBodyId = simulatorUI.getSelectedId();

  ImGui::SFML::Render(window);
  window.display();
}

void Renderer::addImpactFlash(const CollisionEvent &event) {
  const double momentumDeltaLen =
      (event.impact.totalMomentumBefore - event.impact.totalMomentumAfter)
          .length();
  const double relSpeedProxy =
      (event.mergedMass > 0.0) ? (momentumDeltaLen / event.mergedMass) : 0.0;
  const double energy = std::max(std::abs(event.impact.kineticEnergyDelta),
                                 event.impact.kineticEnergyBefore * 0.1);

  const double speedNorm = 1.0 - std::exp(-0.15 * std::max(0.0, relSpeedProxy));
  const double energyScale = std::sqrt(std::max(0.0, energy));
  const double energyNorm = energyScale / (1.0 + energyScale);

  ImpactFlash flash{};
  flash.worldPosition = event.position;
  flash.outcome = Physics::CollisionOutcome::Merge;
  flash.age = 0.0;
  flash.duration = std::clamp(0.55 + 0.25 * energyNorm, 0.25, 1.60);
  flash.intensity = std::clamp(0.25 + 0.75 * speedNorm, 0.25, 1.0);
  flash.initialRadius = 2.0;
  flash.expansionSpeed = std::max(0.5, 3.0 * (0.4 + energyNorm));
  flash.maxRadius = std::clamp(2.0 + 10.0 * energyNorm, 2.0, 12.0);

  while (impactFlashes.size() >= MaxActiveFlashes) {
    impactFlashes.erase(impactFlashes.begin());
  }
  impactFlashes.push_back(flash);
}

void Renderer::updateImpactFlashes(double frameDelta) {
  for (auto &flash : impactFlashes) {
    flash.age += frameDelta;
  }

  impactFlashes.erase(std::remove_if(impactFlashes.begin(), impactFlashes.end(),
                                     [](const ImpactFlash &flash) {
                                       return flash.age >= flash.duration;
                                     }),
                      impactFlashes.end());
}

void Renderer::drawImpactFlashes() {
  for (const auto &flash : impactFlashes) {
    if (flash.duration <= 0.0)
      continue;

    const auto point = project(flash.worldPosition);
    if (!point)
      continue;

    const double progress = std::clamp(flash.age / flash.duration, 0.0, 1.0);
    const float opacity = static_cast<float>(
        (1.0 - progress) * (1.0 - progress) * flash.intensity);

    const double currentWorldRadius =
        std::min(flash.maxRadius,
                 flash.initialRadius + flash.age * flash.expansionSpeed);
    const float ringRadius = std::clamp(
        static_cast<float>(currentWorldRadius * point->pixelsPerUnit), 12.0f,
        MaxFlashRingRadiusPx);

    sf::Color outlineColor(255, 170, 65,
                           static_cast<std::uint8_t>(220.0f * opacity));
    sf::Color coreColor(255, 225, 160,
                        static_cast<std::uint8_t>(180.0f * opacity));

    if (flash.outcome == Physics::CollisionOutcome::Bounce) {
      outlineColor =
          sf::Color(120, 225, 255, static_cast<std::uint8_t>(220.0f * opacity));
      coreColor =
          sf::Color(205, 245, 255, static_cast<std::uint8_t>(180.0f * opacity));
    } else if (flash.outcome == Physics::CollisionOutcome::Fragment) {
      outlineColor =
          sf::Color(255, 110, 180, static_cast<std::uint8_t>(220.0f * opacity));
      coreColor =
          sf::Color(255, 200, 225, static_cast<std::uint8_t>(180.0f * opacity));
    }

    sf::CircleShape ring(ringRadius, 64);
    ring.setOrigin({ringRadius, ringRadius});
    ring.setPosition(point->screen);
    ring.setFillColor(sf::Color::Transparent);
    ring.setOutlineThickness(2.5f * opacity);
    ring.setOutlineColor(outlineColor);
    window.draw(ring);

    const float coreRadius = std::max(1.0f, ringRadius * 0.35f * opacity);
    sf::CircleShape core(coreRadius, 48);
    core.setOrigin({coreRadius, coreRadius});
    core.setPosition(point->screen);
    core.setFillColor(coreColor);
    window.draw(core);
  }
}

void Renderer::clearImpactFlashes() { impactFlashes.clear(); }