#include "rendering/Renderer.hpp"
#include "rendering/Shader.hpp"
#include <SFML/Window/Context.hpp>
#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
sf::ContextSettings createOpenGLSettings() {
  sf::ContextSettings settings;

  settings.depthBits = 24;
  settings.stencilBits = 8;
  settings.antiAliasingLevel = 4;

  settings.majorVersion = 3;
  settings.minorVersion = 3;

  // Compatibility profile for SFML's graphics module.
  settings.attributeFlags = sf::ContextSettings::Default;

  return settings;
}

GLADapiproc loadOpenGLFunction(const char *name) {
  return reinterpret_cast<GLADapiproc>(sf::Context::getFunction(name));
}
} // namespace

Renderer::Renderer(unsigned int width, unsigned int height)

    : window(sf::VideoMode({width, height}), "Project Aether",
             sf::Style::Titlebar | sf::Style::Close, sf::State::Windowed,
             createOpenGLSettings()),
      selectedBodyId(-1), followSelected(false), showTrails(true),
      fontLoaded(false) {
  // Activate the OpenGL context.
  if (!window.setActive(true)) {
    throw std::runtime_error("Failed to activate OpenGL context.");
  }

  // Initialize GLAD.
  if (!gladLoadGL(loadOpenGLFunction)) {
    throw std::runtime_error("Failed to initialize GLAD.");
  }

  // Verify OpenGL initialization.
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
  Shader testShader("assets/shaders/basic.vert", "assets/shaders/basic.frag");
}

std::optional<ProjectedPoint> Renderer::project(const Vec3 &position) const {
  return camera.project(position, window.getSize());
}
float Renderer::getVisualRadius(const CelBody &body,
                                const ProjectedPoint &point) const {
  return std::max(4.0f, static_cast<float>(body.radius * point.pixelsPerUnit));
}

bool Renderer::isOpen() const { return window.isOpen(); }
sf::Vector2f Renderer::worldToScreen(const Vec3 &position) const {
  const sf::Vector2u windowSize = window.getSize();
  const float screenX =
      static_cast<float>(windowSize.x) / 2.0f +
      (static_cast<float>(position.x) - cameraPosition.x) * pixelsPerUnit;
  const float screenY =
      static_cast<float>(windowSize.y) / 2.0f -
      (static_cast<float>(position.y) - cameraPosition.y) * pixelsPerUnit;
  return {screenX, screenY};
}

void Renderer::updateTrails(const Simulation &simulation) {
  if (!showTrails) {
    return;
  }
  const auto &bodies = simulation.getBodies();
  for (const CelBody &body : bodies) {
    auto &history = trails[body.id];
    if (history.empty()) {
      history.push_back(body.position);
      continue;
    }
    const Vec3 difference = body.position - history.back();
    const double distanceSquared = difference.lengthSquared();
    const double minimumDistance = 0.5;
    if (distanceSquared >= minimumDistance * minimumDistance) {
      history.push_back(body.position);
    }
    while (history.size() > MaxTrailPoints) {
      history.pop_front();
    }
  }
}

void Renderer::drawTrails() {
  if (!showTrails)
    return;
  for (const auto &[id, history] : trails) {
    if (history.size() < 2)
      continue;
    bool hasPrevious = false;
    sf::Vector2f previous{};
    for (std::size_t i = 0; i < history.size(); ++i) {
      const auto point = project(history[i]);
      if (!point) {
        hasPrevious = false;
        continue;
      }
      if (hasPrevious) {
        const auto alpha =
            static_cast<std::uint8_t>(40 + 180 * i / history.size());
        const sf::Color color(75, 160, 255, alpha);
        const sf::Vertex segment[] = {sf::Vertex(previous, color),
                                      sf::Vertex(point->screen, color)};
        window.draw(segment, 2, sf::PrimitiveType::Lines);
      }
      previous = point->screen;
      hasPrevious = true;
    }
  }
}

void Renderer::drawBody(const CelBody &body) {
  const auto point = project(body.position);
  if (!point)
    return;

  const float r = getVisualRadius(body, *point);
  const bool star = body.mass >= 100.0;

  sf::CircleShape glow(r * 1.6f, 48);
  glow.setOrigin({r * 1.6f, r * 1.6f});
  glow.setPosition(point->screen);
  glow.setFillColor(star ? sf::Color(255, 170, 50, 45)
                         : sf::Color(75, 160, 255, 40));
  window.draw(glow);

  sf::CircleShape sphere(r, 64);
  sphere.setOrigin({r, r});
  sphere.setPosition(point->screen);
  sphere.setFillColor(star ? sf::Color(255, 190, 70) : sf::Color(75, 160, 255));
  sphere.setOutlineColor(star ? sf::Color(255, 225, 140)
                              : sf::Color(150, 205, 255));
  sphere.setOutlineThickness(1.0f);
  window.draw(sphere);

  const float h = r * 0.28f;
  sf::CircleShape highlight(h, 32);
  highlight.setOrigin({h, h});
  highlight.setPosition(
      {point->screen.x - r * 0.3f, point->screen.y - r * 0.3f});
  highlight.setFillColor(sf::Color(255, 255, 255, 75));
  window.draw(highlight);

  if (body.id == selectedBodyId) {
    const float ringRadius = r + 7.0f;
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
    label.setPosition({point->screen.x + r + 7.0f, point->screen.y - 10.0f});
    label.setFillColor(sf::Color(220, 225, 240));
    window.draw(label);
  }
}

void Renderer::selectBodyAt(sf::Vector2f mousePosition,
                            const Simulation &simulation) {
  int bestId = -1;
  double bestDepth = std::numeric_limits<double>::infinity();

  for (const auto &body : simulation.getBodies()) {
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
}

const CelBody *Renderer::getSelectedBody(const Simulation &simulation) const {
  const auto &bodies = simulation.getBodies();
  for (const CelBody &body : bodies) {
    if (body.id == selectedBodyId) {
      return &body;
    }
  }
  return nullptr;
}

void Renderer::updateCamera(const Simulation &simulation) {
  if (!followSelected) {
    return;
  }
  const CelBody *selected = getSelectedBody(simulation);
  if (!selected) {
    followSelected = false;
    return;
  }
  camera.setTarget(selected->position);
}

void Renderer::drawUI(const Simulation &simulation) {
  if (!fontLoaded) {
    return;
  }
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
  if (selected != nullptr) {
    const Vec3 &p = selected->position;
    const Vec3 &v = selected->velocity;
    information << "\nSELECTED BODY\n"
                << "Name: " << selected->name << "\n"
                << "Mass: " << selected->mass << "\n"
                << "Radius: " << selected->radius << "\n"
                << "Position: (" << p.x << ", " << p.y << ", " << p.z << ")\n"
                << "Velocity: (" << v.x << ", " << v.y << ", " << v.z << ")\n";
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
    if (event->is<sf::Event::Closed>()) {
      window.close();
    } else if (const auto *key = event->getIf<sf::Event::KeyPressed>()) {
      using K = sf::Keyboard::Key;
      const double currentScale = simulation.getTimeScale();
      switch (key->code) {
      case K::Space:
        simulation.togglePause();
        break;
      case K::Equal:
      case K::Add:
        simulation.setTimeScale(
            currentScale == 0.0 ? 0.125 : std::min(currentScale * 2.0, 64.0));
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
        if (selectedBodyId != -1) {
          followSelected = !followSelected;
        }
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

      if (mouse->button == sf::Mouse::Button::Left) {
        selectBodyAt({static_cast<float>(mouse->position.x),
                      static_cast<float>(mouse->position.y)},
                     simulation);
      }
      if (mouse->button == sf::Mouse::Button::Right) {
        rightDragging = true;
        lastMousePosition = mouse->position;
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

      if (wheel->wheel == sf::Mouse::Wheel::Vertical)
        camera.zoom(std::pow(1.15, -wheel->delta));
    } else if (event->is<sf::Event::FocusLost>()) {
      rightDragging = false;
    }
  }
}

void Renderer::render(const Simulation &simulation) {
  window.clear(sf::Color(8, 10, 18));
  updateCamera(simulation);
  updateTrails(simulation);
  drawTrails();
  std::vector<std::pair<double, const CelBody *>> visible;
  for (const auto &body : simulation.getBodies()) {
    if (const auto point = project(body.position)) {
      visible.emplace_back(point->depth, &body);
    }
  }
  std::sort(visible.begin(), visible.end(),
            [](const auto &a, const auto &b) { return a.first > b.first; });
  for (const auto &entry : visible) {
    drawBody(*entry.second);
  }
  drawUI(simulation);
  window.display();
}
