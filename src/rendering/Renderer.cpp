
#include "rendering/Renderer.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

Renderer::Renderer(unsigned int width, unsigned int height)

    : window(sf::VideoMode({width, height}), "OrbitWorks - Orbital Simulator"),
      cameraPosition(0.0f, 0.0f), pixelsPerUnit(3.0f), selectedBodyId(-1),
      followSelected(false), showTrails(true), fontLoaded(false) {
  window.setFramerateLimit(60);
  fontLoaded = font.openFromFile("assets/fonts/DejaVuSans.ttf");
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
    const double minimumDistance = 2.0 / pixelsPerUnit;
    if (distanceSquared >= minimumDistance * minimumDistance) {
      history.push_back(body.position);
    }
    while (history.size() > MaxTrailPoints) {
      history.pop_front();
    }
  }
}

void Renderer::drawTrails() {

  if (!showTrails) {
    return;
  }
  for (const auto &[bodyId, history] : trails) {
    if (history.size() < 2) {
      continue;
    }
    sf::Color trailColor;
    trailColor = sf::Color(75, 160, 255, 150);
    sf::VertexArray line(sf::PrimitiveType::LineStrip);
    for (const Vec3 &position : history) {
      line.append(sf::Vertex(worldToScreen(position), trailColor));
    }
    window.draw(line);
  }
}

void Renderer::drawBody(const CelBody &body) {
  const sf::Vector2f screenPosition = worldToScreen(body.position);
  const float visualRadius =
      std::max(4.0f, static_cast<float>(body.radius) * 1.8f);
  sf::CircleShape shape(visualRadius, 48);
  shape.setOrigin({visualRadius, visualRadius});
  shape.setPosition(screenPosition);
  const bool isStar = body.mass >= 100.0;
  if (isStar) {
    shape.setFillColor(sf::Color(255, 190, 70));
    shape.setOutlineColor(sf::Color(255, 225, 140));
  } else {
    shape.setFillColor(sf::Color(75, 160, 255));
    shape.setOutlineColor(sf::Color(150, 205, 255));
  }
  shape.setOutlineThickness(1.5f);
  window.draw(shape);
  if (body.id == selectedBodyId) {
    sf::CircleShape selectionRing(visualRadius + 7.0f, 48);
    selectionRing.setOrigin({visualRadius + 7.0f, visualRadius + 7.0f});
    selectionRing.setPosition(screenPosition);
    selectionRing.setFillColor(sf::Color::Transparent);
    selectionRing.setOutlineColor(sf::Color::White);
    selectionRing.setOutlineThickness(1.5f);
    window.draw(selectionRing);
  }
  if (fontLoaded) {
    sf::Text label(font, body.name, 14);
    label.setPosition(
        {screenPosition.x + visualRadius + 7.0f, screenPosition.y - 10.0f});
    label.setFillColor(sf::Color(220, 225, 240));
    window.draw(label);
  }
}
void Renderer::selectBodyAt(sf::Vector2f mousePosition,
                            const Simulation &simulation) {

  const auto &bodies = simulation.getBodies();
  float closestDistanceSquared = 20.0f * 20.0f;
  int closestBodyId = -1;
  for (const CelBody &body : bodies) {
    const sf::Vector2f screenPosition = worldToScreen(body.position);
    const float dx = mousePosition.x - screenPosition.x;
    const float dy = mousePosition.y - screenPosition.y;
    const float distanceSquared = dx * dx + dy * dy;
    const float visualRadius =
        std::max(4.0f, static_cast<float>(body.radius) * 1.8f);
    const float selectionRadius = std::max(20.0f, visualRadius + 8.0f);
    if (distanceSquared <= selectionRadius * selectionRadius &&
        distanceSquared < closestDistanceSquared) {
      closestDistanceSquared = distanceSquared;
      closestBodyId = body.id;
    }
  }
  selectedBodyId = closestBodyId;
  if (selectedBodyId == -1) {
    followSelected = false;
  }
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
  if (selected == nullptr) {
    followSelected = false;
    return;
  }
  cameraPosition.x = static_cast<float>(selected->position.x);
  cameraPosition.y = static_cast<float>(selected->position.y);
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
    information << "\nSELECTED BODY\n";
    information << "Name: " << selected->name << "\n";
    information << "Mass: " << selected->mass << "\n";
    information << "Radius: " << selected->radius << "\n";
    information << "Position: (" << selected->position.x << ", "
                << selected->position.y << ", " << selected->position.z
                << ")\n";
    information << "Velocity: (" << selected->velocity.x << ", "
                << selected->velocity.y << ", " << selected->velocity.z
                << ")\n";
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
        cameraPosition.y += 40.0f / pixelsPerUnit;
        followSelected = false;
        break;
      case K::S:
        cameraPosition.y -= 40.0f / pixelsPerUnit;
        followSelected = false;
        break;
      case K::A:
        cameraPosition.x -= 40.0f / pixelsPerUnit;
        followSelected = false;
        break;
      case K::D:
        cameraPosition.x += 40.0f / pixelsPerUnit;
        followSelected = false;
        break;
      case K::Home:
        cameraPosition = {0.0f, 0.0f};
        pixelsPerUnit = 3.0f;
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
    } else if (const auto *wheel =
                   event->getIf<sf::Event::MouseWheelScrolled>()) {
      const float zoomFactor = wheel->delta > 0.0f ? 1.15f : 1.0f / 1.15f;
      pixelsPerUnit *= zoomFactor;
      pixelsPerUnit = std::clamp(pixelsPerUnit, 0.15f, 30.0f);
    }
  }
}

void Renderer::render(const Simulation &simulation) {
  window.clear(sf::Color(8, 10, 18));
  updateCamera(simulation);
  updateTrails(simulation);
  drawTrails();
  const auto &bodies = simulation.getBodies();
  for (const CelBody &body : bodies) {
    drawBody(body);
  }
  drawUI(simulation);
  window.display();
}
