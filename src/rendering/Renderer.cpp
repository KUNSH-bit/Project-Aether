#include "rendering/Renderer.hpp"

#include <algorithm>
#include <string>

#include "simulation/Simulation.hpp"

Renderer::Renderer(unsigned int width, unsigned int height)
    : window(sf::VideoMode({width, height}), "Project Aether"),
      cameraPosition(0.0f, 0.0f), pixelsPerUnit(3.0f) {
  window.setFramerateLimit(60);
}

bool Renderer::isOpen() const { return window.isOpen(); }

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
        simulation.setTimeScale(std::min(currentScale * 2.0, 64.0));
        break;
      case K::Hyphen:
      case K::Subtract:
        simulation.setTimeScale(std::max(currentScale * 0.5, 0.125));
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
      default:
        break;
      }
    }
  }
}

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

void Renderer::drawBody(const CelBody &body) {
  const sf::Vector2f screenPosition = worldToScreen(body.position);

  const float visualRadius =
      std::max(4.0f, static_cast<float>(body.radius) * 1.8f);

  sf::CircleShape shape(visualRadius, 48);

  shape.setOrigin({visualRadius, visualRadius});
  shape.setPosition(screenPosition);

  // Give massive bodies a star-like appearance.
  if (body.mass >= 100.0) {
    shape.setFillColor(sf::Color(255, 190, 70));
    shape.setOutlineColor(sf::Color(255, 225, 140));
  } else {
    shape.setFillColor(sf::Color(75, 160, 255));
    shape.setOutlineColor(sf::Color(150, 205, 255));
  }

  shape.setOutlineThickness(1.5f);

  window.draw(shape);
}

void Renderer::render(const Simulation &simulation) {
  window.clear(sf::Color(8, 10, 18));

  const std::vector<CelBody> &bodies = simulation.getBodies();

  for (const CelBody &body : bodies) {
    drawBody(body);
  }

  window.display();
}