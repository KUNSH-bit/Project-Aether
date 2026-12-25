#include "rendering/Renderer.hpp"

#include <algorithm>
#include <string>

Renderer::Renderer(unsigned int width, unsigned int height)
    : window(sf::VideoMode({width, height}), "Project Aether"),
      cameraPosition(0.0f, 0.0f), pixelsPerUnit(3.0f) {
  window.setFramerateLimit(60);
}

bool Renderer::isOpen() const { return window.isOpen(); }

void Renderer::processEvents() {
  while (const auto event = window.pollEvent()) {
    if (event->is<sf::Event::Closed>()) {
      window.close();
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
