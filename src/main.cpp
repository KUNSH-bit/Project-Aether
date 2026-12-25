#include <SFML/Graphics.hpp>

#include "rendering/Renderer.hpp"
#include "simulation/SceneFactory.hpp"
#include "simulation/Simulation.hpp"

int main() {
  Simulation simulation(0.01);

  const auto starterBodies =
      SceneFactory::createScene(ScenePreset::StarterSystem);
  for (const auto &body : starterBodies) {
    simulation.addBody(body);
  }

  Renderer renderer(1280, 720);

  sf::Clock clock;

  while (renderer.isOpen()) {
    renderer.processEvents(simulation);

    const double frameDelta = static_cast<double>(clock.restart().asSeconds());
    simulation.update(frameDelta);
    renderer.render(simulation);
  }

}