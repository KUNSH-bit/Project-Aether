#include <SFML/Graphics.hpp>
#include <algorithm>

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

  simulation.saveInitialState();

  Renderer renderer(1280, 720);
  sf::Clock clock;

  while (renderer.isOpen()) {
    renderer.processEvents(simulation);

    if (!renderer.isOpen())
      break;

    const sf::Time rawFrameTime = clock.restart();
    const sf::Time frameTime =
        sf::seconds(std::min(rawFrameTime.asSeconds(), 0.05f));

    const double frameDelta = static_cast<double>(frameTime.asSeconds());

    simulation.update(frameDelta);

    for (const auto &event : simulation.getCollisionEvents()) {
      renderer.addImpactFlash(event);
    }

    simulation.clearCollisionEvents();
    renderer.updateImpactFlashes(frameDelta);
    renderer.render(simulation, frameTime);
  }
}