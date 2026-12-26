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

    const sf::Time rawFrameTime = clock.restart();
    const sf::Time frameTime =
        sf::seconds(std::min(rawFrameTime.asSeconds(), 0.05f));
    const double frameDelta = static_cast<double>(frameTime.asSeconds());

    simulation.update(frameDelta);

    const auto &events = simulation.getCollisionEvents();
    for (const auto &event : events) {
      renderer.addImpactFlash(event);
      renderer.addCollisionEventToUI(event);
    }

    if (!events.empty()) {
      simulation.clearCollisionEvents();
    }

    renderer.updateImpactFlashes(frameDelta);

    renderer.render(simulation, frameTime);
  }
}