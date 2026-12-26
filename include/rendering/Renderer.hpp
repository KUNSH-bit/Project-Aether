#pragma once

#include <SFML/Graphics.hpp>

#include <deque>
#include <optional>
#include <unordered_map>

#include "rendering/Camera3D.hpp"
#include "simulation/Simulation.hpp"


class Renderer {
private:
  sf::RenderWindow window;
  sf::Vector2f cameraPosition;
  float pixelsPerUnit;
  int selectedBodyId;
  bool followSelected;
  bool showTrails;
  std::unordered_map<int, std::deque<Vec3>> trails;
  static constexpr std::size_t MaxTrailPoints = 800;
  sf::Font font;
  bool fontLoaded;
  sf::Vector2f worldToScreen(const Vec3 &position) const;
  void drawBody(const CelBody &body);
  void drawTrails();
  void updateTrails(const Simulation &simulation);
  void selectBodyAt(sf::Vector2f mousePosition, const Simulation &simulation);
  const CelBody *getSelectedBody(const Simulation &simulation) const;
  void updateCamera(const Simulation &simulation);
  void drawUI(const Simulation &simulation);
  Camera3D camera;
  std::optional<ProjectedPoint> project(const Vec3 &position) const;
  float getVisualRadius(const CelBody &body, const ProjectedPoint &point) const;
  bool rightDragging = false;
  sf::Vector2i lastMousePosition;

public:
  Renderer(unsigned int width = 1280, unsigned int height = 720);

  bool isOpen() const;
  void processEvents(Simulation &simulation);
  void render(const Simulation &simulation);
};