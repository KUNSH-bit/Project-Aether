#pragma once

#include <SFML/Graphics.hpp>
#include <glad/gl.h>

#include <deque>
#include <memory>
#include <optional>
#include <unordered_map>
#include <deque>
#include <unordered_map>
#include <vector>

#include "math/Mat4.hpp"
#include "rendering/Camera3D.hpp"
#include "rendering/Mesh.hpp"
#include "rendering/Shader.hpp"
#include "rendering/SimulatorUI.hpp"
#include "simulation/Simulation.hpp"
#include "rendering/ImpactFlash.hpp"

class Renderer {
private:
  sf::RenderWindow window;

  int selectedBodyId;
  bool followSelected;
  bool showTrails;

  std::unordered_map<int, std::deque<Vec3>> trails;

  static constexpr std::size_t MaxTrailPoints = 800;

  sf::Font font;
  bool fontLoaded;

  Camera3D camera;

  std::unique_ptr<Shader> shader;
  std::unique_ptr<Mesh> sphereMesh;

  GLuint trailVAO = 0;
  GLuint trailVBO = 0;

  bool rightDragging = false;
  sf::Vector2i lastMousePosition;
  std::vector<ImpactFlash> impactFlashes;
  void updateTrails(const Simulation &simulation);
  void drawGLBodies(const Simulation &simulation);
  void drawImpactFlashes();
  void drawGLTrails();

  std::optional<ProjectedPoint> project(const Vec3 &position) const;

  float getVisualRadius(const CelBody &body, const ProjectedPoint &point) const;

  Mat4 getViewMatrix() const;
  Mat4 getProjectionMatrix() const;

  SimulatorUI simulatorUI;

  void updateTrails(const Simulation &simulation);
  void drawGLBodies(const Simulation &simulation);
  void drawGLTrails();
  void drawBodyOverlay(const CelBody &body);
  void selectBodyAt(sf::Vector2f mousePosition, const Simulation &simulation);
  const CelBody *getSelectedBody(const Simulation &simulation) const;
  void updateCamera(const Simulation &simulation);
  void drawUI(const Simulation &simulation);
  void releaseGLResources();
  bool imguiInitialized = false;
  unsigned long long lastSceneRevision = 0;
  void drawImGuiUI(const Simulation &simulation);

public:
  Renderer(unsigned int width = 1280, unsigned int height = 720);

  ~Renderer();
  Renderer(const Renderer &) = delete;
  Renderer &operator=(const Renderer &) = delete;
  bool isOpen() const;
  void processEvents(Simulation &simulation);
  void addImpactFlash(const CollisionEvent &event);
  void updateImpactFlashes(double frameDelta);
  void render(Simulation& simulation, sf::Time frameTime);
  void addImpactFlash(const CollisionEvent &event);
  void updateImpactFlashes(double frameDelta);
  void clearImpactFlashes();
};