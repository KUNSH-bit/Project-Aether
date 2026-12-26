#pragma once

#include "simulation/Simulation.hpp"

class SimulatorUI {
private:
  int selectedId = -1;
  int editingId = -1;
  bool showCreateWindow = false;
  bool showInspector = true;
  bool showControls = true;
  char bodyName[128] = "New Body";
  double mass = 1.0;
  double radius = 0.5;
  double position[3] = {0.0, 0.0, 0.0};
  double velocity[3] = {0.0, 0.0, 0.0};
  void drawControls(Simulation &simulation);
  void drawBodyList(Simulation &simulation);
  void drawInspector(Simulation &simulation);
  void drawCreateWindow(Simulation &simulation);
  void loadBody(const CelBody &body);
  void resetEditor();

public:
  void draw(Simulation &simulation);
  void setSelectedId(int id);
  int getSelectedId() const;
};