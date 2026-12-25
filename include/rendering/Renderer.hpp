#pragma once

#include <SFML/Graphics.hpp>

#include "simulation/Simulation.hpp"

class Renderer {
    private:
        sf::RenderWindow window;
        sf::Vector2f cameraPosition;
        float pixelsPerUnit;
        sf::Vector2f worldToScreen(const Vec3 &position) const;
        void drawBody(const CelBody& body);

    public:
        Renderer(unsigned int width=1280,
                 unsigned int height=720);

        bool isOpen() const;
        void processEvents(Simulation &simulation);
        void render(const Simulation &simulation);
};