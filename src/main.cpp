#include <SFML/Graphics.hpp>

int main() {

  sf::RenderWindow window(sf::VideoMode({1280, 720}), "Project Aether");

  window.setFramerateLimit(60);

  while (window.isOpen()) {

    while (const auto event = window.pollEvent()) {

      if (event->is<sf::Event::Closed>()) {
        window.close();
      }
    }

    window.clear(sf::Color(8, 10, 18));

    window.display();
  }

  return 0;
}