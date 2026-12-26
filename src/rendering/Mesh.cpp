#include "rendering/Mesh.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace {
constexpr float Pi = 3.14159265358979323846f;
}

Mesh::Mesh(const std::vector<Vertex> &vertices,
           const std::vector<unsigned int> &indices) {
  if (vertices.empty() || indices.empty())
    throw std::invalid_argument("Mesh cannot be empty.");

  indexCount = static_cast<GLsizei>(indices.size());

  glGenVertexArrays(1, &VAO);
  glGenBuffers(1, &VBO);
  glGenBuffers(1, &EBO);
  glBindVertexArray(VAO);
  glBindBuffer(GL_ARRAY_BUFFER, VBO);
  glBufferData(GL_ARRAY_BUFFER,
               static_cast<GLsizeiptr>(vertices.size() * sizeof(Vertex)),
               vertices.data(), GL_STATIC_DRAW);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER,
               static_cast<GLsizeiptr>(indices.size() * sizeof(unsigned int)),
               indices.data(), GL_STATIC_DRAW);

  // Position attribute.
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                        reinterpret_cast<void *>(offsetof(Vertex, position)));
  glEnableVertexAttribArray(0);

  // Normal attribute.
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                        reinterpret_cast<void *>(offsetof(Vertex, normal)));
  glEnableVertexAttribArray(1);
  glBindVertexArray(0);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
}

Mesh::~Mesh() {
  if (EBO)
    glDeleteBuffers(1, &EBO);

  if (VBO)
    glDeleteBuffers(1, &VBO);

  if (VAO)
    glDeleteVertexArrays(1, &VAO);
}

void Mesh::draw() const {
  glBindVertexArray(VAO);

  glDrawElements(GL_TRIANGLES, indexCount, GL_UNSIGNED_INT, nullptr);

  glBindVertexArray(0);
}

Mesh *Mesh::createCube() {
  std::vector<Vertex> vertices;
  std::vector<unsigned int> indices;

  struct Face {
    float normal[3];
    float corners[4][3];
  };

  const Face faces[] = {
      {{0, 0, 1}, {{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}}},
      {{0, 0, -1}, {{1, -1, -1}, {-1, -1, -1}, {-1, 1, -1}, {1, 1, -1}}},
      {{1, 0, 0}, {{1, -1, 1}, {1, -1, -1}, {1, 1, -1}, {1, 1, 1}}},
      {{-1, 0, 0}, {{-1, -1, -1}, {-1, -1, 1}, {-1, 1, 1}, {-1, 1, -1}}},
      {{0, 1, 0}, {{-1, 1, 1}, {1, 1, 1}, {1, 1, -1}, {-1, 1, -1}}},
      {{0, -1, 0}, {{-1, -1, -1}, {1, -1, -1}, {1, -1, 1}, {-1, -1, 1}}}};

  for (const Face &face : faces) {
    const unsigned int start = static_cast<unsigned int>(vertices.size());

    for (const auto &corner : face.corners) {
      vertices.push_back({{corner[0], corner[1], corner[2]},
                          {face.normal[0], face.normal[1], face.normal[2]}});
    }

    indices.insert(indices.end(),
                   {start, start + 1, start + 2, start, start + 2, start + 3});
  }

  return new Mesh(vertices, indices);
}

Mesh *Mesh::createSphere(unsigned int sectors, unsigned int stacks) {
  if (sectors < 3 || stacks < 2)
    throw std::invalid_argument("Invalid sphere resolution.");

  std::vector<Vertex> vertices;
  std::vector<unsigned int> indices;

  for (unsigned int i = 0; i <= stacks; ++i) {
    const float stackAngle =
        Pi / 2.0f - Pi * static_cast<float>(i) / static_cast<float>(stacks);

    const float xy = std::cos(stackAngle);
    const float z = std::sin(stackAngle);

    for (unsigned int j = 0; j <= sectors; ++j) {
      const float sectorAngle =
          2.0f * Pi * static_cast<float>(j) / static_cast<float>(sectors);

      const float x = xy * std::cos(sectorAngle);
      const float y = xy * std::sin(sectorAngle);

      vertices.push_back({{x, y, z}, {x, y, z}});
    }
  }

  for (unsigned int i = 0; i < stacks; ++i) {
    unsigned int k1 = i * (sectors + 1);
    unsigned int k2 = k1 + sectors + 1;

    for (unsigned int j = 0; j < sectors; ++j, ++k1, ++k2) {
      if (i != 0) {
        indices.insert(indices.end(), {k1, k2, k1 + 1});
      }

      if (i != stacks - 1) {
        indices.insert(indices.end(), {k1 + 1, k2, k2 + 1});
      }
    }
  }

  return new Mesh(vertices, indices);
}
