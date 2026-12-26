#pragma once

#include <glad/gl.h>

#include <vector>

struct Vertex {
  float position[3];
  float normal[3];
};

class Mesh {
private:
  GLuint VAO = 0;
  GLuint VBO = 0;
  GLuint EBO = 0;

  GLsizei indexCount = 0;

public:
  Mesh(const std::vector<Vertex> &vertices,
       const std::vector<unsigned int> &indices);

  ~Mesh();

  Mesh(const Mesh &) = delete;
  Mesh &operator=(const Mesh &) = delete;

  void draw() const;

  static Mesh *createCube();
  static Mesh *createSphere(unsigned int sectors = 48,
                            unsigned int stacks = 32);
};
