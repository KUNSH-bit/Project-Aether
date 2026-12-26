#pragma once

#include <glad/gl.h>

#include <string>

class Shader {
private:
  GLuint programId = 0;

  static GLuint compileShader(GLenum shaderType, const std::string &source);

public:
  Shader(const std::string &vertexPath, const std::string &fragmentPath);

  ~Shader();

  void use() const;
  void setInt(const std::string &name, int value) const;
  void setFloat(const std::string &name, float value) const;
  void setVec4(const std::string &name, float x, float y, float z,
               float w) const;
  void setMat4(const std::string &name, const float *matrix) const;

  GLuint getID() const;
};