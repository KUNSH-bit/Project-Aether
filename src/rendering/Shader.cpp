#include "rendering/Shader.hpp"

#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace {
std::string readFile(const std::string &path) {
  std::ifstream file(path);

  if (!file.is_open()) {
    throw std::runtime_error("Failed to open shader file: " + path);
  }

  std::stringstream buffer;
  buffer << file.rdbuf();

  return buffer.str();
}

GLint getUniformLocation(GLuint programId, const std::string &name) {
  GLint location = glGetUniformLocation(programId, name.c_str());

  if (location == -1) {
    std::cerr << "Warning: Uniform not found: " << name << '\n';
  }

  return location;
}
} // namespace

GLuint Shader::compileShader(GLenum shaderType, const std::string &source) {
  GLuint shader = glCreateShader(shaderType);

  const char *sourceCode = source.c_str();

  glShaderSource(shader, 1, &sourceCode, nullptr);

  glCompileShader(shader);

  GLint success = GL_FALSE;

  glGetShaderiv(shader, GL_COMPILE_STATUS, &success);

  if (!success) {
    GLint logLength = 0;

    glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &logLength);

    std::vector<GLchar> log(static_cast<std::size_t>(logLength) + 1);

    glGetShaderInfoLog(shader, logLength, nullptr, log.data());

    std::string message =
        "Shader compilation failed:\n" + std::string(log.data());

    glDeleteShader(shader);

    throw std::runtime_error(message);
  }

  return shader;
}

Shader::Shader(const std::string &vertexPath, const std::string &fragmentPath) {
  GLuint vertexShader = 0;
  GLuint fragmentShader = 0;

  try {
    const std::string vertexSource = readFile(vertexPath);

    const std::string fragmentSource = readFile(fragmentPath);

    vertexShader = compileShader(GL_VERTEX_SHADER, vertexSource);

    fragmentShader = compileShader(GL_FRAGMENT_SHADER, fragmentSource);

    programId = glCreateProgram();

    glAttachShader(programId, vertexShader);
    glAttachShader(programId, fragmentShader);

    glLinkProgram(programId);

    GLint success = GL_FALSE;

    glGetProgramiv(programId, GL_LINK_STATUS, &success);

    if (!success) {
      GLint logLength = 0;

      glGetProgramiv(programId, GL_INFO_LOG_LENGTH, &logLength);

      std::vector<GLchar> log(static_cast<std::size_t>(logLength) + 1);

      glGetProgramInfoLog(programId, logLength, nullptr, log.data());

      throw std::runtime_error("Shader linking failed:\n" +
                               std::string(log.data()));
    }

    std::cout << "[Shader] Successfully compiled and linked: " << vertexPath
              << " + " << fragmentPath << '\n';
  } catch (...) {
    if (vertexShader != 0)
      glDeleteShader(vertexShader);

    if (fragmentShader != 0)
      glDeleteShader(fragmentShader);

    if (programId != 0) {
      glDeleteProgram(programId);
      programId = 0;
    }

    throw;
  }

  glDeleteShader(vertexShader);
  glDeleteShader(fragmentShader);
}

Shader::~Shader() {
  if (programId != 0) {
    glDeleteProgram(programId);
  }
}

void Shader::use() const { glUseProgram(programId); }

void Shader::setInt(const std::string &name, int value) const {
  glUniform1i(getUniformLocation(programId, name), value);
}

void Shader::setFloat(const std::string &name, float value) const {
  glUniform1f(getUniformLocation(programId, name), value);
}

void Shader::setVec4(const std::string &name, float x, float y, float z,
                     float w) const {
  glUniform4f(getUniformLocation(programId, name), x, y, z, w);
}

void Shader::setMat4(const std::string &name, const float *matrix) const {
  glUniformMatrix4fv(getUniformLocation(programId, name), 1, GL_FALSE, matrix);
}

GLuint Shader::getID() const { return programId; }
