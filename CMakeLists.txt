cmake_minimum_required(VERSION 3.20)

project(ProjectAether LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(ProjectAether

    src/main.cpp

    src/math/Vec3.cpp

    src/physics/CelestialBody.cpp
    src/physics/Gravity.cpp

    src/simulation/Simulation.cpp
    src/simulation/SceneFactory.cpp

    src/rendering/Renderer.cpp

)

target_include_directories(ProjectAether
    PRIVATE include
)

find_package(SFML 3 REQUIRED COMPONENTS Graphics Window System)

target_link_libraries(ProjectAether PRIVATE
    SFML::Graphics
    SFML::Window
    SFML::System
)

file(
    COPY ${C:\Users\Kunsh Agarwal\Downloads\c++ coding projects\ProjectAether}/assets
    DESTINATION ${C:\Users\Kunsh Agarwal\Downloads\c++ coding projects\ProjectAether}
)
