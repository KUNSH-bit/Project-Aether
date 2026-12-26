cmake_minimum_required(VERSION 3.22)

project(ProjectAether LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(glad STATIC
    external/glad/src/gl.c
)

target_include_directories(glad PUBLIC
    external/glad/include
)

add_executable(ProjectAether

    src/main.cpp

    src/math/Mat4.cpp

    src/physics/Collision.cpp
    src/physics/Gravity.cpp

    src/simulation/Simulation.cpp
    src/simulation/SceneFactory.cpp

    src/rendering/Renderer.cpp
    src/rendering/Camera3D.cpp
    src/rendering/Shader.cpp
    src/rendering/Mesh.cpp
    src/rendering/SimulatorUI.cpp
    src/rendering/ImpactFlash.cpp

)

target_include_directories(ProjectAether
    PRIVATE include
)

find_package(SFML 3 REQUIRED COMPONENTS Graphics Window System)

set(IMGUI_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/external/imgui"
    CACHE PATH "Dear ImGui source directory" FORCE
)

set(IMGUI_SFML_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(IMGUI_SFML_BUILD_TESTING OFF CACHE BOOL "" FORCE)

add_subdirectory(external/imgui-sfml)

target_link_libraries(ProjectAether PRIVATE
    SFML::Graphics
    SFML::Window
    SFML::System
    glad
    ImGui-SFML::ImGui-SFML
)

add_custom_command(TARGET ProjectAether POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_CURRENT_SOURCE_DIR}/assets"
            "$<TARGET_FILE_DIR:ProjectAether>/assets"
)
