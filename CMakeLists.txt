cmake_minimum_required(VERSION 3.16)
project(DynamicAeroSIM LANGUAGES CXX)
project(DynamicAeroSIM VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable ( DynamicAeroSIM
    "PhysicsSimulator/src/main.cpp"
    "PhysicsSimulator/src/physics/PhysicsObject.cpp"
    "PhysicsSimulator/src/physics/PhysicsWorld.cpp"
    "PhysicsSimulator/src/physics/Planet.cpp"
    "PhysicsSimulator/include/math/Quaternion.h"
    "PhysicsSimulator/include/math/Mat3.h"
    "PhysicsSimulator/src/app/InputSystem.cpp"
)

target_include_directories(DynamicAeroSIM PRIVATE PhysicsSimulator/include)

if (MSVC)
   target_compile_options(DynamicAeroSIM PRIVATE /W4)
else()
   target_compile_options(DynamicAeroSIM PRIVATE -Wall -Wextra -Wpedantic)
endif()
