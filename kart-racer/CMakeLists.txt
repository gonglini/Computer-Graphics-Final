cmake_minimum_required(VERSION 3.20)

project(KartRacer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (MSVC)
  add_compile_options(/utf-8)
endif()

find_package(VTK REQUIRED)

# core: track, karts, race (no GUI)
add_library(kartcore STATIC
    src/core/Palette.h
    src/core/RoadModel.h         src/core/RoadModel.cpp
    src/core/SceneBuilder.h      src/core/SceneBuilder.cpp
    src/core/Track.h             src/core/Track.cpp
    src/core/Kart.h              src/core/Kart.cpp
    src/core/Race.h              src/core/Race.cpp
)
target_include_directories(kartcore PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(kartcore PUBLIC ${VTK_LIBRARIES})

# headless test: every kart must finish the race
add_executable(kart_sim src/kart_sim.cpp)
target_link_libraries(kart_sim PRIVATE kartcore)
vtk_module_autoinit(TARGETS kart_sim MODULES ${VTK_LIBRARIES})

# Qt application
find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL)
set(CMAKE_AUTOMOC ON)

add_executable(KartRacer WIN32
    src/app/main.cpp
    src/app/KartWindow.h         src/app/KartWindow.cpp
    src/app/PidActorManager.h    src/app/PidActorManager.cpp
    src/app/RawKeyboard.h        src/app/RawKeyboard.cpp
)
target_link_libraries(KartRacer PRIVATE kartcore Qt6::Widgets Qt6::OpenGL)
vtk_module_autoinit(TARGETS KartRacer MODULES ${VTK_LIBRARIES})
