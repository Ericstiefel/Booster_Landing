cmake_minimum_required(VERSION 3.24)
# Static runtime, to match the static CUDA runtime.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
project(RocketLanding VERSION 1.0 LANGUAGES CXX)

# CUDA is only for training and the tests. Without an NVIDIA card and the CUDA toolkit,
# just the viewer is built, which is all it takes to play or to watch the agent.
include(CheckLanguage)
check_language(CUDA)
find_program(NVIDIA_SMI nvidia-smi)
if(CMAKE_CUDA_COMPILER AND (NVIDIA_SMI OR DEFINED CMAKE_CUDA_ARCHITECTURES))
  set(HAVE_CUDA ON)
else()
  set(HAVE_CUDA OFF)
endif()
option(WITH_CUDA "Build the training program and the tests" ${HAVE_CUDA})
if(WITH_CUDA)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES native)  # build for the GPU in this machine
  endif()
  enable_language(CUDA)
else()
  message(STATUS "Without CUDA: building the viewer only, not training or the tests")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

# Flying on the processor, recordings, and the trained agent.
find_package(Threads REQUIRED)
add_library(policy STATIC src/learn/policy.cpp src/sim/recording.cpp src/sim/fly.cpp src/sim/launch.cpp src/sim/mission.cpp src/sim/home.cpp src/sim/ship_player.cpp src/sim/play.cpp)
target_include_directories(policy PUBLIC src)
target_compile_definitions(policy PUBLIC _CRT_SECURE_NO_WARNINGS)
target_link_libraries(policy PUBLIC Threads::Threads)

# Viewer: raw Win32 + OpenGL 4.6, no third-party libraries.
add_executable(viewer
  src/app/main.cpp
  src/app/game.cpp
  src/app/game_hud.cpp
  src/app/sound.cpp
  src/app/launch.cpp
  src/app/capture.cpp
  src/app/view.cpp
  src/app/video.cpp
  src/app/film.cpp
  src/render/gl.cpp
  src/render/window.cpp
  src/render/mesh.cpp
  src/render/models.cpp
  src/render/renderer.cpp
  src/render/steel.cpp
  src/render/image.cpp
  src/render/png.cpp)
target_link_libraries(viewer PRIVATE policy opengl32 gdi32 user32 winmm ole32 windowscodecs)
target_compile_definitions(viewer PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
target_compile_options(viewer PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/W3>)

# The download: cmake --build build --config Release --target package
install(TARGETS viewer RUNTIME DESTINATION .)
install(DIRECTORY assets DESTINATION .)
install(FILES policies/agent.policy policies/ship.policy DESTINATION policies)
install(FILES play.bat watch_agent.bat launch.bat DESTINATION .)
install(FILES packaging/README.txt DESTINATION .)
set(CPACK_GENERATOR ZIP)
set(CPACK_PACKAGE_FILE_NAME RocketLanding-windows)
include(CPack)

if(NOT WITH_CUDA)
  return()
endif()

# Simulation of many boosters at once, on the GPU.
add_library(sim STATIC src/sim/sim.cu)
target_link_libraries(sim PUBLIC policy)

# Learning: the network and PPO, on the GPU. cuBLAS, the matrix library that comes with
# CUDA, does the multiplying.
find_package(CUDAToolkit REQUIRED)
add_library(learn STATIC src/learn/ppo.cu)
target_link_libraries(learn PUBLIC sim CUDA::cublas)
add_executable(train src/learn/train.cpp)
target_link_libraries(train PRIVATE learn)

# The same for the ship: see src/sim/craft.h.
add_library(ship_learn STATIC src/sim/sim.cu src/learn/ppo.cu)
target_compile_definitions(ship_learn PUBLIC SHIP_AGENT)
target_link_libraries(ship_learn PUBLIC policy CUDA::cublas)
add_executable(train_ship src/learn/train.cpp)
target_link_libraries(train_ship PRIVATE ship_learn)

enable_testing()
add_executable(test_player tests/test_player.cpp)
target_link_libraries(test_player PRIVATE sim)
add_test(NAME player COMMAND test_player)
add_executable(test_catch tests/test_catch.cpp)
target_link_libraries(test_catch PRIVATE sim)
add_test(NAME catch COMMAND test_catch)
add_executable(test_recording tests/test_recording.cpp)
target_link_libraries(test_recording PRIVATE sim)
add_test(NAME recording COMMAND test_recording)
add_executable(test_launch tests/test_launch.cpp)
target_link_libraries(test_launch PRIVATE policy)
add_test(NAME launch COMMAND test_launch)
add_executable(test_mission tests/test_mission.cpp)
target_link_libraries(test_mission PRIVATE policy)
add_test(NAME mission COMMAND test_mission)
add_test(NAME mission_agent COMMAND test_mission ${CMAKE_SOURCE_DIR}/policies/agent.policy)
add_executable(test_home tests/test_home.cpp)
target_link_libraries(test_home PRIVATE policy)
add_test(NAME home COMMAND test_home)
add_executable(test_ship_player tests/test_ship_player.cpp)
target_link_libraries(test_ship_player PRIVATE policy)
add_test(NAME ship_player COMMAND test_ship_player)
add_executable(test_play tests/test_play.cpp)
target_link_libraries(test_play PRIVATE policy)
add_test(NAME play COMMAND test_play ${CMAKE_SOURCE_DIR}/policies/agent.policy ${CMAKE_SOURCE_DIR}/policies/ship.policy)
add_executable(test_physics tests/test_physics.cpp)
target_link_libraries(test_physics PRIVATE sim)
add_test(NAME physics COMMAND test_physics)
add_executable(test_agent tests/test_agent.cpp)
target_link_libraries(test_agent PRIVATE sim)
add_test(NAME agent COMMAND test_agent)
add_executable(test_fly tests/test_fly.cpp)
target_link_libraries(test_fly PRIVATE sim policy)
add_test(NAME fly COMMAND test_fly WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
add_executable(test_learn tests/test_learn.cpp)
target_link_libraries(test_learn PRIVATE learn)
add_test(NAME learn COMMAND test_learn)
add_executable(test_ship tests/test_ship.cpp)
target_link_libraries(test_ship PRIVATE ship_learn)
add_test(NAME ship COMMAND test_ship ${CMAKE_SOURCE_DIR}/policies/ship.policy)
