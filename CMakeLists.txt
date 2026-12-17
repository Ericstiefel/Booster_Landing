cmake_minimum_required(VERSION 3.24)
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  set(CMAKE_CUDA_ARCHITECTURES native)  # build for the GPU in this machine
endif()
# Static runtime, to match the static CUDA runtime.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
project(RocketLanding LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

# Simulation: CUDA only, no graphics dependency.
add_library(sim STATIC src/sim/sim.cu src/sim/recording.cpp)
target_include_directories(sim PUBLIC src)
target_compile_definitions(sim PUBLIC _CRT_SECURE_NO_WARNINGS)

# Learning: the network and PPO, on the GPU. cuBLAS, the matrix library that comes with
# CUDA, does the multiplying. Flying a trained agent does not need it.
find_package(CUDAToolkit REQUIRED)
add_library(policy STATIC src/learn/policy.cpp)
target_link_libraries(policy PUBLIC sim)
add_library(learn STATIC src/learn/ppo.cu)
target_link_libraries(learn PUBLIC policy CUDA::cublas)
add_executable(train src/learn/train.cpp)
target_link_libraries(train PRIVATE learn)

# Viewer: raw Win32 + OpenGL 4.6, no third-party libraries.
add_executable(viewer
  src/app/main.cpp
  src/app/game.cpp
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
target_link_libraries(viewer PRIVATE policy opengl32 gdi32 user32 ole32 windowscodecs)
target_compile_definitions(viewer PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN
  ASSET_DIR="${CMAKE_SOURCE_DIR}/assets" AGENT_FILE="${CMAKE_SOURCE_DIR}/policies/agent.policy")
target_compile_options(viewer PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/W3>)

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
add_executable(test_physics tests/test_physics.cpp)
target_link_libraries(test_physics PRIVATE sim)
add_test(NAME physics COMMAND test_physics)
add_executable(test_agent tests/test_agent.cpp)
target_link_libraries(test_agent PRIVATE sim)
add_test(NAME agent COMMAND test_agent)
add_executable(test_learn tests/test_learn.cpp)
target_link_libraries(test_learn PRIVATE learn)
add_test(NAME learn COMMAND test_learn)
