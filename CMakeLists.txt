cmake_minimum_required(VERSION 3.16)
project(arm_sim LANGUAGES CXX)

find_package(mujoco 4.2 CONFIG REQUIRED HINTS "$ENV{HOME}/.local/opt/mujoco-4.2.0")
find_package(SDL2 CONFIG REQUIRED)

add_executable(ur5e_sim apps/ur5e_sim.cpp src/simulation.cpp src/viewer.cpp)
target_compile_features(ur5e_sim PRIVATE cxx_std_17)
target_compile_options(ur5e_sim PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(ur5e_sim PRIVATE include)
target_compile_definitions(ur5e_sim PRIVATE ARM_SCENE="${CMAKE_CURRENT_SOURCE_DIR}/models/ur5e/scene.xml")
target_link_libraries(ur5e_sim PRIVATE mujoco::mujoco SDL2::SDL2)

enable_testing()
add_test(NAME ur5e_round_trip COMMAND ur5e_sim --headless)
set_tests_properties(ur5e_round_trip PROPERTIES TIMEOUT 15)

add_executable(ur5e_ik_test tests/ik_test.cpp src/ik.cpp apps/02_ik_control.cpp)
target_compile_features(ur5e_ik_test PRIVATE cxx_std_17)
target_compile_options(ur5e_ik_test PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(ur5e_ik_test PRIVATE include)
target_link_libraries(ur5e_ik_test PRIVATE mujoco::mujoco)
add_test(NAME ur5e_ik COMMAND ur5e_ik_test "${CMAKE_CURRENT_SOURCE_DIR}/models/ur5e/scene.xml")
set_tests_properties(ur5e_ik PROPERTIES TIMEOUT 15)
