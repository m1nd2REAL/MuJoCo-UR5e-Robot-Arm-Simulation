cmake_minimum_required(VERSION 3.20)
project(ur5e_studio LANGUAGES C CXX)

# 使用本机双语版的构建配方和依赖，在工程内单独生成测试程序。
set(STUDIO_SRC "$ENV{HOME}/.local/src/mujoco-studio-zh-4.2.0" CACHE PATH "Studio bilingual source tree")
set(STUDIO_BIN "$ENV{HOME}/.local/opt/mujoco-studio-zh-4.2.0/bin")
add_subdirectory("${STUDIO_SRC}" studio_zh EXCLUDE_FROM_ALL)
get_target_property(files mujoco_studio_zh SOURCES)
list(FILTER files EXCLUDE REGEX "/studio/main[.]cc$")
set_property(TARGET mujoco_studio_zh PROPERTY SOURCES "${files}")
set(arm_sources main.cpp ../apps/01_joint_control.cpp ../apps/02_ik_control.cpp ../src/ik.cpp)
target_sources(mujoco_studio_zh PRIVATE ${arm_sources})
set_source_files_properties(${arm_sources} TARGET_DIRECTORY mujoco_studio_zh
  PROPERTIES INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../include")
target_compile_definitions(mujoco_studio_zh PRIVATE ARM_SCENE="${CMAKE_CURRENT_SOURCE_DIR}/../models/ur5e/scene.xml")
set_target_properties(mujoco_studio_zh PROPERTIES
  OUTPUT_NAME ur5e_studio RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
  INSTALL_RPATH "$ENV{HOME}/.local/opt/mujoco-4.2.0/lib")
file(CREATE_LINK "${STUDIO_BIN}/assets" "${CMAKE_BINARY_DIR}/assets" SYMBOLIC)
file(CREATE_LINK "${STUDIO_BIN}/mujoco_plugin" "${CMAKE_BINARY_DIR}/mujoco_plugin" SYMBOLIC)
