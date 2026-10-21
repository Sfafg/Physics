cmake_minimum_required(VERSION 3.30.1)

project(Physics)

set(CMAKE_CXX_STANDARD 23)
add_definitions(-DCMAKE_EXPORT_COMPILE_COMMANDS=ON)

set(TESTS_ROOT "${PROJECT_SOURCE_DIR}/tests")
set(SRC_ROOT "${PROJECT_SOURCE_DIR}/src")
set(RESOURCES_ROOT "${PROJECT_SOURCE_DIR}/resources")
set(RESOURCES_OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/resources")
set(SHADER_ROOT "${SRC_ROOT}/shaders")
set(SHADER_OUTPUT_DIR "${RESOURCES_OUTPUT_DIR}/shaders")
# set(CMAKE_EXE_LINKER_FLAGS "-static")

# set(CMAKE_CXX_FLAGS "-O3 -Wall -Wextra")
# set(CMAKE_CXX_FLAGS "-g -pg -no-pie")

set(SRC
    ${SRC_ROOT}/Renderer.cpp
    ${SRC_ROOT}/Components.cpp
    ${SRC_ROOT}/Constraints.cpp
    ${SRC_ROOT}/ColliderManager.cpp
    ${SRC_ROOT}/GPUDrivenRendererSystem.cpp
    ${SRC_ROOT}/DepthPyramid.cpp
    ${SRC_ROOT}/Mesh.cpp
    ${SRC_ROOT}/ObjLoader.cpp
    ${SRC_ROOT}/SpatialHashGrid.cpp
    ${SRC_ROOT}/BVH.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/imgui/imgui_tables.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/imgui/imgui.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/imgui/imgui_draw.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/imgui/imgui_widgets.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/imgui/imgui_impl_glfw.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/imgui/imgui_impl_vulkan.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/include/imgui/imgui_demo.cpp
)

set(SHADERS
    ${SHADER_ROOT}/Renderer.comp
    ${SHADER_ROOT}/ClearInstructions.comp
    ${SHADER_ROOT}/Reduction.comp
    ${SHADER_ROOT}/shader.frag
    ${SHADER_ROOT}/shader.vert
    ${SHADER_ROOT}/passthrough.vert
)

set(RESOURCES
    ${RESOURCES_ROOT}/Box.obj
    ${RESOURCES_ROOT}/Sphere.obj
    ${RESOURCES_ROOT}/Cylinder.obj
    ${RESOURCES_ROOT}/LibreBaskerville-Regular.ttf
)

file(MAKE_DIRECTORY ${TESTS_ROOT} ${SRC_ROOT} ${RESOURCES_ROOT} ${RESOURCES_OUTPUT_DIR} ${SHADER_ROOT} ${SHADER_OUTPUT_DIR})

# SHADERS
find_program(GLSLC_EXECUTABLE glslc)
if(NOT GLSLC_EXECUTABLE)
    message(FATAL_ERROR "glslc not found. Set GLSLC_EXECUTABLE manually or add to PATH.")
endif()
foreach(SHADER ${SHADERS})
    string(REPLACE "${SHADER_ROOT}/" "" SHADER_NAME "${SHADER}")
    add_custom_command(
        OUTPUT "${SHADER_OUTPUT_DIR}/${SHADER_NAME}.spv"
        COMMAND "${GLSLC_EXECUTABLE}" "${SHADER}" -I"${CMAKE_CURRENT_SOURCE_DIR}/include" -o "${SHADER_OUTPUT_DIR}/${SHADER_NAME}.spv"
        DEPENDS "${SHADER}"
        COMMENT "Compiling Shader: ${SHADER_NAME}.spv"
    )
    list(APPEND SHADER_DEPEND "${SHADER_OUTPUT_DIR}/${SHADER_NAME}.spv")
endforeach()

add_custom_target(Shaders ALL DEPENDS ${SHADER_DEPEND})

# RESOURCES
foreach(RESOURCE ${RESOURCES})
    string(REPLACE "${RESOURCES_ROOT}/" "" RESOURCE_NAME "${RESOURCE}")
    add_custom_command(
        OUTPUT "${RESOURCES_OUTPUT_DIR}/${RESOURCE_NAME}"
        COMMAND ${CMAKE_COMMAND} -E copy "${RESOURCE}" "${RESOURCES_OUTPUT_DIR}/${RESOURCE_NAME}"
        DEPENDS "${RESOURCE}"
        COMMENT "Copying resource: ${RESOURCE_NAME}"
    )
    list(APPEND RESOURCE_DEPEND "${RESOURCES_OUTPUT_DIR}/${RESOURCE_NAME}")
endforeach()

add_custom_target(Resources ALL DEPENDS ${RESOURCE_DEPEND})

# Physics
include(FetchContent)
FetchContent_Declare(
  VGraphics
  GIT_REPOSITORY "https://github.com/Sfafg/VGraphics.git"
  GIT_TAG main
)
FetchContent_MakeAvailable(VGraphics)
FetchContent_Declare(
  glfw
  GIT_REPOSITORY https://github.com/glfw/glfw.git
  GIT_TAG master
  CMAKE_CACHE_ARGS
    -DGLFW_BUILD_WAYLAND:BOOL=ON
    -DGLFW_BUILD_X11:BOOL=OFF
    -DGLFW_BUILD_DOCS:BOOL=OFF
)
FetchContent_MakeAvailable(glfw)
find_package(Vulkan REQUIRED)
find_package(TBB REQUIRED)

add_executable(Physics ${SRC} ${TESTS_ROOT}/Source.cpp)
target_link_libraries(Physics PRIVATE glfw Vulkan::Vulkan TBB::tbb VGraphics )

target_precompile_headers(Physics PUBLIC "${VGraphics_SOURCE_DIR}/src/VG/VG.h")
target_include_directories(Physics PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include>
)

target_include_directories(Physics PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${VGraphics_SOURCE_DIR}/src"
)
add_dependencies(Physics Shaders Resources)
