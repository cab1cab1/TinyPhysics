cmake_minimum_required(VERSION 3.20)
project(TinyPhysics VERSION 1.0.0 LANGUAGES C CXX)
option(TINYPHYSICS_BUILD_SANDBOX "Build the Dear ImGui desktop sandbox" ON)
option(TINYPHYSICS_BUILD_TESTS "Build tests" ON)
option(TINYPHYSICS_BUILD_SHARED "Build a shared library for language bindings" ON)
option(TINYPHYSICS_BUILD_BENCHMARKS "Build reproducible physics benchmarks" OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
include(FetchContent)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
set(TP_SOURCES src/physics.cpp src/c_api.cpp)
if(TINYPHYSICS_BUILD_SHARED)
  add_library(tinyphysics SHARED ${TP_SOURCES})
  target_compile_definitions(tinyphysics PRIVATE TINYPHYSICS_EXPORTS TINYPHYSICS_BUILDING)
else()
  add_library(tinyphysics STATIC ${TP_SOURCES})
  target_compile_definitions(tinyphysics PUBLIC TINYPHYSICS_STATIC)
endif()
add_library(TinyPhysics::TinyPhysics ALIAS tinyphysics)
target_include_directories(tinyphysics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
set_target_properties(tinyphysics PROPERTIES OUTPUT_NAME tinyphysics EXPORT_NAME TinyPhysics)
if(MSVC)
  target_compile_options(tinyphysics PRIVATE /W4 /permissive-)
else()
  target_compile_options(tinyphysics PRIVATE -Wall -Wextra -Wpedantic)
endif()
if(TINYPHYSICS_BUILD_SANDBOX)
  if(APPLE)
    message(FATAL_ERROR "TinyPhysics supports Windows and Linux only; macOS is intentionally unsupported.")
  endif()
  find_package(OpenGL REQUIRED)
  FetchContent_Declare(glfw GIT_REPOSITORY https://github.com/glfw/glfw.git GIT_TAG 3.4 GIT_SHALLOW TRUE)
  FetchContent_Declare(imgui GIT_REPOSITORY https://github.com/ocornut/imgui.git GIT_TAG v1.91.8 GIT_SHALLOW TRUE)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(glfw)
  FetchContent_GetProperties(imgui)
  if(NOT imgui_POPULATED)
    FetchContent_Populate(imgui)
  endif()
  add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
  target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
  target_link_libraries(imgui PUBLIC glfw OpenGL::GL)
  add_executable(tinyphysics_sandbox app/main.cpp)
  target_link_libraries(tinyphysics_sandbox PRIVATE TinyPhysics::TinyPhysics imgui glfw OpenGL::GL)
  install(TARGETS tinyphysics_sandbox RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
if(TINYPHYSICS_BUILD_TESTS)
  enable_testing()
  add_executable(tinyphysics_tests tests/test_physics.cpp)
  target_link_libraries(tinyphysics_tests PRIVATE TinyPhysics::TinyPhysics)
  add_test(NAME tinyphysics_tests COMMAND tinyphysics_tests)
  find_program(DOTNET_EXECUTABLE dotnet)
  if(DOTNET_EXECUTABLE AND TINYPHYSICS_BUILD_SHARED AND NOT CMAKE_CXX_FLAGS MATCHES "sanitize")
   add_test(NAME csharp_integration
     COMMAND ${DOTNET_EXECUTABLE} run --project ${CMAKE_CURRENT_SOURCE_DIR}/tests/csharp/TinyPhysics.CSharpSmoke.csproj --nologo)
   set_tests_properties(csharp_integration PROPERTIES
     ENVIRONMENT "TINYPHYSICS_NATIVE_PATH=$<TARGET_FILE:tinyphysics>")
  endif()
endif()
if(TINYPHYSICS_BUILD_BENCHMARKS)
  add_executable(tinyphysics_benchmarks benchmarks/broad_phase.cpp)
  target_link_libraries(tinyphysics_benchmarks PRIVATE TinyPhysics::TinyPhysics)
endif()

install(TARGETS tinyphysics
   EXPORT TinyPhysicsTargets
   ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
   LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
   RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/tinyphysics DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT TinyPhysicsTargets
   FILE TinyPhysicsTargets.cmake
   NAMESPACE TinyPhysics::
   DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/TinyPhysics)
configure_package_config_file(
   cmake/TinyPhysicsConfig.cmake.in
   "${CMAKE_CURRENT_BINARY_DIR}/TinyPhysicsConfig.cmake"
   INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/TinyPhysics)
write_basic_package_version_file(
   "${CMAKE_CURRENT_BINARY_DIR}/TinyPhysicsConfigVersion.cmake"
   VERSION ${PROJECT_VERSION}
   COMPATIBILITY SameMajorVersion)
install(FILES
   "${CMAKE_CURRENT_BINARY_DIR}/TinyPhysicsConfig.cmake"
   "${CMAKE_CURRENT_BINARY_DIR}/TinyPhysicsConfigVersion.cmake"
   DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/TinyPhysics)
