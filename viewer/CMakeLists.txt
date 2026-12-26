# Окно просмотра на OpenGL. Внешние библиотеки нужны только ему, движок от них не зависит:
#   GLFW — окно и ввод (zlib): берётся установленная в системе, иначе скачивается версия 3.4;
#   Dear ImGui — панель (MIT): субрепозиторий external/imgui, версия 1.92.7.
# GLFW закреплён контрольной суммой; перечень — в THIRD_PARTY_NOTICES.md.
include(FetchContent)
# Ключ DOWNLOAD_EXTRACT_TIMESTAMP есть с CMake 3.24; проект требует 3.16 (Ubuntu 22.04 — 3.22).
set(KP_EXTRACT_TIMESTAMP)
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)
  set(KP_EXTRACT_TIMESTAMP DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
endif()

find_package(glfw3 3.3 QUIET)
if(NOT glfw3_FOUND)
  set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE) # X11 хватает; Wayland потребовал бы wayland-scanner
  FetchContent_Declare(glfw
    URL https://github.com/glfw/glfw/archive/7b6aead9fb88b3623e3b3725ebb42670cbe4c579.tar.gz
    URL_HASH SHA256=169d49096e339caabbc12e1762273c5cb9130a535a282ba46cf5c14ab6e55694
    ${KP_EXTRACT_TIMESTAMP})
  FetchContent_MakeAvailable(glfw)
endif()
find_package(OpenGL REQUIRED)

# У ImGui нет своей сборки: исходники добавляются в проект. Рисует он тем же старым OpenGL, что и окно.
set(imgui_SOURCE_DIR ${PROJECT_SOURCE_DIR}/external/imgui)
if(NOT EXISTS ${imgui_SOURCE_DIR}/imgui.cpp)
  message(FATAL_ERROR "Нет external/imgui. Выполните: git submodule update --init")
endif()
add_library(imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl2.cpp)
target_include_directories(imgui SYSTEM PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
target_link_libraries(imgui PUBLIC glfw OpenGL::GL)

add_executable(viewer main.cpp Viewer.cpp Panel.cpp GlRenderer.cpp Screenshot.cpp Scenes.cpp)
target_link_libraries(viewer PRIVATE kinetica-physics kinetica-scenes imgui)
target_compile_options(viewer PRIVATE -Wall -Wextra)
