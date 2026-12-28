# kinetica-physics — движок твёрдых тел:
#   cmake -B build && cmake --build build -j && ctest --test-dir build
cmake_minimum_required(VERSION 3.16)
project(kinetica-physics CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
enable_testing()

add_subdirectory(src)      # библиотека libkinetica-physics.a
add_subdirectory(scenes)   # сцены: общие для окна и проверок
add_subdirectory(examples) # шесть примеров
add_subdirectory(tests)    # модульные проверки и проверки сценами

option(KP_BINDINGS "Библиотека для других языков: фасад на Си и Python" OFF)
if(KP_BINDINGS)
  add_subdirectory(bindings)
endif()

option(KP_VIEWER "Окно просмотра на OpenGL" OFF) # тянет GLFW и Dear ImGui
if(KP_VIEWER)
  add_subdirectory(viewer)
endif()
