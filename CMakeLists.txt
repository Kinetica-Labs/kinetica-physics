# kinetica-physics — движок твёрдых тел. Одна сборка на всё:
#   cmake -B build && cmake --build build -j && ctest --test-dir build
cmake_minimum_required(VERSION 3.16)
project(kinetica-physics CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
enable_testing()

set(kp_avx2_default OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|x86_64|amd64)$" AND NOT (MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU"))
  set(kp_avx2_default ON)
endif()
option(KP_HOST_AVX2 "Ядра процессора — с командами AVX2" ${kp_avx2_default})
# Быстрый шаг по умолчанию: OFF — «точно» (SoftStep, эталон хэша и CI), ON — «быстро» (как Box3D, World::box3d).
# Выбор во время работы — World::box3d; окно от этого ключа не зависит: в нём по умолчанию шаг как Box3D, --fast 0 — SoftStep.
option(KP_FAST_STEP "Быстрый шаг по умолчанию — как Box3D" OFF)

add_subdirectory(src)                # библиотека libkinetica-physics.a
add_subdirectory(tests)              # модульные проверки: unit-tests
add_subdirectory(examples)           # примеры использования
add_subdirectory(validation/studies) # приборы точности нового ядра
add_subdirectory(validation/engines) # наш движок на сценах сравнения с Box3D
# Окно просмотра на OpenGL — по желанию, потому что ему нужна внешняя библиотека GLFW:
#   cmake -B build -DKP_VIEWER=ON
option(KP_VIEWER "Окно просмотра на OpenGL (GLFW)" OFF)
if(KP_VIEWER)
  add_subdirectory(viewer)
endif()
# Массовый режим: ядра gpu/kernels исполняет процессор; с KP_GPU — и видеокарта NVIDIA (clang собирает их в PTX, драйвер грузится
# при запуске) — gpu/CMakeLists.txt.
option(KP_GPU "Расчёт на видеокарте (CUDA, clang)" OFF)
add_subdirectory(gpu)
