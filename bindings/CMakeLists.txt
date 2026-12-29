# Библиотека для других языков: один файл libkphysics.so (.dylib, .dll) с функциями kphysics.h и движком внутри.
enable_language(C)

add_library(kphysics SHARED kphysics.cpp)
target_include_directories(kphysics PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kphysics PRIVATE kinetica-physics)
target_compile_definitions(kphysics PRIVATE KP_BUILDING_LIBRARY)
target_compile_options(kphysics PRIVATE -Wall -Wextra)
# Наружу видны только функции kphysics.h: имена движка не должны встретиться с чужими.
set_target_properties(kphysics PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
if(UNIX AND NOT APPLE)
  target_link_options(kphysics PRIVATE -Wl,--exclude-libs,ALL)
endif()
# MinGW: Python ищет kphysics.dll, без приставки lib. Библиотеки компилятора — внутри: рядом с Python их нет,
# и файл не загрузился бы.
if(MINGW)
  set_target_properties(kphysics PROPERTIES PREFIX "")
  target_link_options(kphysics PRIVATE -static)
endif()
# Код внутри библиотеки обязан работать по любому адресу. Без KP_BINDINGS движок собирается как прежде.
set_target_properties(kinetica-physics PROPERTIES POSITION_INDEPENDENT_CODE ON)

# pip install . кладёт библиотеку в пакет kphysics, рядом с его __init__.py (pyproject.toml).
install(TARGETS kphysics LIBRARY DESTINATION . COMPONENT python RUNTIME DESTINATION . COMPONENT python)

# Заголовок понимает настоящий компилятор Си.
add_executable(first-cube-c tests/first_cube.c)
target_link_libraries(first-cube-c PRIVATE kphysics)
target_compile_options(first-cube-c PRIVATE -std=c99 -Wall -Wextra -Wpedantic)
add_test(NAME bindings-c COMMAND first-cube-c)
set_tests_properties(bindings-c PROPERTIES PASS_REGULAR_EXPRESSION "0\\.500[01]")

# Одна сцена из C++ и из Python: ответы обязаны совпасть до бита.
add_executable(bindings-reference tests/Reference.cpp)
target_link_libraries(bindings-reference PRIVATE kinetica-physics)
target_compile_options(bindings-reference PRIVATE -Wall -Wextra)
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME bindings-python
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_kphysics.py $<TARGET_FILE:bindings-reference>)
  add_test(NAME example-python COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/python/falling_ball.py)
  set_tests_properties(example-python PROPERTIES PASS_REGULAR_EXPRESSION "0\\.0 с  3\\.00 м")
  set_tests_properties(bindings-python example-python PROPERTIES ENVIRONMENT
    "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/python;KPHYSICS_LIBRARY=$<TARGET_FILE:kphysics>;PYTHONDONTWRITEBYTECODE=1")
endif()
