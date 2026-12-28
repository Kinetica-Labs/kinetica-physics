# Модульные проверки движка: каждая сверяет одну функцию с известным точным ответом.
add_executable(unit-tests
  main.cpp
  # формы и касания
  GeometryTests.cpp
  HullTests.cpp
  CollisionTests.cpp
  ContactPatchTests.cpp
  ContactSearchTests.cpp
  PropertyTests.cpp
  SymmetryTests.cpp
  # шаг мира
  UserMathTests.cpp
  MotionTests.cpp
  ContactMotionTests.cpp
  ForceTests.cpp
  CompoundBodyTests.cpp
  FilterAndRayTests.cpp
  RemovalTests.cpp
  TouchEventTests.cpp
  ThreadsAndMemoryTests.cpp
  ExactContactTests.cpp
  PatchFrictionTests.cpp
  SeamTests.cpp
  RealtimeStepTests.cpp
  PendulumTests.cpp
  ConeLimitTests.cpp
  DriveTests.cpp
  JointKindsTests.cpp
  RestingIslandsTests.cpp
  ConeSolverTests.cpp
  ElasticImpactTests.cpp
  HeadOnTests.cpp
  # сочленения и машина
  JointTests.cpp
  PathJointTests.cpp
  JointForceTests.cpp
  JointReactionTests.cpp
  GearTests.cpp
  LinkageTests.cpp
  ElasticWeldTests.cpp
  VehicleTests.cpp)
target_link_libraries(unit-tests PRIVATE kinetica-physics kinetica-scenes)
target_compile_options(unit-tests PRIVATE -Wall -Wextra)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|X86_64)$" AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # Формулы точного решателя встраиваются из ConeMath.hpp: здесь они обязаны собраться теми же командами, что в библиотеке.
  set_source_files_properties(ConeSolverTests.cpp PROPERTIES COMPILE_OPTIONS "-mavx2;-fno-math-errno")
  if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    set_property(SOURCE ConeSolverTests.cpp APPEND PROPERTY COMPILE_OPTIONS "-Wa,-muse-unaligned-vector-move")
  endif()
endif()
add_test(NAME unit-tests COMMAND unit-tests)
# Правило детерминизма: в библиотеке нет вызовов sin, cos, exp и прочих функций libm.
add_test(NAME no-libm COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/check_no_libm.sh $<TARGET_FILE:kinetica-physics>)
# То же для сцен: синус, вычисленный компилятором при сборке, и синус библиотеки расходятся в последнем
# бите, и сцена с ним строилась по-разному у g++ и clang++ (чаша, 2026-11-20).
add_test(NAME no-libm-scenes COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/check_no_libm.sh $<TARGET_FILE:kinetica-scenes>)

# Каждый отрывок книги docs/ сверяется с движком, каждая ссылка — с разделом: книга не расходится с кодом.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME book-code COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/docs/book_code.py --check)
endif()

add_subdirectory(scenes)
