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
  # шаг мира
  DynamicsTests.cpp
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
  SkewedPairsTests.cpp
  # сочленения и машина
  JointReactionTests.cpp
  GearTests.cpp
  LinkageTests.cpp
  WheelTests.cpp
  VehicleTests.cpp)
target_link_libraries(unit-tests PRIVATE kinetica-physics)
target_include_directories(unit-tests PRIVATE ${PROJECT_SOURCE_DIR}/src) # и закрытые заголовки: проверяются части шага
target_compile_options(unit-tests PRIVATE -Wall -Wextra)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|X86_64)$" AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # Формулы точного решателя встраиваются из ConeMath.h: здесь они обязаны собраться теми же командами, что в библиотеке.
  set_source_files_properties(ConeSolverTests.cpp PROPERTIES COMPILE_OPTIONS "-mavx2;-fno-math-errno")
endif()
add_test(NAME unit-tests COMMAND unit-tests)
# Правило детерминизма: в библиотеке нет вызовов sin, cos, exp и прочих функций libm.
add_test(NAME no-libm COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/check_no_libm.sh $<TARGET_FILE:kinetica-physics>)
# То же для сцен: синус, вычисленный компилятором при сборке, и синус библиотеки расходятся в последнем
# бите, и сцена с ним строилась по-разному у g++ и clang++ (чаша, 2026-11-20).
add_test(NAME no-libm-scenes COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/check_no_libm.sh $<TARGET_FILE:kinetica-scenes>)

# Леммы площадки касания проверяет решатель Z3, если он есть в системе (proofs/).
find_program(Z3_SOLVER z3)
if(Z3_SOLVER)
  add_test(NAME contact-patch-lemmas COMMAND ${CMAKE_SOURCE_DIR}/proofs/check.sh)
endif()

# Модели Why3 (proofs/why3/) — если Why3 установлен (opam, переключатель default).
find_program(WHY3 why3 HINTS $ENV{HOME}/.opam/default/bin)
if(WHY3)
  add_test(NAME why3-models COMMAND ${CMAKE_SOURCE_DIR}/proofs/why3/check.sh)
endif()
