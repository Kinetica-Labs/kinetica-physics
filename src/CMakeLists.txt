# Библиотека движка: C++17, только стандартная библиотека. Подключается через add_subdirectory.
# Заголовки — в include/, исходники — здесь, по тем же разделам.
cmake_minimum_required(VERSION 3.16)

add_library(kinetica-physics STATIC
  math/Matrix3x3.cpp
  math/Quaternion.cpp
  math/StepMemory.cpp
  math/UpdatedCholesky.cpp
  math/WorkerPool.cpp
  dynamics/box_step/Frame.cpp
  dynamics/box_step/solver/PointJoints.cpp
  dynamics/box_step/threads/SolverTask.cpp
  dynamics/box_step/body/Motion.cpp
  dynamics/box_step/solver/Prepare.cpp
  dynamics/box_step/solver/Impacts.cpp
  dynamics/box_step/solver/Supports.cpp
  dynamics/box_step/graph/ContactSchedule.cpp
  dynamics/box_step/graph/Islands.cpp
  dynamics/box_step/contact/ContactGaps.cpp
  dynamics/box_step/contact/Recycle.cpp
  dynamics/box_step/contact/EmptyMemory.cpp
  dynamics/box_step/collision/ShapePairs.cpp
  dynamics/box_step/collision/ShapeTree.cpp
  dynamics/box_step/collision/TreeRebuild.cpp
  dynamics/box_step/collision/Continuous.cpp
  dynamics/box_step/collision/ShapeExtent.cpp
  dynamics/box_step/solver/ScalarContactSolver.cpp
  world/World.cpp
  world/VehicleConstraint.cpp
  world/IslandSleep.cpp
  world/AreaImpulse.cpp
  collision/ContactPair.cpp
  collision/ManifoldMemory.cpp
  collision/CandidateMemory.cpp
  collision/SeparationMemory.cpp
  collision/QuietPairs.cpp
  collision/PairFinder.cpp
  collision/RayCast.cpp
  collision/broadphase/DynamicTree.cpp
  dynamics/event_driven/ContactSolver.cpp
  dynamics/event_driven/ContactRows.cpp
  dynamics/event_driven/PairFriction.cpp
  dynamics/event_driven/ContactAssembly.cpp
  dynamics/event_driven/CoupledSolve.cpp
  dynamics/event_driven/SlidingStopSearch.cpp
  dynamics/event_driven/WarmStart.cpp
  dynamics/event_driven/ShockPropagation.cpp
  dynamics/event_driven/ContactSystem.cpp
  dynamics/event_driven/ActiveSet.cpp
  dynamics/event_driven/SetFactor.cpp
  dynamics/event_driven/BodySpaceSolve.cpp
  dynamics/event_driven/ExactStep.cpp
  dynamics/event_driven/EventSearch.cpp
  dynamics/event_driven/OverlapSeparation.cpp
  body/Body.cpp
  body/MassFrame.cpp
  body/PrincipalAxes.cpp
  body/CompoundBodyBuilder.cpp
  dynamics/time_stepping/SoftStep.cpp
  dynamics/time_stepping/EquilibriumStep.cpp
  dynamics/time_stepping/SoftContact.cpp
  dynamics/time_stepping/SpringContacts.cpp
  dynamics/time_stepping/IslandNormals.cpp
  dynamics/time_stepping/SupportNormals.cpp
  dynamics/time_stepping/ContactLevels.cpp
  dynamics/time_stepping/MissedContacts.cpp
  dynamics/time_stepping/PairReach.cpp
  dynamics/time_stepping/RollingFriction.cpp
  dynamics/time_stepping/CentreFriction.cpp
  dynamics/time_stepping/FrictionIslands.cpp
  dynamics/time_stepping/CoupledFriction.cpp
  dynamics/time_stepping/TrackedShapes.cpp
  dynamics/time_stepping/SoftJoint.cpp
  dynamics/time_stepping/DirectJoints.cpp
  joints/Joint.cpp
  joints/JointSet.cpp
  joints/SingleFreedomJoint.cpp
  joints/BallAndSocketJoint.cpp
  joints/HingeJoint.cpp
  joints/GearJoint.cpp
  joints/DistanceJoint.cpp
  joints/RackAndPinionJoint.cpp
  dynamics/WheelContact.cpp
  joints/SliderJoint.cpp
  joints/Path.cpp
  joints/PathJoint.cpp
  joints/CylindricalJoint.cpp
  joints/FixedJoint.cpp
  joints/CardanJoint.cpp
  joints/TetherJoint.cpp
  collision/shapes/ConvexShape.cpp
  collision/shapes/ConvexHull.cpp
  collision/shapes/Capsule.cpp
  collision/shapes/Cylinder.cpp
  collision/shapes/QuickHull.cpp
  collision/narrowphase/Gjk.cpp
  collision/narrowphase/Sat.cpp
  collision/narrowphase/NarrowPhaseAlgorithm.cpp
  collision/narrowphase/HullVsHullAlgorithm.cpp
  collision/narrowphase/HullVsRoundAlgorithm.cpp
  collision/narrowphase/RoundVsRoundAlgorithm.cpp
  collision/narrowphase/ContactPatch.cpp
  collision/narrowphase/ContactCandidate.cpp
  collision/shapes/ConvexDecomposition.cpp
  collision/shapes/Meshes.cpp
  debug/DebugGeometry.cpp)
target_include_directories(kinetica-physics PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../include)
target_compile_features(kinetica-physics PUBLIC cxx_std_17)
find_package(Threads REQUIRED)
target_link_libraries(kinetica-physics PUBLIC Threads::Threads) # пул потоков (math/WorkerPool.h)
if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_USE_PTHREADS_INIT)
  set_property(SOURCE math/StepMemory.cpp APPEND PROPERTY COMPILE_DEFINITIONS KP_PTHREAD_STEP_MEMORY)
endif()
# Слияние умножения со сложением (FMA) меняет биты от компилятора к компилятору — запрещено
# и движку, и всем, кто включает его заголовки.
target_compile_options(kinetica-physics PUBLIC -ffp-contract=off PRIVATE -Wall -Wextra -Wpedantic)
# Значение World::box3d по умолчанию видят все, кто включает World.h.
if(KP_FAST_STEP)
  target_compile_definitions(kinetica-physics PUBLIC KP_FAST_STEP)
endif()
# Только проходы пружин. У других единиц трансляции прежний набор команд.
if(KP_HOST_AVX2)
  set_source_files_properties(dynamics/time_stepping/SpringContacts.cpp PROPERTIES COMPILE_OPTIONS "-mavx2")
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|X86_64)$" AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_sources(kinetica-physics PRIVATE dynamics/box_step/solver/WideContactSolver.cpp collision/narrowphase/BoxAxes.cpp)
  set_source_files_properties(collision/narrowphase/BoxAxes.cpp PROPERTIES COMPILE_OPTIONS "-mavx2;-fno-math-errno")
  set_source_files_properties(collision/narrowphase/HullVsHullAlgorithm.cpp PROPERTIES COMPILE_DEFINITIONS KP_BOX_AXES)
  set_source_files_properties(dynamics/box_step/solver/WideContactSolver.cpp PROPERTIES COMPILE_OPTIONS "-mavx2;-fno-math-errno")
  set_source_files_properties(dynamics/box_step/Frame.cpp PROPERTIES COMPILE_DEFINITIONS KP_BOX_W8)
  if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    set_property(SOURCE dynamics/box_step/solver/WideContactSolver.cpp APPEND PROPERTY COMPILE_OPTIONS "-Wa,-muse-unaligned-vector-move")
  endif()
endif()
