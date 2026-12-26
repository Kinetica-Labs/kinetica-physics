# Библиотека движка: C++17, только стандартная библиотека. Подключается через add_subdirectory.
# Заголовок лежит рядом со своим кодом; вход для программ — include/kphysics.hpp. Разделы идут снизу вверх, и
# каждый знает только о тех, что стоят раньше (порядок — в README.md).
cmake_minimum_required(VERSION 3.16)

add_library(kinetica-physics STATIC
  # память кадра
  memory/StepMemory.cpp

  # векторы, матрицы, линейные системы
  math/AndersonMixing.cpp
  math/BodyMatrix.cpp
  math/Matrix3x3.cpp
  math/Quaternion.cpp
  math/UpdatedCholesky.cpp

  # потоки
  threads/FrameScheduler.cpp
  threads/WorkerPool.cpp

  # выпуклые формы и сетки
  collision/shapes/Capsule.cpp
  collision/shapes/ConvexDecomposition.cpp
  collision/shapes/ConvexHull.cpp
  collision/shapes/ConvexShape.cpp
  collision/shapes/Cylinder.cpp
  collision/shapes/Facet.cpp
  collision/shapes/Meshes.cpp
  collision/shapes/QuickHull.cpp
  collision/shapes/VoxelGrid.cpp

  # касание одной пары форм
  collision/narrowphase/ContactCandidate.cpp
  collision/narrowphase/ContactPatch.cpp
  collision/narrowphase/HullVsHullAlgorithm.cpp
  collision/narrowphase/HullVsRoundAlgorithm.cpp
  collision/narrowphase/NarrowPhaseAlgorithm.cpp
  collision/narrowphase/RoundVsRoundAlgorithm.cpp
  collision/narrowphase/Sat.cpp
  collision/narrowphase/TubeContact.cpp
  collision/narrowphase/WideHullAxes.cpp

  # площадка касания основного шага
  collision/contact_patch/BoxPatch.cpp
  collision/contact_patch/FacetPatch.cpp
  collision/contact_patch/RoundVsHullPatch.cpp
  collision/contact_patch/RoundVsRoundPatch.cpp

  # тело: масса, поза, импульс
  body/Body.cpp
  body/BodyState.cpp
  body/CompoundBodyBuilder.cpp
  body/MassFrame.cpp
  body/PrincipalAxes.cpp

  # сочленения
  joints/BallAndSocketJoint.cpp
  joints/CardanJoint.cpp
  joints/DistanceJoint.cpp
  joints/ElasticWeldJoint.cpp
  joints/GearJoint.cpp
  joints/HingeJoint.cpp
  joints/Joint.cpp
  joints/JointReaction.cpp
  joints/JointSet.cpp
  joints/Path.cpp
  joints/PathJoint.cpp
  joints/RackAndPinionJoint.cpp
  joints/SingleFreedomJoint.cpp
  joints/SliderJoint.cpp
  joints/TetherJoint.cpp

  # какие тела касаются
  collision/ContactFromManifold.cpp
  collision/ContactPair.cpp
  collision/ContactSearch.cpp
  collision/ContinuousCollision.cpp
  collision/DynamicTree.cpp
  collision/InheritImpulses.cpp
  collision/Neighbours.cpp
  collision/PairFinder.cpp
  collision/PartPlacement.cpp
  collision/PartShape.cpp
  collision/SealedFaces.cpp
  collision/RayCast.cpp
  collision/ShapeTree.cpp
  collision/ShapeTreeRebuild.cpp


  # острова касаний, сон, колесо
  dynamics/Integrator.cpp
  dynamics/Islands.cpp
  dynamics/RestingIslands.cpp
  dynamics/WheelContact.cpp

  # проходы по касаниям
  dynamics/sequential_impulse/ContactSchedule.cpp
  dynamics/sequential_impulse/EnergyGuard.cpp
  dynamics/sequential_impulse/HeavyOnLight.cpp
  dynamics/sequential_impulse/ScalarContactSolver.cpp
  dynamics/sequential_impulse/WideContactSolver.cpp

  # удары
  dynamics/impacts/FlyingPairs.cpp
  dynamics/impacts/ImpactSequence.cpp
  dynamics/impacts/ImpactGroup.cpp
  dynamics/impacts/ImpactSpread.cpp
  dynamics/impacts/StruckPoint.cpp

  # цепочки сочленений
  dynamics/linkage/Linkage.cpp
  dynamics/linkage/LinkageEnergy.cpp
  dynamics/linkage/LinkageMatrix.cpp
  dynamics/linkage/LinkageSearch.cpp
  dynamics/linkage/LinkageStretch.cpp
  dynamics/linkage/LinkedJoint.cpp
  dynamics/linkage/MidpointPush.cpp
  dynamics/linkage/PointLockRow.cpp
  dynamics/linkage/TurnedLinkageMatrix.cpp

  # точный решатель острова
  dynamics/cone_solver/ConeCoast.cpp
  dynamics/cone_solver/ConeIslands.cpp
  dynamics/cone_solver/ConeKick.cpp
  dynamics/cone_solver/ConePiece.cpp
  dynamics/cone_solver/ConePlan.cpp
  dynamics/cone_solver/ConePushOut.cpp
  dynamics/cone_solver/ConeRounds.cpp
  dynamics/cone_solver/ConeSolver.cpp
  dynamics/cone_solver/ConeSystem.cpp
  dynamics/cone_solver/ContactNow.cpp
  dynamics/cone_solver/ContactSnapshot.cpp
  dynamics/cone_solver/DrivenSupports.cpp
  dynamics/cone_solver/IslandGraph.cpp
  dynamics/cone_solver/HoldSubstitution.cpp
  dynamics/cone_solver/JointArcs.cpp
  dynamics/cone_solver/JointPatch.cpp
  dynamics/cone_solver/JointedPieceEnergy.cpp
  dynamics/cone_solver/LandingPrediction.cpp
  dynamics/cone_solver/LinePatch.cpp
  dynamics/cone_solver/PathLanes.cpp
  dynamics/cone_solver/PieceContacts.cpp
  dynamics/cone_solver/PieceProblem.cpp
  dynamics/cone_solver/PieceProblemPoses.cpp
  dynamics/cone_solver/PillarPlan.cpp
  dynamics/cone_solver/Pillars.cpp
  dynamics/cone_solver/ProximalRound.cpp
  dynamics/cone_solver/SingleBodySolver.cpp

  # основной шаг мира
  dynamics/realtime/ElasticImpacts.cpp
  dynamics/realtime/FrameData.cpp
  dynamics/realtime/FrameEnd.cpp
  dynamics/realtime/FrameSolver.cpp
  dynamics/realtime/JointSolver.cpp
  dynamics/realtime/PointLockSolver.cpp
  dynamics/realtime/RealtimeStep.cpp
  dynamics/realtime/SoftJoint.cpp
  dynamics/realtime/RealtimeStepObservation.cpp

  # точный шаг
  dynamics/exact/ActiveSet.cpp
  dynamics/exact/BodySpaceSolve.cpp
  dynamics/exact/BondShake.cpp
  dynamics/exact/ContactAssembly.cpp
  dynamics/exact/ContactLever.cpp
  dynamics/exact/ContactRows.cpp
  dynamics/exact/ContactSolver.cpp
  dynamics/exact/ContactSystem.cpp
  dynamics/exact/CoupledSolve.cpp
  dynamics/exact/EdgeLine.cpp
  dynamics/exact/EventSearch.cpp
  dynamics/exact/ExactStep.cpp
  dynamics/exact/FrictionMixing.cpp
  dynamics/exact/GapDrift.cpp
  dynamics/exact/OverlapSeparation.cpp
  dynamics/exact/PairFriction.cpp
  dynamics/exact/SetFactor.cpp
  dynamics/exact/SlidingStopSearch.cpp
  dynamics/exact/WarmStart.cpp


  # мир: всё вместе
  world/AreaImpulse.cpp
  world/DebugGeometry.cpp
  world/IslandSleep.cpp
  world/VehicleConstraint.cpp
  world/World.cpp)
target_include_directories(kinetica-physics
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../include ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(kinetica-physics PUBLIC cxx_std_17)
find_package(Threads REQUIRED)
target_link_libraries(kinetica-physics PUBLIC Threads::Threads) # пул потоков (threads/WorkerPool.hpp)
if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_USE_PTHREADS_INIT)
  set_property(SOURCE memory/StepMemory.cpp APPEND PROPERTY COMPILE_DEFINITIONS KP_PTHREAD_STEP_MEMORY)
endif()

# Слияние умножения со сложением (FMA) меняет биты от компилятора к компилятору — запрещено
# и движку, и всем, кто включает его заголовки.
target_compile_options(kinetica-physics PUBLIC -ffp-contract=off PRIVATE -Wall -Wextra -Wpedantic)

# g++ обнуляет и копирует записи в сотни байт командами rep stos и rep movs, а у них долгий разгон. Цикл векторными
# командами делает то же дешевле; clang пишет его сам.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|X86_64)$" AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(kinetica-physics PRIVATE
    -mmemset-strategy=vector_loop:-1:noalign -mmemcpy-strategy=vector_loop:-1:noalign)
endif()

# Эти файлы считают по четыре и по восемь чисел за команду (math/RealLanes.hpp, math/FloatLanes.hpp). На x86-64 им нужны
# команды AVX2; есть ли они у процессора, шаг спрашивает при запуске. На ARM хватает обычных, и ответ тот же.
set(wide_sources
  collision/narrowphase/WideHullAxes.cpp
  dynamics/sequential_impulse/WideContactSolver.cpp
  collision/contact_patch/FacetPatch.cpp
  dynamics/cone_solver/ConeCoast.cpp
  dynamics/cone_solver/ConeIslands.cpp
  dynamics/cone_solver/ConeKick.cpp
  dynamics/cone_solver/ConePiece.cpp
  dynamics/cone_solver/ConePushOut.cpp
  dynamics/cone_solver/ConeRounds.cpp
  dynamics/cone_solver/ConeSolver.cpp
  dynamics/cone_solver/ConeSystem.cpp
  dynamics/cone_solver/ContactNow.cpp
  dynamics/cone_solver/ContactSnapshot.cpp
  dynamics/cone_solver/DrivenSupports.cpp
  dynamics/cone_solver/IslandGraph.cpp
  dynamics/cone_solver/HoldSubstitution.cpp
  dynamics/cone_solver/JointArcs.cpp
  dynamics/cone_solver/JointPatch.cpp
  dynamics/cone_solver/JointedPieceEnergy.cpp
  dynamics/cone_solver/LandingPrediction.cpp
  dynamics/cone_solver/LinePatch.cpp
  dynamics/cone_solver/PathLanes.cpp
  dynamics/cone_solver/PieceContacts.cpp
  dynamics/cone_solver/PieceProblem.cpp
  dynamics/cone_solver/PieceProblemPoses.cpp
  dynamics/cone_solver/Pillars.cpp
  dynamics/cone_solver/ProximalRound.cpp
  dynamics/cone_solver/SingleBodySolver.cpp
  math/BodyMatrix.cpp)
set_source_files_properties(${wide_sources} PROPERTIES COMPILE_OPTIONS "-fno-math-errno")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|X86_64)$")
  set_source_files_properties(${wide_sources} PROPERTIES COMPILE_OPTIONS "-mavx2;-fno-math-errno")
  if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU") # стек там не выровнен на 32 байта
    set_property(SOURCE dynamics/sequential_impulse/WideContactSolver.cpp APPEND PROPERTY COMPILE_OPTIONS "-Wa,-muse-unaligned-vector-move")
  endif()
endif()
