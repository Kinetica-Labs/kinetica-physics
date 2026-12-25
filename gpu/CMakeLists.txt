# Массовый режим (CubeSystem, SphereSystem): ядра gpu/kernels исполняет видеокарта NVIDIA или процессор.
#   cmake -B build              — процессор: ядра собраны библиотекой kinetica-kernels-host любым компилятором;
#   cmake -B build -DKP_GPU=ON  — ещё и карта: те же ядра clang собирает в PTX (CUDA SDK не нужен, драйвер грузится при
#                                 запуске); процессор — ключом запуска KP_DEVICE=cpu.
file(GLOB_RECURSE shared_headers CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/include/*.h ${PROJECT_SOURCE_DIR}/src/dynamics/realtime/SolverBody.h
     ${CMAKE_CURRENT_SOURCE_DIR}/kernels/*.h ${CMAKE_CURRENT_SOURCE_DIR}/kernels/*.cu)

if(KP_GPU)
  if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "KP_GPU: ядра собирает clang (-x cuda), а компилятор — ${CMAKE_CXX_COMPILER_ID}")
  endif()
  set(KP_GPU_ARCH sm_86 CACHE STRING "Архитектура карты для PTX (RTX 30xx — sm_86)")
  # Два модуля ядер из одного исходника: Kernels — в double, как движок (ответ бит в бит); KernelsFloat — Real = float
  # (на RTX 30xx float в 64 раза быстрее double; ответ сверяется с CPU по ошибке, а не побитово).
  function(kp_ptx name define)
    set(ptx ${CMAKE_CURRENT_BINARY_DIR}/${name}.ptx)
    add_custom_command(OUTPUT ${ptx}
      COMMAND ${CMAKE_CXX_COMPILER} -x cuda --cuda-device-only --cuda-gpu-arch=${KP_GPU_ARCH} -nocudainc -nocudalib
              -std=c++17 -O3 -ffp-contract=off -fno-math-errno ${define}
              -I${PROJECT_SOURCE_DIR}/include -I${PROJECT_SOURCE_DIR}/src -S -o ${ptx} ${CMAKE_CURRENT_SOURCE_DIR}/kernels/Kernels.cu
      DEPENDS kernels/Kernels.cu ${shared_headers}
      COMMENT "PTX: ${name}")
    add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${name}Ptx.cpp
      COMMAND ${CMAKE_COMMAND} -DIN=${ptx} -DOUT=${CMAKE_CURRENT_BINARY_DIR}/${name}Ptx.cpp -DNAME=k${name}Ptx -P ${CMAKE_CURRENT_SOURCE_DIR}/embed.cmake
      DEPENDS ${ptx} embed.cmake)
  endfunction()
  kp_ptx(Kernels "")
  kp_ptx(KernelsFloat -DKP_REAL=float)
  set(card_modules ${CMAKE_CURRENT_BINARY_DIR}/KernelsPtx.cpp ${CMAKE_CURRENT_BINARY_DIR}/KernelsFloatPtx.cpp)
else()
  set(card_modules host/NoCard.cpp)
endif()

# Те же ядра для процессора (во float): хэш мягкого режима — как у карты бит в бит (docs/reports/cpu-mass-mode-2026-12-06.md).
add_library(kinetica-kernels-host STATIC host/HostKernels.cpp)
target_compile_features(kinetica-kernels-host PRIVATE cxx_std_17)
target_compile_options(kinetica-kernels-host PRIVATE -O3 -ffp-contract=off -fno-math-errno -Wno-attributes -Wno-unknown-pragmas)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  # Без этих пределов g++ не встраивает ядро в цикл нитей и проходы острова в его шаг: кадр дождя 303 → 209 мс на одном потоке.
  target_compile_options(kinetica-kernels-host PRIVATE --param=inline-unit-growth=2000 --param=max-inline-insns-auto=400)
endif()
target_include_directories(kinetica-kernels-host PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/src)
# Решатель малых островов считает восемь пар разом (host/WidePairs.h): с командами AVX2 — одним регистром, без них — двумя
# половинами; ответ тот же бит в бит. Программа с этим ключом идёт только на процессорах с AVX2 (с 2013 года); на x86-64 он
# включён по умолчанию: Box3D считает так же по 8 (B3_SIMD_WIDTH), без AVX2 кадр дольше в 1,4 раза (журнал попыток, 2026-12-10).
# Кроме g++ под MinGW: он не выравнивает стек на 32 байта, и ядра с AVX2 падают (mass-mode-* — SegFault на стенде).
if(KP_HOST_AVX2)
  target_compile_options(kinetica-kernels-host PRIVATE -mavx2)
endif()
set_source_files_properties(host/HostKernels.cpp PROPERTIES OBJECT_DEPENDS "${shared_headers}")

add_library(kinetica-gpu STATIC host/HostDriver.cpp CudaDriver.cpp Device.cpp ShapeTable.cpp SphereSystem.cpp CubeSystem.cpp CubeSystemBroadPhase.cpp
            CubeSystemManifolds.cpp CubeSystemColors.cpp CubeSystemIslands.cpp CubeSystemSolver.cpp CubeSystemReport.cpp CubeJoints.cpp CubeBodies.cpp CubeSleep.cpp CubeWide.cpp ${card_modules})
target_include_directories(kinetica-gpu PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(kinetica-gpu PUBLIC kinetica-physics kinetica-kernels-host ${CMAKE_DL_LIBS})

# Э0, Э1, G1–G3 плана research/gpu.md: цена запуска, арифметика, обмен; сдвиг тел, бруски досягаемости, GJK и точки контакта
# многогранников на карте бит в бит с CPU — ядра в double есть только у карты.
if(KP_GPU)
  add_executable(gpu-probe probe/GpuProbe.cpp probe/BoundsProbe.cpp probe/GjkProbe.cpp probe/FloatProbe.cpp probe/HullProbe.cpp)
  target_include_directories(gpu-probe PRIVATE ${PROJECT_SOURCE_DIR}/src)
  target_link_libraries(gpu-probe PRIVATE kinetica-gpu kinetica-scenes)
endif()

# Массовый режим M1: миллион шаров на карте во float — мс на кадр, перекрытие, нечисла.
add_executable(gpu-spheres probe/SphereStudy.cpp)
target_link_libraries(gpu-spheres PRIVATE kinetica-gpu)

# Массовый режим M2: бруски на карте во float, весь кадр там же — мс на кадр, перекрытие, пары, нечисла.
add_executable(gpu-cubes probe/CubeStudy.cpp)
target_link_libraries(gpu-cubes PRIVATE kinetica-gpu)

# Фильтр столкновений тел в массовом режиме: те же случаи, что у процессорного шага; с картой — на ней, без неё — на процессоре.
add_executable(gpu-filter probe/FilterCheck.cpp)
target_link_libraries(gpu-filter PRIVATE kinetica-gpu)
add_test(NAME mass-mode-filter COMMAND gpu-filter)
# Сочленения роботов в массовом режиме против точных ответов: привод, пределы хода, ползун, рамки в осях тел.
add_executable(gpu-joints probe/JointCheck.cpp)
target_link_libraries(gpu-joints PRIVATE kinetica-gpu)
add_test(NAME mass-mode-joints COMMAND gpu-joints)
# Правки тел между шагами против точных ответов: внешние силы, импульсы, запись позы и скорости, ведомые тела.
add_executable(gpu-bodies probe/BodyCheck.cpp)
target_link_libraries(gpu-bodies PRIVATE kinetica-gpu)
add_test(NAME mass-mode-bodies COMMAND gpu-bodies)
# Сон островов против точных ответов: засыпание, пробуждение касанием, импульсом, силой, переносом, ведомым телом.
add_executable(gpu-sleep probe/SleepCheck.cpp)
target_link_libraries(gpu-sleep PRIVATE kinetica-gpu)
add_test(NAME mass-mode-sleep COMMAND gpu-sleep)
# Шары и капсулы (ядро плюс радиус) против точных ответов: посадка на пол, на куб, на шар, капсула на капсуле, качение.
add_executable(gpu-round probe/RoundCheck.cpp)
target_link_libraries(gpu-round PRIVATE kinetica-gpu)
add_test(NAME mass-mode-round COMMAND gpu-round)
# Трение под тяжёлым грузом: тянут кубик под тонной и саму тонну; допуск 5 мм. Массовый режим его пока не проходит (gpu-tug G).
add_executable(gpu-tug probe/TugStudy.cpp)
target_link_libraries(gpu-tug PRIVATE kinetica-gpu kinetica-scenes)
add_test(NAME friction-under-load COMMAND gpu-tug EKMG)
# Хаос и покой в двух движках: тело штатной сцены протаскивают сквозь неё в World и в массовом режиме, ждут покоя, сравнивают.
add_executable(gpu-pull probe/PullStudy.cpp)
target_link_libraries(gpu-pull PRIVATE kinetica-gpu kinetica-scenes)
# Процессор и карта — один ответ: штатные сцены массовым режимом в ногу на обоих, первый кадр с расхождением хоть в бит. Тест — только
# со сборкой карты: без неё обе системы считает процессор.
add_executable(gpu-same probe/SameCheck.cpp)
target_link_libraries(gpu-same PRIVATE kinetica-gpu kinetica-scenes)
if(KP_GPU)
  add_test(NAME mass-mode-same COMMAND gpu-same)
endif()

# A1 плана docs/reports/gpu-avbd-plan-2026-11-25.md: решатель AVBD (kernels/BlockDescent.h) на CPU на сценах с точным ответом.
add_executable(gpu-block probe/BlockStudy.cpp)
target_link_libraries(gpu-block PRIVATE kinetica-gpu)

# Окно массового режима: дождь кубов на карте, рисование OpenGL 3.3 экземплярами (сетка куба одна, у экземпляра — поза). Нужно
# окно вьювера: cmake -B build -DKP_VIEWER=ON (GLFW); с -DKP_GPU=ON считает карта.
if(KP_VIEWER)
  find_package(glfw3 3.3 QUIET) # установленный в системе GLFW — его цель видна только в каталоге, где найдена; скачанный — везде
  find_package(OpenGL REQUIRED)
  add_executable(gpu-show probe/CubeShow.cpp ${PROJECT_SOURCE_DIR}/viewer/GdiPresent.cpp ${PROJECT_SOURCE_DIR}/viewer/Screenshot.cpp) # кадр через GDI и запись кадров — как у вьювера
  target_include_directories(gpu-show PRIVATE ${PROJECT_SOURCE_DIR}/viewer)
  target_link_libraries(gpu-show PRIVATE kinetica-gpu kinetica-scenes glfw OpenGL::GL)
  if(WIN32)
    target_link_libraries(gpu-show PRIVATE gdi32)
  endif()
endif()

# Хэш состояния сцены «сложные тела 2 000» на процессоре против эталона карты: ядра считают одно и то же на любой машине.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_FOUND)
  add_test(NAME mass-mode-hash COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/validation/gpu_gate.py --quick $<TARGET_FILE:gpu-cubes>)
  set_tests_properties(mass-mode-hash PROPERTIES ENVIRONMENT "PYTHONIOENCODING=utf-8")
endif()
