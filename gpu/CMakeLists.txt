# Расчёт на видеокарте NVIDIA (ветка dev_cuda): cmake -B build -DKP_GPU=ON
# Ядра собирает тот же clang в PTX — CUDA SDK для сборки не нужен, драйвер грузится при запуске.
if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  message(FATAL_ERROR "KP_GPU: ядра собирает clang (-x cuda), а компилятор — ${CMAKE_CXX_COMPILER_ID}")
endif()
set(KP_GPU_ARCH sm_86 CACHE STRING "Архитектура карты для PTX (RTX 30xx — sm_86)")

file(GLOB_RECURSE shared_headers CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/include/*.h ${PROJECT_SOURCE_DIR}/src/dynamics/time_stepping/*.h
     ${CMAKE_CURRENT_SOURCE_DIR}/kernels/*.h ${CMAKE_CURRENT_SOURCE_DIR}/kernels/*.cu)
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

# Те же ядра для процессора (Real = float) отдельной библиотекой — массовый режим без видеокарты, ключ запуска KP_DEVICE=cpu
# (опытный путь, docs/reports/cpu-mass-mode-2026-12-06.md).
add_library(kinetica-kernels-host SHARED host/HostKernels.cpp)
target_compile_definitions(kinetica-kernels-host PRIVATE KP_REAL=float)
target_compile_options(kinetica-kernels-host PRIVATE -O3 -ffp-contract=off -fno-math-errno -Wno-unknown-attributes -Wno-unknown-pragmas -Wno-ignored-attributes)
target_include_directories(kinetica-kernels-host PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/src)
set_source_files_properties(host/HostKernels.cpp PROPERTIES OBJECT_DEPENDS "${shared_headers}")

add_library(kinetica-gpu STATIC host/HostDriver.cpp CudaDriver.cpp Device.cpp ShapeTable.cpp SphereSystem.cpp CubeSystem.cpp CubeJoints.cpp ${CMAKE_CURRENT_BINARY_DIR}/KernelsPtx.cpp
            ${CMAKE_CURRENT_BINARY_DIR}/KernelsFloatPtx.cpp)
target_include_directories(kinetica-gpu PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(kinetica-gpu PUBLIC kinetica-physics ${CMAKE_DL_LIBS})
add_dependencies(kinetica-gpu kinetica-kernels-host)

# Э0, Э1, G1–G3 плана research/gpu.md: цена запуска, арифметика, обмен; сдвиг тел, бруски досягаемости, GJK и точки контакта
# многогранников бит в бит с CPU.
add_executable(gpu-probe probe/GpuProbe.cpp probe/BoundsProbe.cpp probe/GjkProbe.cpp probe/FloatProbe.cpp probe/HullProbe.cpp)
target_include_directories(gpu-probe PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(gpu-probe PRIVATE kinetica-gpu kinetica-scenes)

# Массовый режим M1: миллион шаров на карте во float — мс на кадр, перекрытие, нечисла.
add_executable(gpu-spheres probe/SphereStudy.cpp)
target_link_libraries(gpu-spheres PRIVATE kinetica-gpu)

# Массовый режим M2: бруски на карте во float, весь кадр там же — мс на кадр, перекрытие, пары, нечисла.
add_executable(gpu-cubes probe/CubeStudy.cpp)
target_link_libraries(gpu-cubes PRIVATE kinetica-gpu)

# A1 плана docs/reports/gpu-avbd-plan-2026-11-25.md: решатель AVBD (kernels/BlockDescent.h) на CPU на сценах с точным ответом.
add_executable(gpu-block probe/BlockStudy.cpp)
target_link_libraries(gpu-block PRIVATE kinetica-gpu)

# Окно массового режима: дождь кубов на карте, рисование OpenGL 3.3 экземплярами (сетка куба одна, у экземпляра — поза). Нужно
# окно вьювера: cmake -B build -DKP_GPU=ON -DKP_VIEWER=ON (GLFW).
if(KP_VIEWER)
  find_package(glfw3 3.3 QUIET) # установленный в системе GLFW — его цель видна только в каталоге, где найдена; скачанный — везде
  find_package(OpenGL REQUIRED)
  add_executable(gpu-show probe/CubeShow.cpp ${PROJECT_SOURCE_DIR}/viewer/GdiPresent.cpp) # кадр через GDI — как у вьювера
  target_include_directories(gpu-show PRIVATE ${PROJECT_SOURCE_DIR}/viewer)
  target_link_libraries(gpu-show PRIVATE kinetica-gpu glfw OpenGL::GL)
  if(WIN32)
    target_link_libraries(gpu-show PRIVATE gdi32)
  endif()
endif()
