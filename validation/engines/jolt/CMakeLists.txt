# Jolt на общих сценах (../jolt.cpp) — отдельный проект, в сборку движка не входит. Исходники Jolt — research/refs/jolt
# (или JOLT_ROOT); программа — потребитель цели Jolt, поэтому определения, набор команд и ABI у неё общие с библиотекой.
#   cmake -S validation/engines/jolt -B build/jolt -DCMAKE_BUILD_TYPE=Distribution && cmake --build build/jolt -j
cmake_minimum_required(VERSION 3.20)
project(compare_jolt CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS_DISTRIBUTION "-O3 -DNDEBUG")
set(JOLT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../research/refs/jolt" CACHE PATH "исходники Jolt")
foreach(option ENABLE_INSTALL JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_CPU_COMPUTE ENABLE_ALL_WARNINGS)
    set(${option} OFF CACHE BOOL "" FORCE)
endforeach()
add_subdirectory("${JOLT_ROOT}/Build" jolt)
add_executable(compare-jolt ../jolt.cpp)
target_link_libraries(compare-jolt PRIVATE Jolt)
target_compile_options(compare-jolt PRIVATE -fno-rtti) # Jolt собран без RTTI: наследнику GroupFilter не на что сослаться
add_executable(bucket-jolt ../bucket_jolt.cpp) # вёдра под рукой: опыт study-bucket-throw
target_link_libraries(bucket-jolt PRIVATE Jolt)
target_compile_options(bucket-jolt PRIVATE -fno-rtti)
