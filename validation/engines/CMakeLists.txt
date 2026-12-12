# Наш движок на общих сценах сравнения; Box3D и ReactPhysics3D собираются по рецепту в их файлах.
add_executable(compare-ours ours.cpp)
target_link_libraries(compare-ours PRIVATE kinetica-physics)
target_compile_options(compare-ours PRIVATE -Wall -Wextra -Wno-missing-field-initializers) # сцены — короткие списки полей
# Опыт Л2: решатель AVBD на тех же сценах и на наших площадках (docs/ROADMAP.md, research/papers.md).

# Кубы массового режима (M2) на тех же сценах: на видеокарте, а без неё (сборка без KP_GPU или KP_DEVICE=cpu) — на процессоре.
add_executable(compare-gpu gpu.cpp)
target_link_libraries(compare-gpu PRIVATE kinetica-gpu)
target_compile_options(compare-gpu PRIVATE -Wall -Wextra -Wno-missing-field-initializers)

add_executable(compare-pose-overlap pose_overlap.cpp)
target_link_libraries(compare-pose-overlap PRIVATE kinetica-physics)
target_compile_options(compare-pose-overlap PRIVATE -Wno-missing-field-initializers)
