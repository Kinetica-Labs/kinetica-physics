# Сцены: одни и те же для окна и для проверок.
add_library(kinetica-scenes STATIC StandardScenes.cpp ExactScenes.cpp HardScenes.cpp)
target_include_directories(kinetica-scenes PUBLIC ${PROJECT_SOURCE_DIR}) # подключаются как "scenes/Имя.hpp"
target_link_libraries(kinetica-scenes PUBLIC kinetica-physics)
target_compile_options(kinetica-scenes PRIVATE -Wall -Wextra)
