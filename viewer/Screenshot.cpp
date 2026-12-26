#include "Screenshot.hpp"

#include <GLFW/glfw3.h>

#include <cstdio>
#include <vector>

bool saveScreenshot(const std::string& path, int width, int height) {
    std::vector<unsigned char> pixels(size_t(width) * size_t(height) * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
    std::FILE* file = std::fopen(path.c_str(), "wb");
    if (!file) return false;
    std::fprintf(file, "P6\n%d %d\n255\n", width, height);
    // OpenGL отдаёт строки снизу вверх, файл хранит сверху вниз.
    for (int row = height - 1; row >= 0; --row) std::fwrite(&pixels[size_t(row) * size_t(width) * 3], 1, size_t(width) * 3, file);
    std::fclose(file);
    return true;
}
