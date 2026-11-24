#include "GdiPresent.h"

#ifdef _WIN32
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

#include <vector>

#ifndef GL_BGRA
#define GL_BGRA 0x80E1
#endif

bool presentThroughGdi(GLFWwindow* window, int width, int height) {
    static std::vector<unsigned char> pixels; // кадр за кадром одного размера: память не освобождается
    pixels.resize(size_t(width) * size_t(height) * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels.data());
    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER), info.bmiHeader.biWidth = width, info.bmiHeader.biHeight = height; // строки снизу вверх, как у OpenGL
    info.bmiHeader.biPlanes = 1, info.bmiHeader.biBitCount = 32, info.bmiHeader.biCompression = BI_RGB;
    const HWND handle = glfwGetWin32Window(window);
    const HDC dc = GetDC(handle);
    SetDIBitsToDevice(dc, 0, 0, DWORD(width), DWORD(height), 0, 0, 0, UINT(height), pixels.data(), &info, DIB_RGB_COLORS);
    ReleaseDC(handle, dc);
    return true;
}
#else
bool presentThroughGdi(GLFWwindow*, int, int) { return false; }
#endif
