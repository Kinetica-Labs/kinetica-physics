#pragma once
// Кадр из заднего буфера OpenGL — в окно средствами Windows (GDI), мимо SwapBuffers. Нужно там, где готовый кадр
// OpenGL до рабочего стола не доходит: карта без монитора, рабочий стол смотрят через AnyDesk — окно стояло белым
// при исправной отрисовке (свободная машина, 2026-11-24). Ключ окна --present gdi. Вне Windows — false.
struct GLFWwindow;

bool presentThroughGdi(GLFWwindow* window, int width, int height);
