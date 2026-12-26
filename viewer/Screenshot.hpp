#pragma once
// Нарисованный кадр окна OpenGL — в файл PPM: снимок экрана и кадры анимаций.
#include <string>

bool saveScreenshot(const std::string& path, int width, int height);
