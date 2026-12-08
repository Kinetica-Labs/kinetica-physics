#pragma once
// Нарисованный кадр окна OpenGL — в файл PPM: снимок экрана и кадры анимаций для документации. Общий у вьювера и окна
// массового режима (gpu-show), как GdiPresent.
#include <string>

bool saveScreenshot(const std::string& path, int width, int height);
