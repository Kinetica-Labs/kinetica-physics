#pragma once
// Панель у левого края окна: сцена, пуск и пауза, чем шагает мир, числа, итог проверки и список сцен.

#include "Viewer.hpp"

constexpr int kPanelWidth = 340; // точек окна

void drawPanel(Viewer& viewer, int width, int height); // width × height — размер окна
