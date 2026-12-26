#pragma once
// Рендер на OpenGL. Движок отдаёт точки и отрезки отладочной геометрии; здесь им назначается цвет и
// они рисуются с точки зрения камеры. Закрашенные тела рисуются по формам тел мира. О физике рендер
// не знает ничего.

#include "Camera.hpp"
#include "Scenes.hpp"
#include "world/DebugGeometry.hpp"
#include "world/World.hpp"

// Рисует кадр в текущее окно OpenGL: в прямоугольник width × height пикселей, отступив left пикселей от
// левого края (там боковая панель). Тела закрашены клеткой: по ней видно вращение.
void render(const kp::DebugGeometry& geometry, const Camera& camera, int left, int width, int height,
            const kp::World& world, const Scene& scene, kp::VehicleInput drive);
void drawWaterSurface(const kp::World& world);
void drawGearMarks(const kp::World& world);
