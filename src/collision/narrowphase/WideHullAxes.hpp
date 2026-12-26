#pragma once
// Разделяющая ось двух выпуклых многогранников, которую ищут по восемь значений float за команду: они отбирают
// оси, а окончательный ответ считается в Real. На x86 WideHullAxes.cpp собран с AVX2, поэтому здесь одни объявления.
//
// Кэш оси (b3SATCache у Box3D) живёт между кадрами у каждой пары: на какой грани или паре рёбер её разделяла
// прошлая проверка. Хранятся только номера, ни точки, ни зазор не переносятся; поиск нового кадра начинается
// с этой оси.

#include "SeparatingAxis.hpp"

namespace kp {
struct SeparatingAxisCache {
    using Kind = SeparatingAxis::Kind;
    Kind kind = Kind::FaceA;
    int featureA = -1, featureB = -1; // номера грани или ребра тел A и B; −1 — кэш пуст

    // Что помнит кэш и есть ли это у тел с таким числом граней или рёбер.
    bool holdsFaceOfA(int faceCount) const { return kind == Kind::FaceA && featureA >= 0 && featureA < faceCount; }
    bool holdsFaceOfB(int faceCount) const { return kind == Kind::FaceB && featureB >= 0 && featureB < faceCount; }
    bool holdsEdges(int countOfA, int countOfB) const {
        return kind == Kind::EdgePair && featureA >= 0 && featureA < countOfA && featureB >= 0 && featureB < countOfB;
    }
    void save(const SeparatingAxis& axis) {
        kind = axis.kind;
        featureA = axis.featureA;
        featureB = axis.featureB;
    }
};

// Оба многогранника заданы в осях A, величины по нормали — в метрах. faces и edges заменяют referenceFace и
// findEdgeAbove из Sat.hpp.
namespace wideaxes {
// Умещаются ли многогранники в массивы этого пути и лежит ли начало осей внутри каждого.
bool supported(const HullView& a, const HullView& b);
// Лучшая ось среди нормалей граней. Грань с зазором больше margin разделяет пару, и перебор кончается на ней.
// prior — кэш оси прошлого кадра: перебор граней начинается с него.
SeparatingAxis faces(const TransformedView& a, const TransformedView& b, Real margin, const SeparatingAxisCache& prior);
// Ось из пары рёбер с зазором больше floor; face — лучшая ось граней. Нет такой оси — возвращается face с
// зазором min(floor, margin). prior — пара рёбер прошлого кадра: перебор начинается с неё, и отсев оставляет
// только рёбра, способные её превзойти.
SeparatingAxis edges(const TransformedView& a, const TransformedView& b, SeparatingAxis face, Real floor, Real margin,
                     const SeparatingAxisCache& prior);
} // namespace wideaxes
} // namespace kp
