#include "ContactSystem.hpp"

#include "memory/StepMemory.hpp"

#include <algorithm>

namespace kp {

namespace {

// Изменение скоростей одного тела от единичного импульса столбца.
struct Response {
    size_t column;
    Vector3 velocity, spin;
};
using Responses = StepArray<Response>;

void addImpulse(Responses& responses, const Body& body, const ContactSystem::Line& source, size_t column, bool onB) {
    if (body.hasInfiniteMass()) return;
    const Real sign = onB ? Real(1) : Real(-1);
    responses.push_back({column, (sign * body.mass.inverseMass) * source.linear,
                         sign * body.inverseInertiaTimes(onB ? source.angularB : source.angularA)});
}

// Вклады двух тел идут в порядке номеров тел. При равном столбце сохраняется тот же порядок сложения.
void buildRow(const ContactSystem::Line& target, const StepArray<Responses>& bodies,
              StepArray<ContactSystem::Entry>& row) {
    const int first = std::min(target.a, target.b);
    const int second = std::max(target.a, target.b);
    const Responses& a = bodies[first];
    const Responses& b = bodies[second];
    size_t i = 0, j = 0;
    while (i < a.size() || j < b.size()) {
        const bool takeFirst = j == b.size() || (i < a.size() && a[i].column <= b[j].column);
        const Response& source = takeFirst ? a[i++] : b[j++];
        const bool onB = target.b == (takeFirst ? first : second);
        const Vector3& angular = onB ? target.angularB : target.angularA;
        const Real speed = target.linear.dot(source.velocity) + angular.dot(source.spin);
        const Real value = onB ? speed : -speed;
        if (!row.empty() && row.back().column == source.column)
            row.back().value += value;
        else
            row.push_back({source.column, value});
    }
}

} // namespace

// A = J M⁻¹ Jᵀ: строка получает отклик только от линий её двух тел. Списки по телам уже
// упорядочены по столбцу, поэтому их можно сливать сразу при заполнении окончательной строки.
ContactSystem::SparseMatrix ContactSystem::responseMatrix(Span<Body> bodies, const StepArray<Line>& lines) {
    StepArray<size_t> count(bodies.size(), 0);
    for (const Line& line : lines) {
        ++count[line.a];
        ++count[line.b];
    }
    SparseMatrix matrix(lines.size());
    for (size_t i = 0; i < lines.size(); ++i) {
        const size_t a = size_t(lines[i].a);
        const size_t b = size_t(lines[i].b);
        matrix[i].reserve((bodies[a].hasInfiniteMass() ? 0 : count[a]) + (bodies[b].hasInfiniteMass() ? 0 : count[b]));
    }
    // Строкам уже хватает места. После сборки можно вернуть все временные отклики тел.
    const StepMemory::Scope scratch;
    StepArray<Responses> responses(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i)
        if (!bodies[i].hasInfiniteMass()) responses[i].reserve(count[i]);
    for (size_t j = 0; j < lines.size(); ++j) {
        const Line& line = lines[j];
        addImpulse(responses[line.a], bodies[line.a], line, j, line.a == line.b);
        addImpulse(responses[line.b], bodies[line.b], line, j, true);
    }
    for (size_t i = 0; i < lines.size(); ++i) buildRow(lines[i], responses, matrix[i]);
    return matrix;
}

} // namespace kp
