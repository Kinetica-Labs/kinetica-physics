#include "AndersonMixing.hpp"

namespace kp {
namespace {

// кругов: с пятью карточный домик у предела трения не сходился в 1,7 % подборов, с десятью — в 0,01 %
constexpr size_t kMemory = 10;
constexpr Real kDependent = Real(1e-8); // доля длины, при которой направление уже выражается через более новые

Real dot(const StepArray<Real>& a, const StepArray<Real>& b) {
    Real sum = 0;
    for (size_t i = 0; i < a.size(); ++i) sum += a[i] * b[i];
    return sum;
}

void subtract(StepArray<Real>& from, Real factor, const StepArray<Real>& what) {
    for (size_t i = 0; i < from.size(); ++i) from[i] -= factor * what[i];
}

} // namespace

// Изменения невязки ортогонализуются от новых к старым, и с изменениями G(z)
// делается то же самое. Тогда вычесть из невязки её проекции и поправить G(z) —
// одно действие, а систему уравнений для весов решать не нужно.
StepArray<Real> AndersonMixing::next(const StepArray<Real>& point, StepArray<Real> image) {
    StepArray<Real> residual(point.size());
    for (size_t i = 0; i < point.size(); ++i) residual[i] = m_weight[i] * (image[i] - point[i]);
    if (!m_last.image.empty()) {
        m_changes.push_back({residual, image});
        subtract(m_changes.back().residual, 1, m_last.residual);
        subtract(m_changes.back().image, 1, m_last.image);
        if (m_changes.size() > kMemory) m_changes.erase(m_changes.begin());
    }
    m_last = {residual, image};
    StepArray<Change> basis;
    for (size_t k = m_changes.size(); k-- > 0;) {
        Change change = m_changes[k];
        const Real length = sqrt(dot(change.residual, change.residual));
        for (const Change& newer : basis) {
            const Real along = dot(newer.residual, change.residual);
            subtract(change.residual, along, newer.residual);
            subtract(change.image, along, newer.image);
        }
        const Real left = sqrt(dot(change.residual, change.residual));
        if (left <= kDependent * length) continue;
        for (Real& x : change.residual) x /= left;
        for (Real& x : change.image) x /= left;
        const Real along = dot(change.residual, residual);
        subtract(residual, along, change.residual);
        subtract(image, along, change.image);
        basis.push_back(std::move(change));
    }
    return image;
}

} // namespace kp
