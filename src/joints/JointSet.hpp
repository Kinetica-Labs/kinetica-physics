#pragma once
// Набор сочленений мира. Владеет сочленениями разных видов и копируется вместе с ними: мир
// копируют целиком (снимок перед опытом, пробный шаг), и копия не должна делить сочленения с
// оригиналом.

#include "joints/Joint.hpp"

#include <memory>
#include <vector>

namespace kp {

class JointSet {
public:
    JointSet() = default;
    JointSet(const JointSet& other);
    JointSet(JointSet&&) = default;
    JointSet& operator=(JointSet other) {
        m_joints.swap(other.m_joints);
        return *this;
    }

    // Добавляет сочленение и возвращает его же: ссылка живёт, пока жив набор.
    template<class Kind> Kind& add(Kind joint) {
        m_joints.push_back(std::make_unique<Kind>(std::move(joint)));
        return static_cast<Kind&>(*m_joints.back());
    }

    size_t size() const { return m_joints.size(); }
    bool empty() const { return m_joints.empty(); }
    Joint& operator[](size_t index) { return *m_joints[index]; }
    const Joint& operator[](size_t index) const { return *m_joints[index]; }

    // Обход: for (const Joint& joint : set).
    class Iterator {
    public:
        explicit Iterator(const std::unique_ptr<Joint>* at) : m_at(at) {}
        const Joint& operator*() const { return **m_at; }
        Iterator& operator++() {
            ++m_at;
            return *this;
        }
        bool operator!=(const Iterator& other) const { return m_at != other.m_at; }

    private:
        const std::unique_ptr<Joint>* m_at;
    };
    Iterator begin() const { return Iterator(m_joints.data()); }
    Iterator end() const { return Iterator(m_joints.data() + m_joints.size()); }

    // Наибольшее нарушение связей: расхождение точек, перекос осей, проход за предел хода.
    Real largestError(const std::vector<Body>& bodies) const;

private:
    std::vector<std::unique_ptr<Joint>> m_joints;
};

} // namespace kp
