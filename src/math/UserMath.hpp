#pragma once
// Розетка для чужой математики. Программа один раз описывает свой тип, и дальше движок принимает и отдаёт его сам:
//
//   template<> struct kp::UserMath<glm::vec3> {
//       static Vector3 read(const glm::vec3& v) { return {v.x, v.y, v.z}; }
//       static glm::vec3 write(const Vector3& v) { return {float(v.x), float(v.y), float(v.z)}; }
//   };
//
//   body.position = glm::vec3(0, 3, 0);
//   glm::vec3 seen = body.position;
//
// Так же описываются пары к Quaternion и Transform. Нужна одна сторона — вторую функцию можно не писать.

#include <type_traits>
#include <utility>

namespace kp {

template<class Theirs> struct UserMath; // нет описания — нет и перевода

// Условия на шаблон: тип Theirs читается как Ours; тип Theirs пишется из Ours.
template<class Theirs, class Ours> using IfReadAs =
    std::enable_if_t<std::is_same_v<decltype(UserMath<Theirs>::read(std::declval<const Theirs&>())), Ours>>;
template<class Theirs, class Ours> using IfWrittenFrom =
    std::enable_if_t<std::is_same_v<decltype(UserMath<Theirs>::write(std::declval<const Ours&>())), Theirs>>;

} // namespace kp
