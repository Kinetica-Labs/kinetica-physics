#pragma once
// Только для отдельной однопоточной сборки измерителя. Время в мс, один владелец каждого интервала.
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <vector>

namespace tail_probe {
enum Group { other, search, broad, part_bounds, distance_cache, carry, plane, gjk, sat, clip, manifold, prepare, normals, friction, motion, follow, warm, group_count };
enum Counter { body_pairs, part_pairs, fresh, transferred, witnesses, empty_pairs, rows, contacts, gjk_iterations, gjk_beyond, gjk_overlap, remote_witness, count_size };
inline constexpr const char* names[] = {"other","search","broad","part_bounds","distance_cache","carry","plane","gjk","sat","clip","manifold","prepare","normals","friction","motion","follow","warm"};
inline constexpr const char* countNames[] = {"body_pairs","part_pairs","fresh","transferred","witnesses","empty_pairs","rows","contacts","gjk_iterations","gjk_beyond","gjk_overlap","remote_witness"};
using Clock = std::chrono::steady_clock;
struct Frame {
    std::array<double, group_count> ms{};
    std::array<int, group_count> calls{};
    std::array<int, count_size> counts{};
};
inline Frame current;
inline std::vector<Frame> frames;
inline int zone = other;
inline Clock::time_point last;
inline bool active = false;
inline double emptyScopeNs = 0;
inline void switchTo(int next) {
    const auto now = Clock::now();
    current.ms[size_t(zone)] += std::chrono::duration<double, std::milli>(now - last).count();
    last = now, zone = next;
}
inline int enter(int next) {
    if (!active) return -1;
    const int previous = zone;
    switchTo(next);
    ++current.calls[size_t(next)];
    return previous;
}
inline void leave(int previous) { if (previous >= 0) switchTo(previous); }
struct Scope {
    explicit Scope(Group next) : previous(enter(next)) {}
    ~Scope() { leave(previous); }
    int previous;
};
inline void add(Counter which, int amount = 1) { if (active) current.counts[which] += amount; }
inline void begin() {
    if (frames.empty()) {
        frames.reserve(600);
        current = {}, zone = other, last = Clock::now(), active = true;
        const auto start = last;
        for (int i = 0; i < 4096; ++i) { Scope empty(other); }
        emptyScopeNs = std::chrono::duration<double, std::nano>(Clock::now() - start).count() / 4096;
    }
    current = {}, zone = other, last = Clock::now(), active = true;
}
inline void end() { switchTo(other); active = false; frames.push_back(current); }
inline void save() {
    const char* path = std::getenv("KP_TAIL_PROBE");
    if (!path) throw std::runtime_error("Missing KP_TAIL_PROBE");
    std::FILE* f = std::fopen(path,"w");
    if (!f) throw std::runtime_error("Cannot open tail probe output");
    std::fputs("frame", f);
    for (auto name : names) std::fprintf(f,",%s_ms",name);
    for (auto name : names) std::fprintf(f,",%s_calls",name);
    for (auto name : countNames) std::fprintf(f,",%s",name);
    std::fputs(",empty_scope_ns\n",f);
    for (size_t i = 0; i < frames.size(); ++i) {
        std::fprintf(f,"%zu",i);
        for (auto value : frames[i].ms) std::fprintf(f,",%.9f",value);
        for (auto value : frames[i].calls) std::fprintf(f,",%d",value);
        for (auto value : frames[i].counts) std::fprintf(f,",%d",value);
        std::fprintf(f,",%.3f\n",emptyScopeNs);
    }
    if (std::fclose(f)) throw std::runtime_error("Cannot save tail probe output");
}
} // namespace tail_probe
