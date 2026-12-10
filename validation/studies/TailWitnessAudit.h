#pragma once
#include <array>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <stdexcept>
#include <vector>

namespace witness_audit {
struct Frame {
    int queries=0, iterations=0, relativeIterations=0, bandIterations=0, relativeRejects=0, bandRejects=0;
    int witnesses=0, previousWitnesses=0, normals=0, active=0, witnessRows=0, activeWitness=0, outside=0, activeOutside=0;
};
struct Row { bool witness, outside, active; };
inline Frame current;
inline std::vector<Frame> frames;
inline std::vector<Row> rows;
inline std::set<std::array<int,4>> previous, now;
inline double band=0;
inline void begin(double distance) { current={}, band=distance; rows.clear(); now.clear(); }
inline void witness(const std::array<int,4>& key) {
    ++current.witnesses;
    current.previousWitnesses += previous.count(key) != 0;
    now.insert(key);
}
inline void end() {
    for (Row r : rows) {
        ++current.normals; current.active+=r.active; current.witnessRows+=r.witness;
        current.activeWitness+=r.witness && r.active; current.outside+=r.outside; current.activeOutside+=r.outside && r.active;
    }
    previous.swap(now); frames.push_back(current);
}
inline void save() {
    const char* path=std::getenv("KP_WITNESS_AUDIT");
    auto* f=path ? std::fopen(path,"w") : nullptr;
    if (!f) throw std::runtime_error("Cannot open witness audit");
    std::fputs("frame,gjk,iterations,relative_iterations,band_iterations,relative_rejects,band_rejects,witnesses,previous_witnesses,rows,active_rows,witness_rows,active_witness_rows,outside_band_rows,active_outside_band_rows\n",f);
    for (size_t i=0;i<frames.size();++i) {
        const auto& a=frames[i];
        std::fprintf(f,"%zu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",i,a.queries,a.iterations,a.relativeIterations,a.bandIterations,
                     a.relativeRejects,a.bandRejects,a.witnesses,a.previousWitnesses,a.normals,a.active,a.witnessRows,a.activeWitness,a.outside,a.activeOutside);
    }
    if (std::fclose(f)) throw std::runtime_error("Cannot save witness audit");
}
} // namespace witness_audit
