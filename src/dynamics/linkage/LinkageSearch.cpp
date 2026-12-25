#include "LinkageSearch.h"

#include "dynamics/islands/DisjointSets.h"

namespace kp {

StepArray<StepArray<int>> findLinkages(const StepArray<PointLockRow>& rows, const JointSet& joints,
                                       const StepArray<BodySolverData>& data) {
    DisjointSets chains(data.size());
    for (const PointLockRow& row : rows)
        if (row.isDynamicA && row.isDynamicB) chains.unite(row.a, row.b);

    StepArray<char> isExcluded(data.size(), 0); // цепочку с этим корнем решать точно нельзя
    const auto exclude = [&](int body) {
        if (data[body].isDynamic) isExcluded[chains.find(body)] = 1;
    };
    for (size_t body = 0; body < data.size(); ++body)
        if (data[body].isTouching) exclude(int(body));
    for (const Joint& joint : joints) {
        if (joint.pointLock() || !joint.holds()) continue;
        exclude(joint.a);
        exclude(joint.b);
    }

    StepArray<int> linkageOfRoot(data.size(), -1);
    StepArray<StepArray<int>> linkages;
    for (size_t i = 0; i < rows.size(); ++i) {
        const int base = chains.find(rows[i].isDynamicA ? rows[i].a : rows[i].b);
        if (isExcluded[base]) continue;
        if (linkageOfRoot[base] < 0) {
            linkageOfRoot[base] = int(linkages.size());
            linkages.emplace_back();
        }
        linkages[linkageOfRoot[base]].push_back(int(i));
    }
    return linkages;
}

} // namespace kp
