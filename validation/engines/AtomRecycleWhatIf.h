#pragma once
#include "AtomRecycleCause.h"
#include "contact/Recycle.h"
#include <algorithm>
#include <limits>

namespace atomwhatif {
using atomreuse::Key;
using kp::Real;
using kp::Vector3;
struct Patch {
    int count=0;
    Vector3 normal{};
    std::array<Vector3,4> mid{};
    std::array<double,4> gap{};
    std::array<std::uint32_t,4> feature{};
};
struct Result {
    Key key;
    atomreuse::Cause fast, refused;
    bool fit;
    int raw,prepared;
    Patch recovered{},fresh{};
};
inline std::vector<Result> current;
inline std::FILE* output=nullptr;

inline void open() {
    const auto name=std::string(std::getenv("KP_REUSE_OUT"))+".whatif.csv";
    output=std::fopen(name.c_str(),"w");
    atomreuse::require(output,"cannot create counterfactual table");
    std::fputs("frame,body_a,body_b,part_a,part_b,actual_veto,counterfactual,actual_raw,actual_rows,recovered_rows,"
               "actual_min_gap_mm,recovered_min_gap_mm,abs_gap_delta_mm,normal_cos,midpoint_hausdorff_mm,features_common\n",output);
}
inline Patch patchOf(const kp::ContactManifold& m) {
    Patch out;
    out.count=m.count;
    atomreuse::require(m.count>0 && m.count<=4,"invalid hypothetical point count");
    out.normal=m.normal;
    for (int i=0;i<m.count;++i) {
        const auto& p=m.points[i];
        out.mid[i]=0.5*(p.onA+p.onB);
        out.gap[i]=p.separation;
        out.feature[i]=p.id;
    }
    return out;
}
inline void observe(const kp::boxstep::RecycledContacts& memory,size_t index,const Key& key,int actualPoints) {
    const auto saved=atomreuse::active.cause;
    if (saved!=atomreuse::Cause::fastA && saved!=atomreuse::Cause::fastB && saved!=atomreuse::Cause::fastBoth) return;
    kp::ContactPair privatePair{};
    atomreuse::active.cause=atomreuse::Cause::other;
    const bool fit=memory.recover(index,key,privatePair,nullptr);
    const auto why=atomreuse::active.cause;
    atomreuse::active.cause=saved;
    atomreuse::require(fit==(why==atomreuse::Cause::other),"incomplete counterfactual fit trace");
    current.push_back({key,saved,why,fit,actualPoints,actualPoints ? -1 : 0});
    if (fit) current.back().recovered=patchOf(privatePair.manifold);
}
inline void actual(const Key& key,const kp::ContactMemory& entry,Vector3 center) {
    const auto it=std::lower_bound(current.begin(),current.end(),key,[](const auto& r,const Key& k){return r.key<k;});
    if (it==current.end() || it->key!=key) return;
    atomreuse::require(it->raw>0 && it->prepared<0,"invalid actual comparison rows");
    auto& out=it->fresh;
    it->prepared=out.count=entry.count;
    out.normal=entry.anchors.normal;
    out.feature=entry.features;
    for (int i=0;i<out.count;++i) {
        out.mid[i]=center+entry.anchors.a[i];
        out.gap[i]=entry.anchors.gap[i];
    }
}
inline Real directed(const Patch& a,const Patch& b) {
    Real worst=0;
    for (int i=0;i<a.count;++i) {
        Real nearest=std::numeric_limits<Real>::infinity();
        for (int j=0;j<b.count;++j) nearest=std::min(nearest,(a.mid[i]-b.mid[j]).lengthSquare());
        worst=std::max(worst,nearest);
    }
    return worst;
}
inline int commonFeatures(const Patch& a,const Patch& b) {
    std::array<bool,4> matched{};
    int count=0;
    for (int i=0;i<a.count;++i) for (int j=0;j<b.count;++j) {
        if (!matched[j] && a.feature[i]==b.feature[j]) {matched[j]=true; ++count; break;}
    }
    return count;
}
inline void write(const Result& r) {
    atomreuse::require(r.prepared>=0,"missing actual counterfactual row count");
    const auto& a=r.fresh;
    const auto& b=r.recovered;
    const auto* outcome=r.fit ? "pass" : atomreuse::names[size_t(r.refused)];
    std::fprintf(output,"%d,%d,%d,%d,%d,%s,%s,%d,%d,%d,",atomreuse::frame,r.key[0],r.key[1],r.key[2],r.key[3],
                 atomreuse::names[size_t(r.fast)],outcome,r.raw,r.prepared,b.count);
    double ga=0,gb=0;
    if (a.count) {ga=*std::min_element(a.gap.begin(),a.gap.begin()+a.count); std::fprintf(output,"%.12g",1000*ga);}
    std::fputc(',',output);
    if (b.count) {gb=*std::min_element(b.gap.begin(),b.gap.begin()+b.count); std::fprintf(output,"%.12g",1000*gb);}
    if (!a.count || !b.count) { std::fputs(",,,,\n",output); return; }
    const auto hausdorff=kp::sqrt(std::max(directed(a,b),directed(b,a)));
    const auto cosine=a.normal.dot(b.normal)/kp::sqrt(a.normal.lengthSquare()*b.normal.lengthSquare());
    std::fprintf(output,",%.12g,%.12g,%.12g,%d\n",1000*kp::abs(ga-gb),cosine,1000*hausdorff,commonFeatures(a,b));
}
inline void end() {
    for (const auto& row:current) write(row);
    current.clear();
}
inline void finish() {
    atomreuse::require(output && !std::ferror(output) && std::fclose(output)==0,"counterfactual table close failure");
}
} // namespace atomwhatif
