#pragma once
#include <array>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

// Single-thread counter for private copies of the comparison program. No timing is reported.
namespace atomreuse {
using Key = std::array<int,4>;
enum class Cause { other, noPrevious, layout, geometry, fastA, fastB, fastBoth, keyMismatch, shape, angle, distance, arc };
constexpr std::array<const char*,12> names{"other","no_prior_positive","layout","geometry","fast_a","fast_b",
                                            "fast_both","key_mismatch","shape_or_local_placement","angle","translation","arc"};
struct Attempt {
    Key key;
    bool prior, changed, layout, fastA, fastB;
    Cause cause;
};
struct Event {
    Attempt attempt;
    int points, rows;
};
inline std::FILE *details=nullptr, *totals=nullptr;
inline int frame=-1, transferred=0, transferRows=0;
inline size_t visited=0;
inline bool inspectingPose=false;
inline Attempt active{};
inline std::vector<Event> positives;

inline void require(bool pass,const char* message) {
    if (!pass) throw std::runtime_error(message);
}
inline void open() {
    const char* prefix=std::getenv("KP_REUSE_OUT");
    const char* threads=std::getenv("KP_THREADS");
    require(prefix && *prefix && threads && std::string(threads)=="1","require KP_REUSE_OUT and KP_THREADS=1");
    details=std::fopen((std::string(prefix)+".events.csv").c_str(),"w");
    totals=std::fopen((std::string(prefix)+".totals.csv").c_str(),"w");
    require(details && totals,"could not create reuse CSV");
    std::fputs("frame,body_a,body_b,part_a,part_b,cause,prior_positive,geometry_or_layout,layout,fast_a,fast_b,raw_points,solver_rows\n",details);
    std::fputs("frame,fresh_positive,raw_fresh_points,fresh_prepared,fresh_solver_rows,recycled,recycled_rows,solver_patches,solver_rows",totals);
    for (auto name:names) std::fprintf(totals,",%s",name);
    std::fputc('\n',totals);
}
inline void begin() {
    require(details && totals && !inspectingPose,"invalid reuse frame start");
    ++frame;
    positives.clear();
    visited=0;
    transferred=transferRows=0;
}
inline void candidate(Key key,bool prior,bool changed,bool layout,bool fastA,bool fastB) {
    Cause cause=Cause::other;
    if (!prior) cause=Cause::noPrevious;
    else if (layout) cause=Cause::layout;
    else if (changed) cause=Cause::geometry;
    else if (fastA && fastB) cause=Cause::fastBoth;
    else if (fastA) cause=Cause::fastA;
    else if (fastB) cause=Cause::fastB;
    active={key,prior,changed,layout,fastA,fastB,cause};
}
inline void refusal(Cause reason) {
    require(active.cause==Cause::other,"overlapping positive-recycling refusal");
    active.cause=reason;
}
inline void poseFailure(Cause reason) {
    if (inspectingPose) refusal(reason); // The same geometric test also serves the negative cache.
}
inline void found(int points) {
    require(!inspectingPose && points>0 && (positives.empty() || positives.back().attempt.key<active.key),
            "invalid fresh candidate order");
    positives.push_back({active,points,-1});
}
inline void prepared(Key key,int raw,int rows,bool recycled) {
    require(rows>=0 && rows<=4,"invalid solver row count");
    if (recycled) {
        require(rows>0,"empty recycled slot");
        ++transferred;
        transferRows+=rows;
        return;
    }
    require(visited<positives.size() && positives[visited].attempt.key==key,"fresh candidate missing from search");
    Event& event=positives[visited++];
    require(event.points==raw && rows<=raw,"raw manifold differs in preparation");
    event.rows=rows;
}
inline void end(int solverPatches,int solverRows) {
    require(visited==positives.size() && !inspectingPose,"incomplete fresh candidate trace");
    int freshRows=0, accepted=0, points=0;
    std::array<int,names.size()> counts{};
    for (const auto& event:positives) {
        const auto& a=event.attempt;
        const auto index=size_t(a.cause);
        ++counts[index]; points+=event.points; freshRows+=event.rows; accepted+=event.rows>0;
        std::fprintf(details,"%d,%d,%d,%d,%d,%s,%d,%d,%d,%d,%d,%d,%d\n",frame,a.key[0],a.key[1],a.key[2],a.key[3],
                     names[index],a.prior,a.changed,a.layout,a.fastA,a.fastB,event.points,event.rows);
    }
    require(accepted+transferred==solverPatches && freshRows+transferRows==solverRows,"reuse ledger differs from solver");
    std::fprintf(totals,"%d,%zu,%d,%d,%d,%d,%d,%d,%d",frame,positives.size(),points,accepted,freshRows,transferred,
                 transferRows,solverPatches,solverRows);
    for (int n:counts) std::fprintf(totals,",%d",n);
    std::fputc('\n',totals);
}
inline void finish() {
    require(details && totals && !std::ferror(details) && !std::ferror(totals),"reuse CSV write error");
    require(std::fclose(details)==0 && std::fclose(totals)==0,"reuse CSV close error");
}
} // namespace atomreuse
