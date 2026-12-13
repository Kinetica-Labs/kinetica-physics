#pragma once
// Диагностика на неизменной позе. Ключи и нормаль относятся к исходным A,B.
// Для K хранится отдельное дерево тех же прокси, чтобы различать отсутствие кандидата и пустую площадку.
#include <collision/CandidateMemory.h>
#include <dynamics/time_stepping/SoftStep.h>
#include <collision/PairFinder.h>
#include <collision/broadphase/ReachBounds.h>
#include <collision/narrowphase/ContactPatch.h>
#include <collision/narrowphase/TransformedHull.h>
#include <algorithm>
#include <array>
#include <iomanip>
#include <optional>
#include <ostream>
#include <set>
#include <stdexcept>

namespace posewitness {
using Key = kp::PairFinder::Key;
using Contacts = std::set<Key>;
constexpr kp::Real bandMetres = 0.02;

inline kp::Body proxy(const kp::Body& owner, int part) {
    const auto piece = owner.part(part);
    const auto pose = piece.pose();
    kp::Body result;
    result.shape = piece.shape;
    result.position = pose.position;
    result.orientation = pose.orientation;
    result.mass.inverseMass = owner.mass.inverseMass;
    return result;
}

class Candidates {
public:
    void update(const std::vector<kp::Body>& bodies) {
        std::vector<kp::Body> proxies;
        m_first.clear();
        for (const auto& b : bodies) {
            m_first.push_back(int(proxies.size()));
            if (b.shape) for (int p=0; p<b.partCount(); ++p) proxies.push_back(proxy(b,p));
        }
        const kp::Real reach = bandMetres + kp::kContactDistance;
        const kp::StepArray<kp::Real> reaches(proxies.size(),reach);
        const auto bounds = [&](int i, kp::Real slack) {
            const auto& b=proxies[i];
            const auto support=[&](kp::Vector3 d) { return b.shape->support(d); };
            return kp::reachBoundsOf(b.position,b.orientation,b.shape->radius,support,0,{},0,reach,slack);
        };
        m_pairs = &m_tree.update(proxies,reaches,bounds);
    }
    bool contains(const Key& k) const {
        return std::binary_search(m_pairs->begin(),m_pairs->end(),std::make_pair(m_first.at(k[0])+k[2],m_first.at(k[1])+k[3]));
    }
private:
    kp::CandidateMemory m_tree;
    std::vector<int> m_first;
    const std::vector<kp::CandidateMemory::Pair>* m_pairs = nullptr;
};

inline void vector(std::ostream& out,kp::Vector3 v) { out << '[' << v.x << ',' << v.y << ',' << v.z << ']'; }

inline void faceAxes(std::ostream& out,const kp::Body& a,const kp::Body& b) {
    const auto* ha=a.shape->hull();
    const auto* hb=b.shape->hull();
    if (!ha || !hb) { out << "null"; return; }
    const kp::TransformedHull ta(*ha), tb(*hb,a.pose().relative(b.pose()));
    const auto tie=kp::sat::axisRoundoff(ta.view,tb.view);
    const auto fa=kp::sat::faceAxis(ta.view,tb.view,tie), fb=kp::sat::faceAxis(tb.view,ta.view,tie);
    out << "{\"face_a\":" << fa.face << ",\"gap_a_m\":" << fa.gap
        << ",\"face_b\":" << fb.face << ",\"gap_b_m\":" << fb.gap << '}';
}

// На сплошной плоской грани ID угла — ID вершины инцидентного тела. Номер опорной грани в ID не закодирован.
// Проверяем и направление нормали, и положение каждой опорной точки; при совпадающих гранях пишем все номера.
inline std::vector<int> supportingFaces(const kp::Body& owner,const kp::ContactManifold& patch,bool onB) {
    std::vector<int> found;
    const auto* hull=owner.shape->hull();
    if (!hull) return found;
    const auto pose=owner.pose();
    const auto normal=onB ? -patch.normal : patch.normal;
    for (size_t i=0; i<hull->faces().size(); ++i) {
        const auto& f=hull->faces()[i];
        if ((pose.direction(f.normal)-normal).lengthSquare()>1e-18) continue;
        const bool onFace=std::all_of(begin(patch.points),end(patch.points),[&](const auto& p) {
            const auto x=pose.localPoint(onB ? p.onB : p.onA);
            return kp::abs(f.normal.dot(x)-f.offset)<=1e-9; // м
        });
        if (onFace) found.push_back(int(i));
    }
    return found;
}

inline bool closestFallback(const kp::Body& a,const kp::Body& b,const kp::ClosestPoints& closest) {
    const auto* ha=a.shape->hull();
    const auto* hb=b.shape->hull();
    if (closest.coresOverlap || (ha && hb)) return false;
    if (!ha && !hb) return true; // в SceneSpec округлённая часть — шар
    if (ha) return !kp::ContactPatch::between(*ha,a.pose(),*b.shape,b.pose(),closest,
                                               bandMetres+kp::kContactDistance,kp::kContactDistance).count;
    auto reversed=closest;
    std::swap(reversed.onA,reversed.onB);
    reversed.normal=-reversed.normal;
    return !kp::ContactPatch::between(*hb,b.pose(),*a.shape,a.pose(),reversed,
                                      bandMetres+kp::kContactDistance,kp::kContactDistance).count;
}

inline void provenance(std::ostream& out,const kp::Body& a,const kp::Body& b,const kp::ContactManifold& p,
                       const kp::ClosestPoints& closest) {
    const auto id=p.points[0].id;
    if (id==kp::kSeparatedWitness) { out << "\"kind\":\"separated_witness\""; return; }
    if (a.shape->hull() && b.shape->hull() && !p.faceOnB && p.count==1 && (id&0xc0000000u)==0xc0000000u) {
        out << "\"kind\":\"edge_pair\",\"edge_a\":" << ((id>>12)&0xfffu) << ",\"edge_b\":" << (id&0xfffu);
        return;
    }
    if (closestFallback(a,b,closest)) { out << "\"kind\":\"closest_points\""; return; }
    // У mixed-пары с центром шара за плоскостью нормаль восстанавливается из лучшей грани оболочки.
    const bool onB=!a.shape->hull() || (b.shape->hull() && p.faceOnB);
    const auto faces=supportingFaces(onB?b:a,p,onB);
    out << "\"kind\":\"face\",\"owner\":\"" << (onB?'B':'A') << "\",\"faces\":[";
    const char* separator="";
    for (const int face:faces) { out << separator << face; separator=","; }
    out << ']';
}

inline void kineticaPoints(std::ostream& out,const kp::ContactManifold& p) {
    for (int i=0;i<p.count;++i) {
        const auto& point=p.points[i];
        out << (i?",":"") << "{\"feature\":" << point.id << ",\"gap_m\":" << point.separation << ",\"world_a_m\":";
        vector(out,point.onA);
        out << ",\"world_b_m\":";
        vector(out,point.onB);
        out << '}';
    }
}

inline void kinetica(std::ostream& out,const kp::Body& a,const kp::Body& b,bool candidate,int collected) {
    const kp::StepMemory scratch;
    kp::FarBound far;
    const auto fresh=kp::examineIncidentPair(a,b,bandMetres,kp::SoftStep{}.edgeSlop,&far,bandMetres);
    const auto closest=kp::closestPoints(*a.shape,a.pose(),*b.shape,b.pose());
    const int count=fresh ? fresh->manifold.count : 0;
    out << "{\"candidate\":" << candidate << ",\"collected\":" << (collected>0) << ",\"collected_points\":" << collected << ",\"fresh_points\":" << count
        << ",\"band_m\":" << bandMetres << ",\"margin_m\":" << bandMetres+kp::kContactDistance
        << ",\"shape_a\":\"" << (a.shape->hull()?"hull":"sphere") << "\",\"shape_b\":\"" << (b.shape->hull()?"hull":"sphere")
        << "\",\"sphere_gap_m\":" << kp::sphereGap(a,b) << ",\"cores_overlap\":" << closest.coresOverlap << ",\"gjk_gap_m\":";
    if (closest.coresOverlap) out << "null"; else out << closest.distance;
    out << ",\"far_lower_m\":";
    if (far.distance>0) out << far.distance; else out << "null";
    out << ",\"face_axes\":";
    faceAxes(out,a,b);
    if (count) {
        out << ",\"world_normal\":";
        vector(out,fresh->manifold.normal);
        out << ',';
        provenance(out,a,b,fresh->manifold,closest);
    }
    out << ",\"points\":[";
    if (count) kineticaPoints(out,fresh->manifold);
    out << "]}";
}

struct Masks {
    std::array<int,8> count{};
    std::array<Key,8> first{};

    Masks(const Contacts& original,const Contacts& matched,const Contacts& native) {
        const std::array<const Contacts*,3> source{&original,&matched,&native};
        std::array<Contacts::const_iterator,3> cursor{original.begin(),matched.begin(),native.begin()};
        while (true) {
            std::optional<Key> key;
            for (int i=0;i<3;++i) if (cursor[i]!=source[i]->end() && (!key || *cursor[i]<*key)) key=*cursor[i];
            if (!key) break;
            int mask=0;
            for (int i=0;i<3;++i) if (cursor[i]!=source[i]->end() && *cursor[i]==*key) {
                mask|=(1<<i);
                ++cursor[i];
            }
            if (count[mask]++==0) first[mask]=*key;
        }
    }
};
} // namespace posewitness
