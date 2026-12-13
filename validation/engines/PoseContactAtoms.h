#pragma once
// Отдельный опыт на записанных позах. Этот файл подключается после Replay в pose_contacts.cpp.
// Широкая фаза строит два новых дерева из одних брусков; сохранённый b3SATCache и перенос якорей
// измерены отдельными сериями. Для fresh, fresh_tree: c [нс] = Σ ns / Σ calls;
// у hull_incident_patch знаменатель — вызовы, у GJK points_or_iterations — итерации, у query — посещённые листья.
// В строках wall поле check = сумма вложенных непересекающихся длительностей / интервал всего блока.
// Отношение времени блоков не включает позы, предварительную классификацию, контроль или решение контактов мира.
#include <collision/narrowphase/HullVsHullAlgorithm.h>
#include <atomic>
#include <chrono>
#include <cstdlib>

namespace poseatoms {
using Clock=std::chrono::steady_clock;
using Pair=std::pair<int,int>;
using Numeric=kp::Real;
constexpr Numeric reach=posewitness::bandMetres;
constexpr Numeric margin=reach+kp::kContactDistance;

struct Reading {
    const char* suite;
    const char* engine;
    const char* atom;
    size_t calls;
    double ns;
    size_t accepted=0, points=0;
    double check=0;
};

struct Meter {
    std::vector<Reading> rows;
    Meter() { rows.reserve(40); }
    template<class F> Reading& batch(const char* suite,const char* engine,const char* atom,size_t calls,F&& f) {
        const auto t=Clock::now();
        std::atomic_signal_fence(std::memory_order_seq_cst);
        f();
        std::atomic_signal_fence(std::memory_order_seq_cst);
        const auto dt=std::chrono::duration<double,std::nano>(Clock::now()-t).count();
        rows.push_back({suite,engine,atom,calls,dt});
        return rows.back();
    }
    template<class F> void block(const char* engine,const char* name,size_t calls,F&& f) {
        const size_t start=rows.size();
        const auto t=Clock::now(); f();
        const double ns=std::chrono::duration<double,std::nano>(Clock::now()-t).count();
        double exclusive=0; for (size_t i=start;i<rows.size();++i) exclusive+=rows[i].ns;
        rows.push_back({"wall",engine,name,calls,ns,0,0,ns>0?exclusive/ns:0});
    }
    void write(std::ostream& s,int frame) const {
        for (const auto& r:rows) s << frame << ',' << r.suite << ',' << r.engine << ',' << r.atom << ',' << r.calls
                                   << ',' << r.accepted << ',' << r.points << ',' << r.ns << ',' << r.check << '\n';
    }
};

struct Mark {
    int count=0;
    uint32_t feature=0;
    Numeric gap=0;
    bool operator==(const Mark& other) const { return count==other.count && feature==other.feature && gap==other.gap; }
};

inline Mark mark(const kp::ContactManifold& m) {
    if (!m.count) return {};
    return {m.count,m.points[0].id,m.points[0].separation};
}

inline void tally(Reading& r,const std::vector<int>& ids,const std::vector<Mark>& marks) {
    for (int i:ids) {
        const auto& m=marks[i];
        r.accepted+=m.count!=0; r.points+=m.count;
        r.check+=m.gap+double(m.feature);
    }
}

inline b3Vec3 small(kp::Vector3 v) { return {float(v.x),float(v.y),float(v.z)}; }
inline kp::Vector3 big(b3Vec3 v) { return {v.x,v.y,v.z}; }

struct Geometry {
    const std::vector<ReferenceShape>& shapes;
    const Numeric edgeSlop=kp::SoftStep{}.edgeSlop;
    std::vector<kp::Body> bodies,proxies;
    std::vector<b3WorldTransform> transforms,centres;
    std::vector<kp::Bounds> bounds;
    std::vector<b3AABB> boxes;

    explicit Geometry(const ReferenceGeometry& r):shapes(r.shapes) {}
    void place(const Replay& replay) {
        bodies=replay.original.local; transforms.clear(); centres.clear(); proxies.clear(); bounds.clear(); boxes.clear();
        for (size_t i=0;i<bodies.size();++i) {
            auto& b=bodies[i];
            transforms.push_back(referencePose(replay.poses[i]));
            b.position=replay.poses[i].point(b.position);
            b.orientation=replay.poses[i].orientation*b.orientation;
            centres.push_back(referencePose(kp::frameOf(b)));
        }
        for (const auto& s:shapes) {
            const auto& k=proxies.emplace_back(posewitness::proxy(bodies[s.body],s.part));
            const auto support=[&](kp::Vector3 d){return k.shape->support(d);};
            const auto own=kp::reachBoundsOf(k.position,k.orientation,k.shape->radius,support,0,{},0,margin,0);
            const auto both=kp::enclosing(own,searchBounds(s,transforms[s.body]));
            b3AABB b{};
            b.lowerBound.x=both.lower.x; b.lowerBound.y=both.lower.y; b.lowerBound.z=both.lower.z;
            b.upperBound.x=both.upper.x; b.upperBound.y=both.upper.y; b.upperBound.z=both.upper.z;
            boxes.push_back(b); // Оба дерева получают ровно числа, представимые в b3AABB.
            bounds.push_back({{b.lowerBound.x,b.lowerBound.y,b.lowerBound.z},{b.upperBound.x,b.upperBound.y,b.upperBound.z}});
        }
    }
};

struct Visits {
    const std::vector<ReferenceShape>& shapes;
    std::vector<Pair> pairs;
    size_t leaves=0;
    int from=0;
    void hit(int j) {
        ++leaves;
        const auto& a=shapes[from]; const auto& b=shapes[j];
        if (j>from && a.body!=b.body && !(a.fixed && b.fixed)) pairs.emplace_back(from,j);
    }
    static bool native(int,uint64_t data,void* self) { static_cast<Visits*>(self)->hit(int(data)); return true; }
};

inline std::vector<Pair> kineticaTree(Meter& meter,const Geometry& g) {
    kp::DynamicTree tree;
    Visits q{g.shapes,{}};
    meter.batch("fresh_tree","K","insert",g.bounds.size(),[&]{
        tree.reserve(int(g.bounds.size()));
        for (size_t i=0;i<g.bounds.size();++i) tree.insert(g.bounds[i],int(i));
    });
    auto& r=meter.batch("fresh_tree","K","query",g.bounds.size(),[&]{
        for (size_t i=0;i<g.bounds.size();++i) { q.from=int(i); tree.query(g.bounds[i],[&](int j){q.hit(j);}); }
    });
    r.accepted=q.pairs.size(); r.points=q.leaves;
    std::sort(q.pairs.begin(),q.pairs.end());
    return std::move(q.pairs);
}

inline std::vector<Pair> nativeTree(Meter& meter,const Geometry& g) {
    b3DynamicTree tree{};
    Visits q{g.shapes,{}};
    meter.batch("fresh_tree","B","insert",g.boxes.size(),[&]{
        tree=b3DynamicTree_Create(int(g.boxes.size()));
        for (size_t i=0;i<g.boxes.size();++i) b3DynamicTree_CreateProxy(&tree,g.boxes[i],1,i);
    });
    auto& r=meter.batch("fresh_tree","B","query",g.boxes.size(),[&]{
        for (size_t i=0;i<g.boxes.size();++i) {
            q.from=int(i); b3DynamicTree_Query(&tree,g.boxes[i],UINT64_MAX,false,Visits::native,&q);
        }
    });
    r.accepted=q.pairs.size(); r.points=q.leaves;
    b3DynamicTree_Destroy(&tree);
    std::sort(q.pairs.begin(),q.pairs.end());
    return std::move(q.pairs);
}

struct KGroups {
    std::vector<int> dynamic,far,near,statics,rounded;
    std::vector<Mark> oracle;
    KGroups(const Geometry& g,const std::vector<Pair>& pairs) : oracle(pairs.size()) {
        for (size_t i=0;i<pairs.size();++i) {
            const auto [ai,bi]=pairs[i]; const auto& a=g.proxies[ai]; const auto& b=g.proxies[bi];
            kp::FarBound proof;
            const auto found=kp::examineIncidentPair(a,b,reach,g.edgeSlop,&proof,reach);
            if (found) oracle[i]=mark(found->manifold);
            if (!a.shape->hull() || !b.shape->hull() || a.shape->radius!=0 || b.shape->radius!=0)
                rounded.push_back(int(i));
            else if (a.isStatic() || b.isStatic()) statics.push_back(int(i));
            else {
                dynamic.push_back(int(i));
                if (!kp::spheresApart(a,b,reach)) (found?near:far).push_back(int(i));
            }
        }
    }
};

struct KQueries {
    const Geometry& g;
    const std::vector<Pair>& pairs;
    const KGroups& groups;
    std::vector<kp::ClosestPoints> gaps;
    std::vector<Mark> result;
    explicit KQueries(const Geometry& geo,const std::vector<Pair>& keys,const KGroups& classes)
        :g(geo),pairs(keys),groups(classes),gaps(keys.size()),result(keys.size()) {}

    void gjk(Meter& m,const std::vector<int>& ids,const char* name,bool within) {
        auto& row=m.batch("fresh","K",name,ids.size(),[&]{
            for (int i:ids) { const auto [a,b]=pairs[i]; const auto& p=g.proxies[a]; const auto& q=g.proxies[b];
                gaps[i]=kp::closestPoints(*p.shape,p.pose(),*q.shape,q.pose(),margin);
            }
        });
        for (int i:ids) {
            const auto& gap=gaps[i];
            row.accepted+=!gap.beyond && (gap.coresOverlap || gap.distance<=margin);
            row.points+=gap.iterations;
            row.check+=gap.coresOverlap ? 0 : gap.distance;
        }
        if (row.accepted!=(within?ids.size():0)) throw std::runtime_error("GJK split");
    }
    void full(Meter& m,const std::vector<int>& ids,const char* name) {
        auto& row=m.batch("fresh","K",name,ids.size(),[&]{
            for (int i:ids) { const auto [a,b]=pairs[i]; kp::FarBound far;
                const auto p=kp::examineIncidentPair(g.proxies[a],g.proxies[b],reach,g.edgeSlop,&far,reach);
                if (p) result[i]=mark(p->manifold);
            }
        });
        tally(row,ids,result);
    }
    void run(Meter& m) {
        size_t rejected=0;
        auto& r=m.batch("fresh","K","sphere_bound_dynamic_hulls",groups.dynamic.size(),[&]{
            for (int i:groups.dynamic) { const auto [a,b]=pairs[i]; rejected+=kp::spheresApart(g.proxies[a],g.proxies[b],reach); }
        });
        r.accepted=groups.dynamic.size()-rejected;
        if (r.accepted!=groups.far.size()+groups.near.size()) throw std::runtime_error("sphere split");
        gjk(m,groups.far,"bounded_gjk_far",false); gjk(m,groups.near,"bounded_gjk_near",true);
        auto& row=m.batch("fresh","K","hull_incident_patch",groups.near.size(),[&]{
            for (int i:groups.near) { const auto [a,b]=pairs[i]; const auto& p=g.proxies[a]; const auto& q=g.proxies[b];
                result[i]=mark(kp::HullVsHullAlgorithm::incidentPatch(*p.shape,p.pose(),*q.shape,q.pose(),gaps[i],margin,
                                                                      kp::kContactDistance,g.edgeSlop));
            }
        });
        tally(row,groups.near,result);
        full(m,groups.statics,"static_hull_full"); full(m,groups.rounded,"rounded_full");
    }
};

struct BResult {
    b3LocalManifoldPoint points[B3_MAX_MANIFOLD_POINTS]{};
    b3Vec3 normal{};
    int count=0,firstBody=0;
    bool flipped=false;
};

inline void nativeQuery(const Geometry& g,Pair ids,b3SATCache& cache,BResult& out) {
    const auto* a=&g.shapes[ids.first]; const auto* b=&g.shapes[ids.second];
    out.flipped=!a->hull && b->hull;
    if (out.flipped) std::swap(a,b);
    out.firstBody=a->body;
    const auto relative=b3InvMulWorldTransforms(g.transforms[a->body],g.transforms[b->body]);
    b3LocalManifold patch{};
    patch.points=out.points;
    if (a->hull && b->hull) b3CollideHulls(&patch,B3_MAX_MANIFOLD_POINTS,a->hull,b->hull,relative,&cache);
    else if (a->hull) {
        b3SimplexCache simplex{};
        b3CollideHullAndSphere(&patch,B3_MAX_MANIFOLD_POINTS,a->hull,&b->sphere,relative,&simplex);
    } else b3CollideSpheres(&patch,B3_MAX_MANIFOLD_POINTS,&a->sphere,&b->sphere,relative);
    out.count=patch.pointCount;
    out.normal=patch.normal;
}

struct NativeQueries {
    const Geometry& g;
    const std::vector<Pair>& pairs;
    struct HullGroups { std::vector<int> far,empty,positive; };
    HullGroups dynamic,statics;
    std::vector<int> hulls,rounded;
    std::vector<b3SATCache> cold;
    std::vector<BResult> result;
    NativeQueries(const Geometry& geo,const std::vector<Pair>& keys):g(geo),pairs(keys),cold(keys.size()),result(keys.size()) {
        for (size_t i=0;i<keys.size();++i) {
            const auto [a,b]=keys[i];
            if (!geo.shapes[a].hull || !geo.shapes[b].hull) { rounded.push_back(int(i)); continue; }
            hulls.push_back(int(i));
            NativeContact check;
            referenceContact(geo.shapes[a],geo.shapes[b],geo.transforms,&check);
            auto& group=geo.shapes[a].fixed || geo.shapes[b].fixed ? statics : dynamic;
            if (!check.points.empty()) group.positive.push_back(int(i));
            else if (check.sat.type!=b3_invalidAxis && check.sat.separation>float(reach)) group.far.push_back(int(i));
            else group.empty.push_back(int(i));
        }
    }
    void run(Meter& m,const std::vector<int>& ids,const char* suite,const char* name,std::vector<b3SATCache>& cache) {
        auto& row=m.batch(suite,"B",name,ids.size(),[&]{
            for (int i:ids) nativeQuery(g,pairs[i],cache[i],result[i]);
        });
        for (int i:ids) {
            const auto& p=result[i];
            if (p.count) { ++row.accepted; row.check+=p.points[0].separation; }
            row.points+=p.count;
        }
    }
    void fresh(Meter& m) {
        run(m,dynamic.far,"fresh","dynamic_hull_sat_separating_axis",cold);
        run(m,dynamic.empty,"fresh","dynamic_hull_empty_without_far_axis",cold);
        run(m,dynamic.positive,"fresh","dynamic_hull_sat_clip_positive",cold);
        run(m,statics.far,"fresh","static_hull_sat_separating_axis",cold);
        run(m,statics.empty,"fresh","static_hull_empty_without_far_axis",cold);
        run(m,statics.positive,"fresh","static_hull_sat_clip_positive",cold);
        run(m,rounded,"fresh","rounded_full",cold);
    }
    void verify() const {
        for (size_t i=0;i<pairs.size();++i) {
            const auto [a,b]=pairs[i];
            NativeContact expected;
            referenceContact(g.shapes[a],g.shapes[b],g.transforms,&expected);
            if (int(expected.points.size())!=result[i].count) throw std::runtime_error("native fresh count");
            for (int p=0;p<result[i].count;++p) {
                const auto& x=result[i].points[p]; const auto& y=expected.points[p];
                if (x.separation!=y.separation || x.pair.owner1!=y.pair.owner1 || x.pair.index1!=y.pair.index1 ||
                    x.pair.owner2!=y.pair.owner2 || x.pair.index2!=y.pair.index2) throw std::runtime_error("native fresh point");
            }
        }
    }
};

struct SATHistory {
    std::vector<Pair> previous;
    std::vector<b3SATCache> entries;
    static Mark first(const BResult& r) {
        if (!r.count) return {};
        const auto& p=r.points[0];
        const uint32_t id=(uint32_t(p.pair.owner1)<<24) | (uint32_t(p.pair.index1)<<16) | (uint32_t(p.pair.owner2)<<8) | p.pair.index2;
        return {r.count,id,p.separation};
    }
    void sample(Meter& meter,NativeQueries& b) {
        std::vector<Mark> fresh;
        fresh.reserve(b.hulls.size());
        for (int i:b.hulls) fresh.push_back(first(b.result[i]));
        std::vector<b3SATCache> inherited(b.pairs.size());
        size_t cursor=0,matches=0;
        for (int i:b.hulls) {
            const auto key=b.pairs[i];
            while (cursor<previous.size() && previous[cursor]<key) ++cursor;
            if (cursor<previous.size() && previous[cursor]==key) { inherited[i]=entries[cursor]; ++matches; }
        }
        b.run(meter,b.hulls,"interframe_sat_probe","hull_hull",inherited);
        size_t hits=0,changed=0;
        for (size_t j=0;j<b.hulls.size();++j) {
            const int i=b.hulls[j];
            hits+=inherited[i].hit!=0;
            changed+=!(first(b.result[i])==fresh[j]);
        }
        meter.rows.push_back({"diagnostic","B","sat_previous_key_hits_changed_first",b.hulls.size(),0,matches,hits,double(changed)});
        previous=b.pairs; entries.swap(inherited);
    }
};

struct CachedPair {
    Key key{};
    kp::Quaternion qa,qb;
    b3Quat fa,fb;
    kp::Vector3 normal;
    std::array<kp::Vector3,B3_MAX_MANIFOLD_POINTS> armA{},armB{};
    std::array<b3ManifoldPoint,B3_MAX_MANIFOLD_POINTS> native{};
    int count=0;
};

class AnchorProbe {
public:
    void remember(const Geometry& g,const std::vector<Pair>& pairs,const std::vector<BResult>& points) {
        m_old.clear();
        for (size_t i=0;i<pairs.size();++i) {
            const auto& p=points[i];
            if (!p.count) continue;
            const auto [ai,bi]=pairs[i]; const auto& a=g.shapes[ai]; const auto& b=g.shapes[bi];
            auto& c=m_old.emplace_back(); c.key={a.body,b.body,a.part,b.part};
            c.qa=g.bodies[a.body].orientation; c.qb=g.bodies[b.body].orientation;
            c.fa=g.centres[a.body].q; c.fb=g.centres[b.body].q; c.count=p.count;
            const auto origin=g.transforms[p.firstBody];
            const kp::Vector3 at{origin.p.x,origin.p.y,origin.p.z};
            c.normal=(p.flipped?-1:1)*big(b3RotateVector(origin.q,p.normal));
            for (int j=0;j<p.count;++j) {
                const auto middle=at+big(b3RotateVector(origin.q,p.points[j].point));
                c.armA[j]=middle-g.bodies[a.body].position;
                c.armB[j]=middle-g.bodies[b.body].position;
                auto& row=c.native[j];
                row.anchorA=small(c.armA[j]); row.anchorB=small(c.armB[j]); row.baseSeparation=p.points[j].separation;
            }
        }
    }
    void run(const Geometry& g,Meter& m,bool boxFirst) {
        std::vector<kp::ContactManifold> out(m_old.size());
        const auto kinetica=[&]{
            m.batch("carry_anchor_probe","K","accepted_point_update",m_old.size(),[&]{
                for (size_t i=0;i<m_old.size();++i) updateK(g,m_old[i],out[i]);
            });
        };
        const auto native=[&]{
            m.batch("carry_anchor_probe","B","accepted_point_update",m_old.size(),[&]{
                for (auto& c:m_old) updateB(g,c);
            });
        };
        if (boxFirst) { native(); kinetica(); } else { kinetica(); native(); }
        double maxError=0,checkK=0,checkB=0; size_t n=0;
        for (size_t i=0;i<m_old.size();++i) for (int j=0;j<m_old[i].count;++j,++n) {
            const auto& k=out[i].points[j]; const auto& b=m_old[i].native[j];
            maxError=std::max(maxError,kp::abs(k.separation-b.separation));
            checkK+=k.onA.x+k.onB.y+k.separation;
            checkB+=b.separation+b.normalVelocity+double(b.persisted);
        }
        for (size_t i=m.rows.size()-2;i<m.rows.size();++i) {
            auto& r=m.rows[i]; r.accepted=m_old.size(); r.points=n; r.check=r.engine[0]=='K'?checkK:checkB;
        }
        m.rows.push_back({"diagnostic","KB","max_anchor_gap_difference_m",n,0,0,0,maxError});
    }
private:
    std::vector<CachedPair> m_old;
    static void updateK(const Geometry& g,const CachedPair& c,kp::ContactManifold& out) {
        const auto& a=g.bodies[c.key[0]]; const auto& b=g.bodies[c.key[1]];
        const auto qa=a.orientation*c.qa.conjugate(),qb=b.orientation*c.qb.conjugate();
        const auto dc=b.position-a.position; out.normal=c.normal;
        for (int j=0;j<c.count;++j) {
            const auto ra=qa.rotate(c.armA[j]),rb=qb.rotate(c.armB[j]);
            const Numeric base=c.native[j].baseSeparation;
            const Numeric gap=base+(dc+(rb-ra)).dot(c.normal);
            const auto half=(0.5*base)*c.normal;
            out.add({a.position+ra-half,b.position+rb+half,gap,uint32_t(j)});
        }
    }
    // Box3D, physics_world.c, b3CollideTask: после успешной проверки перенос обновляет только строки старой площадки.
    // Здесь геометрия и предыдущая поза у K и B общие; решение о допустимости переноса в опыт не входит.
    static void updateB(const Geometry& g,CachedPair& c) {
        const auto& a=g.centres[c.key[0]]; const auto& b=g.centres[c.key[1]];
        const auto ma=b3MakeMatrixFromQuat(b3MulQuat(a.q,b3Conjugate(c.fa)));
        const auto mb=b3MakeMatrixFromQuat(b3MulQuat(b.q,b3Conjugate(c.fb)));
        const auto dc=b3SubPos(b.p,a.p),normal=small(c.normal);
        for (int i=0;i<c.count;++i) {
            auto& p=c.native[i];
            const auto ra=b3MulMV(ma,p.anchorA),rb=b3MulMV(mb,p.anchorB);
            p.separation=p.baseSeparation+b3Dot(b3Add(dc,b3Sub(rb,ra)),normal);
            p.normalVelocity=0; p.persisted=true;
        }
    }
};

inline void controls(Meter& m,const std::vector<Pair>& pairs,const KGroups& classes) {
    std::array<double,63> cost{};
    for (double& v:cost) {
        const auto t=Clock::now(); v=std::chrono::duration<double,std::nano>(Clock::now()-t).count();
    }
    std::sort(cost.begin(),cost.end());
    m.rows.push_back({"control","KB","clock_pair",1,cost[cost.size()/2],0,0,cost[0]});
    std::vector<Mark> out(pairs.size());
    auto& r=m.batch("control","K","copy_mark",pairs.size(),[&]{
        for (size_t i=0;i<pairs.size();++i) out[i]=classes.oracle[i];
    });
    for (const auto& x:out) { r.points+=x.count; r.check+=x.gap+double(x.feature); }
}

struct Frame {
    Replay replay;
    Geometry geo;
    SATHistory history;
    AnchorProbe carry;
    explicit Frame(const SceneSpec& scene):replay(scene),geo(replay.reference) {}

    void measure(std::ostream& out,int frame,bool firstBox) {
        const kp::StepMemory scratch;
        Meter meter; geo.place(replay);
        std::vector<Pair> k,b;
        const auto kt=[&]{meter.block("K","fresh_tree_block",geo.shapes.size(),[&]{k=kineticaTree(meter,geo);});};
        const auto bt=[&]{meter.block("B","fresh_tree_block",geo.shapes.size(),[&]{b=nativeTree(meter,geo);});};
        if (firstBox) { bt(); kt(); } else { kt(); bt(); }
        if (k!=b || std::adjacent_find(k.begin(),k.end())!=k.end()) throw std::runtime_error("shared AABB candidate sets differ");
        const KGroups groups(geo,k);
        controls(meter,k,groups);
        KQueries ours(geo,k,groups);
        NativeQueries theirs(geo,k);
        const auto native=[&]{meter.block("B","fresh_narrow_block",k.size(),[&]{theirs.fresh(meter);});};
        const auto kinetica=[&]{meter.block("K","fresh_narrow_block",k.size(),[&]{ours.run(meter);});};
        if (firstBox) { native(); kinetica(); } else { kinetica(); native(); }
        if (ours.result!=groups.oracle) throw std::runtime_error("split geometry differs from examineIncidentPair");
        theirs.verify();
        carry.run(geo,meter,firstBox);
        carry.remember(geo,k,theirs.result);
        history.sample(meter,theirs);
        meter.write(out,frame);
    }
};

inline int run(int argc,char** argv) {
    if (argc!=6) return 2;
    const auto scene=editorScene(argv[2]); const int frames=std::stoi(argv[5]);
    std::ifstream poses(argv[3]); std::ofstream out(argv[4]);
    if (!poses || !out || frames<=0 || scene.boxes.empty() || !scene.joints.empty()) return 2;
    Frame current(scene);
    const char* first=std::getenv("KP_ATOMS_FIRST");
    if (first && std::string(first)!="box" && std::string(first)!="ours") return 2;
    const bool boxFirst=first && std::string(first)=="box";
    out << std::setprecision(17) << "frame,suite,engine,operation,calls,accepted,points_or_iterations,ns,check\n";
    for (int f=0;f<frames;++f) {
        current.measure(out,f,boxFirst!=(f%2!=0));
        std::string row;
        if (!std::getline(poses,row) || !current.replay.read(row)) return 3;
    }
    std::string extra; out.close();
    return !out || std::getline(poses,extra) ? 3 : 0;
}
} // namespace poseatoms
