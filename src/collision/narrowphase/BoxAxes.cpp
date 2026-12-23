// Box3D be8c73189, convex_manifold_wide.inl:67–125,253–825, MIT, Erin Catto.
// Восемь float отбирают оси. В споре за точку опоры и при окончательном
// сравнении с границей используем исходные вершины Real в осях A.
#include <collision/narrowphase/BoxAxes.h>
#include <immintrin.h>

namespace kp::boxaxes {
namespace {
using Kind = SeparatingAxis::Kind;
constexpr int vertices = 128, edgesPerHull = 384, facesPerHull = 256;
constexpr float slop = 0.005f; // м
using Eight = __m256;
struct Vectors { Eight x,y,z; };

Eight splat(Real value) { return _mm256_set1_ps(float(value)); }
Eight dot(Vectors a, Vector3 b) { return a.x*splat(b.x)+a.y*splat(b.y)+a.z*splat(b.z); }

template<int size> struct alignas(32) Coordinates {
    float x[size], y[size], z[size];
    void set(int i, Vector3 v) { x[i]=float(v.x); y[i]=float(v.y); z[i]=float(v.z); }
    Vectors load(int i) const { return {_mm256_load_ps(x+i),_mm256_load_ps(y+i),_mm256_load_ps(z+i)}; }
};

// b3GetSupportWide. Индекс не кодируем в младших битах проекции. Проверяем
// все вершины, которые могли дать минимум с учётом округления float.
struct Points {
    Coordinates<vertices> values;
    int count;
    explicit Points(const TransformedView& b) : count(b.shape.vertexCount) {
        for (int i=0;i<count;++i) values.set(i,b.vertices[i]);
        for (int i=count;i%8;++i) values.set(i,b.vertices[0]);
    }
    Vector3 deepest(const TransformedView& b, Vector3 n, Real error) const {
        alignas(32) float dots[vertices];
        Eight low=splat(std::numeric_limits<float>::infinity());
        for (int i=0;i<count;i+=8) {
            const Eight d=dot(values.load(i),n);
            _mm256_store_ps(dots+i,d);
            low=_mm256_min_ps(low,d);
        }
        low=_mm256_min_ps(low,_mm256_permute2f128_ps(low,low,1));
        low=_mm256_min_ps(low,_mm256_permute_ps(low,0x4e));
        low=_mm256_min_ps(low,_mm256_permute_ps(low,0xb1));
        int best=-1;
        Real least=std::numeric_limits<Real>::infinity();
        for (int i=0;i<count;i+=8) {
            const auto near=_mm256_cmp_ps(_mm256_load_ps(dots+i),low+splat(error),_CMP_LE_OQ);
            for (unsigned mask=_mm256_movemask_ps(near);mask;mask&=mask-1) {
                const int k=i+__builtin_ctz(mask);
                if (k>=count) break;
                const Real d=b.vertices[k].dot(n);
                if (d<least) least=d,best=k;
            }
        }
        return best>=0 ? b.vertices[best] : b.support(-n);
    }
};

// b3GetFaceDots, b3ComputeSeparatingAxis:310–458. Центры соответствуют
// внутренним точкам оболочек. Предел — радиусы вписанных шаров, м.
int seed(const TransformedView& of, Vector3 d, int cached) {
    if (cached>=0 && cached<of.shape.faceCount) return cached;
    int first=0;
    for (int i=1;i<of.shape.faceCount;++i)
        if (of.normals[i].dot(d)>of.normals[first].dot(d)) first=i;
    return first;
}

sat::FaceChoice bestFace(const TransformedView& a, const TransformedView& b, int cached, Real margin, Real radiusBound) {
    const Vector3 delta=b.centre-a.centre;
    const int first=seed(a,delta,cached);
    const Real size=a.shape.boundingRadius+b.shape.boundingRadius+delta.length();
    const Real guard=32*std::numeric_limits<float>::epsilon()*size;
    const Real tie=sat::axisRoundoff(a,b);
    const Points points(b);
    const auto deep=points.deepest(b,a.normals[first],guard);
    const Real initial=a.normals[first].dot(deep-a.pointOnFace(first));
    if (initial>margin) return {first,initial,initial};
    int best=first;
    Real top=initial,second=-std::numeric_limits<Real>::infinity();
    for (int i=0;i<a.shape.faceCount;++i) {
        if (i==first) continue;
        const auto n=a.normals[i];
        if (n.dot(delta)-radiusBound<top-4*tie) continue;
        if (n.dot(deep-a.pointOnFace(i))<top-4*tie) continue;
        const Real value=n.dot(points.deepest(b,n,guard)-a.pointOnFace(i));
        if (value>margin) return {i,value,value};
        if (value>top) second=top,top=value,best=i;
        else second=std::max(second,value);
    }
    if (top-second<=tie) return sat::faceAxis(a,b,tie);
    return {best,top,top};
}

// b3TestEdgeCandidateSorted, b3FilterEdgeCandidates:133–245,476–545.
// Для каждой дуги сначала проверяется вписанный шар, затем опорная вершина.
struct CandidateEdges {
    int ids[edgesPerHull],count=0;
    void keep(const TransformedView& a, Vector3 point, Real floor, bool refine) {
        Real distance[facesPerHull];
        for (int i=0;i<a.shape.faceCount;++i) distance[i]=a.normals[i].dot(point-a.pointOnFace(i));
        const int n=refine ? count : a.shape.edgeCount;
        count=0;
        for (int k=0;k<n;++k) {
            const int i=refine ? ids[k] : k;
            const auto e=a.shape.edges[i];
            const auto cosine=a.normals[e.left].dot(a.normals[e.right]);
            ids[count]=i;
            count+=sat::arcReaches(distance[e.left],distance[e.right],cosine,floor);
        }
    }
};

struct Edge {
    Vector3 left,right,direction,point;
    Edge(const TransformedView& a,int i) {
        const auto e=a.shape.edges[i];
        left=a.normals[e.left]; right=a.normals[e.right];
        point=a.vertices[e.tail];
        direction=a.vertices[e.head]-point;
    }
};

struct Batch {
    Coordinates<8> left,right,direction,point;
    void set(int k, const Edge& e) {
        left.set(k,e.left); right.set(k,e.right);
        direction.set(k,e.direction); point.set(k,e.point);
    }
};

// Две дуги на единичной сфере, convex_manifold_wide.inl:699–772.
// Порог Box3D −slop² для уверенного пересечения. Около нуля сохраняем
// кандидата до проверки в Real, в том числе при коротком ребре.
unsigned crossing(const Batch& a,const Edge& b, Real size, Real floor) {
    const Vectors d=a.direction.load(0);
    const Eight cba=dot(d,-b.left), dba=dot(d,-b.right);
    const Eight adc=dot(a.left.load(0),-b.direction), bdc=dot(a.right.load(0),-b.direction);
    const auto below=[](Eight x,Eight y) { return _mm256_cmp_ps(x,y,_CMP_LT_OQ); };
    const Eight largest=_mm256_max_ps(cba*dba,_mm256_max_ps(adc*bdc,cba*bdc));
    const Eight maybe=below(largest,splat(2e-6*size*size));
    const int mask=_mm256_movemask_ps(maybe);
    if (!mask) return 0;
    const auto squared=d.x*d.x+d.y*d.y+d.z*d.z;
    const auto strong=below(largest,splat(-slop*slop));
    const auto good=_mm256_and_ps(strong,below(splat(0.005f*0.005f)*squared,_mm256_max_ps(cba*cba,dba*dba)));
    if (!_mm256_movemask_ps(good)) return mask;
    // n = −normalize(C + t(D−C)). У неактивных дорожек нет деления на нуль.
    const auto t=cba/_mm256_blendv_ps(splat(1),cba-dba,good);
    const auto component=[&](Real c,Real d0){ return splat(c)+t*splat(d0-c); };
    const Vectors n{component(b.left.x,b.right.x),component(b.left.y,b.right.y),component(b.left.z,b.right.z)};
    const auto len=_mm256_sqrt_ps(n.x*n.x+n.y*n.y+n.z*n.z);
    const auto v=a.point.load(0);
    const auto support=n.x*v.x+n.y*v.y+n.z*v.z-dot(n,b.point);
    const auto loses=below(support,splat(floor-0.001*size)*len);
    return mask & ~_mm256_movemask_ps(_mm256_and_ps(good,loses));
}

// Повторный расчёт обычной общей нормали конечных рёбер. Победитель
// определяется по исходным координатам, не по порядку дорожек.
void consider(const TransformedView& a,const TransformedView& b,int i,int j,SeparatingAxis& best,Real tie) {
    const auto ea=a.shape.edges[i], eb=b.shape.edges[j];
    const auto sideA=[&](int k){ return sat::arcSide(a,ea,b.normals[k],-1); };
    const auto sideB=[&](int k){ return sat::arcSide(b,eb,a.normals[k],1); };
    if (!sat::formsMinkowskiFace(sideA(eb.left),sideA(eb.right),sideB(ea.left),sideB(ea.right))) return;
    const Edge x(a,i), y(b,j);
    const auto axis=x.direction.cross(y.direction);
    const auto len=axis.length();
    if (len<=64*kEpsilon*x.direction.length()*y.direction.length()) return;
    const auto n=(axis.dot(x.point-a.centre)<0 ? -1/len : 1/len)*axis;
    const Real gap=n.dot(y.point-x.point);
    if (gap>best.separation+(best.kind==Kind::EdgePair ? tie : 0))
        best={Kind::EdgePair,gap,n,i,j};
}
} // namespace

bool supported(const HullView& a,const HullView& b) {
    const auto fits=[](const HullView& h) {
        return h.vertexCount>0 && h.vertexCount<=vertices && h.faceCount>0 && h.faceCount<=facesPerHull &&
               h.edgeCount<=edgesPerHull && sat::innerRadius(h)>0;
    };
    return fits(a) && fits(b);
}

SeparatingAxis faces(const TransformedView& a,const TransformedView& b,Real margin,const BoxAxisCache& prior) {
    const Real radius=sat::innerRadius(a.shape)+sat::innerRadius(b.shape);
    const Real bound=radius-slop-0.001*((b.centre-a.centre).length()+radius);
    const auto fa=bestFace(a,b,prior.kind==Kind::FaceA ? prior.a : -1,margin,bound);
    if (fa.gap>margin) return {Kind::FaceA,fa.gap,a.normals[fa.face],fa.face,0};
    const auto fb=bestFace(b,a,prior.kind==Kind::FaceB ? prior.b : -1,margin,bound);
    // Равны в пределах округления — грань A, как у referenceFace.
    if (fa.gap>=fb.gap-sat::axisRoundoff(a,b)) return {Kind::FaceA,fa.gap,a.normals[fa.face],fa.face,0};
    return {Kind::FaceB,fb.gap,-b.normals[fb.face],0,fb.face};
}

SeparatingAxis edges(const TransformedView& a,const TransformedView& b,SeparatingAxis face,Real floor,Real margin,const BoxAxisCache& prior) {
    const Real tie=sat::axisRoundoff(a,b);
    const Real ra=sat::innerRadius(a.shape), rb=sat::innerRadius(b.shape);
    const Real distance=(b.centre-a.centre).length();
    const Real size=distance+a.shape.boundingRadius+b.shape.boundingRadius;
    const Real slack=1e-4*size;
    CandidateEdges x,y;
    auto best=face;
    best.separation=std::min(floor,margin);
    if (prior.kind==Kind::EdgePair && prior.valid() && prior.a<a.shape.edgeCount && prior.b<b.shape.edgeCount) {
        consider(a,b,prior.a,prior.b,best,tie);
        if (best.separation>margin) return best;
    }
    const Real bound=best.separation;
    x.keep(a,b.centre,bound+rb-slack,false);
    y.keep(b,a.centre,bound+ra-slack,false);
    if (y.count*((x.count+3)/4)>=10) {
        x.keep(a,b.support(-best.normal),bound-slack,true);
        y.keep(b,a.support(best.normal),bound-slack,true);
    }
    if (!y.count) return best;
    for (int k=0;k<x.count;k+=8) {
        Batch group;
        const int n=std::min(8,x.count-k);
        for (int i=0;i<8;++i) group.set(i,Edge(a,x.ids[k+(i<n ? i : 0)]));
        for (int j=0;j<y.count;++j) {
            const auto mask=crossing(group,Edge(b,y.ids[j]),size,best.separation);
            for (unsigned active=mask&((1u<<n)-1);active;active&=active-1) {
                consider(a,b,x.ids[k+__builtin_ctz(active)],y.ids[j],best,tie);
                if (best.separation>margin) return best;
            }
        }
    }
    return best;
}
} // namespace kp::boxaxes
