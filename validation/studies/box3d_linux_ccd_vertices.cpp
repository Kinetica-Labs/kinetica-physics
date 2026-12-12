// Нулевой шаг. Вершины ядер и радиусы в авторских осях, как их получили три загрузчика.
#include "ReferenceHulls.h"
#include "bodies.h"

#include <fstream>
#include <iomanip>

namespace {
void vertex(std::ostream& file, const char* engine, int body, int part, int i, double radius, V3 p) {
    file << engine << ',' << body << ',' << part << ',' << i << ',' << radius
         << ',' << p.x << ',' << p.y << ',' << p.z << '\n';
}

void kinetica(std::ostream& file, const char* engine, int id, const kp::Body& body) {
    for (int k=0; k<body.partCount(); ++k) {
        const kp::Body piece=body.part(k);
        const auto pose=piece.pose();
        if (const auto* hull=piece.shape->hull()) {
            int i=0;
            for (const auto& v : hull->vertices()) {
                const auto p=pose.point(v);
                vertex(file,engine,id,k,i++,piece.shape->radius,{p.x,p.y,p.z});
            }
        } else if (piece.shape->hasPointCore()) {
            const auto p=pose.position;
            vertex(file,engine,id,k,0,piece.shape->radius,{p.x,p.y,p.z});
        } else {
            throw std::runtime_error("the CCD floor witness requires hulls or spheres");
        }
    }
}

void nativeHull(std::ostream& file, const b3HullData* hull, int id, int part) {
    // b3MakeShapeProxy assigns a skin radius of zero to convex hulls.
    const b3Vec3* points=b3GetHullPoints(hull);
    for (int i=0;i<hull->vertexCount;++i) {
        const auto p=points[i];
        vertex(file,"box",id,part,i,0,{p.x,p.y,p.z});
    }
}

void dump(std::ostream& file, ReferenceHulls& native, BodyMaker& make, int id, BoxSpec spec) {
    spec.at={};
    spec.turn={};
    kinetica(file,"ours",id,make(spec));
    kinetica(file,"ours-matched",id,make(native.realized(spec)));
    int part=0;
    if (!compound(spec)) {
        const auto box=b3MakeBoxHull(float(spec.half.x),float(spec.half.y),float(spec.half.z));
        nativeHull(file,&box.base,id,part++);
    }
    for (const auto& hull : spec.hulls) nativeHull(file,native.get(hull),id,part++);
    for (const auto& ball : spec.balls)
        vertex(file,"box",id,part++,0,float(ball.second),{float(ball.first.x),float(ball.first.y),float(ball.first.z)});
}
} // namespace

int main(int argc, char** argv) {
    if (argc!=4) throw std::runtime_error("usage: ccd-vertices scene.txt output.csv body");
    const SceneSpec scene=editorScene(argv[1]);
    const int selected=std::stoi(argv[3]);
    if (selected<=0 || static_cast<size_t>(selected)>=scene.boxes.size())
        throw std::runtime_error("select a moving body above floor 0");
    std::ofstream out(argv[2]);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out << std::setprecision(17) << "engine,body,part,vertex,radius_m,x_m,y_m,z_m\n";
    ReferenceHulls native;
    BodyMaker make;
    for (int id : {0,selected}) dump(out,native,make,id,scene.boxes[id]);
    out.close();
}
