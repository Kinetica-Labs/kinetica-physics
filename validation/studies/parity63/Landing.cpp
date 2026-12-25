// Контроль свежих пар сразу перед ударом по позам d971ad1, без истории площадок.
#include "CanonicalBody.h"
#include <collision/ContactPair.h>
#include <collision/narrowphase/Sat.h>
#include <math/StepMemory.h>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {
using namespace kp;
void sample(int frame, int i, int j, const std::vector<Body>& bodies) {
    const StepMemory scratch;
    for (int p=0; p<bodies.at(i).partCount(); ++p) {
        for (int q=0; q<bodies.at(j).partCount(); ++q) {
            const Body a=bodies[i].part(p), b=bodies[j].part(q);
            if (!a.shape->hull() || !b.shape->hull()) continue;
            const auto sat=findSeparatingAxis(*a.shape->hull(),a.pose(),*b.shape->hull(),b.pose());
            const auto pair=examineIncidentPair(a,b,0.02,kOnBoundary,nullptr,0.02);
            const int count=pair ? pair->manifold.count : 0;
            std::cout << frame << ',' << i << ',' << j << ',' << p << ',' << q << ','
                      << sat.separation*1000 << ',' << count << '\n';
        }
    }
}

void place(std::istream& row, const std::vector<Body>& local, std::vector<Body>& bodies) {
    for (size_t i=0; i<bodies.size(); ++i) {
        Vector3 p;
        Quaternion q;
        if (!(row >> p.x >> p.y >> p.z >> q.w >> q.x >> q.y >> q.z)) throw std::runtime_error("нет позы");
        q=q.unit();
        bodies[i].position=p+q.rotate(local[i].position);
        bodies[i].orientation=q*local[i].orientation;
    }
}

std::vector<Body> readBodies(const std::string& source) {
    const auto scene=editorScene(source.c_str());
    const auto table=equal::readTolerances(scene,(source+".tol").c_str());
    equal::Maker make;
    std::vector<Body> local;
    for (auto box : scene.boxes) {
        box.at={}; box.turn={};
        local.push_back(equal::makeBody(make,box,table,local.size()));
    }
    return local;
}
}

int main(int argc,char** argv) {
    const std::string source=argc==2 ? argv[1] : "kp-scenes-canon/heap-27.txt";
    const auto local=readBodies(source);
    auto bodies=local;
    std::cout << std::setprecision(17) << "after,a,b,p,q,sat_mm,count\n";
    if (argc==2) {
        int f,i,j,p,q;
        while (std::cin>>f>>i>>j>>p>>q) {
            const StepMemory scratch;
            for (int id:{i,j}) {
                Vector3 x;
                Quaternion r;
                if (!(std::cin>>x.x>>x.y>>x.z>>r.w>>r.x>>r.y>>r.z)) return 3;
                r=r.unit();
                bodies.at(id).position=x+r.rotate(local.at(id).position);
                bodies.at(id).orientation=r*local.at(id).orientation;
            }
            const auto a=bodies.at(i).part(p), b=bodies.at(j).part(q);
            if (!a.shape->hull() || !b.shape->hull()) return 4;
            const auto sat=findSeparatingAxis(*a.shape->hull(),a.pose(),*b.shape->hull(),b.pose());
            const auto pair=examineIncidentPair(a,b,0.02,kOnBoundary,nullptr,0.02);
            const int count=pair ? pair->manifold.count : 0;
            std::cout<<f<<','<<i<<','<<j<<','<<p<<','<<q<<','<<sat.separation*1000<<','<<count<<'\n';
        }
        return 0;
    }
    for (int f=0; f<=25; ++f) {
        std::string line;
        if (!std::getline(std::cin,line)) return 2;
        if (f<21) continue;
        std::istringstream row(line);
        place(row,local,bodies);
        sample(f,10,19,bodies);
        sample(f,12,21,bodies);
    }
}
