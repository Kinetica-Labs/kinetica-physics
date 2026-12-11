// Один геометрический прибор для POSES_OUT обоих движков. Каждая строка содержит позы исходных форм.
#include "bodies.h"
#include <collision/PairFinder.h>
#include <fstream>
#include <sstream>

int main(int argc,char** argv) {
    if (argc!=4) return 2;
    const auto scene=editorScene(argv[1]);
    std::ifstream input(argv[2]);
    if (!input || scene.boxes.empty()) return 2;
    BodyMaker make;
    std::vector<kp::Body> shapes;
    for (auto box:scene.boxes) { box.at={}; box.turn={1,0,0,0}; shapes.push_back(make(box)); }
    auto bodies=shapes;
    std::string line;
    int frames=0;
    double peak=0;
    while (std::getline(input,line)) {
        std::istringstream row(line);
        for (size_t i=0;i<bodies.size();++i) {
            kp::Vector3 p; kp::Quaternion q;
            if (!(row>>p.x>>p.y>>p.z>>q.w>>q.x>>q.y>>q.z)) return 3;
            bodies[i].position=p+q.rotate(shapes[i].position), bodies[i].orientation=q*shapes[i].orientation;
        }
        std::string extra;
        if (row>>extra) return 3;
        double depth=0;
        for (const auto& pair:kp::PairFinder(bodies,{}).pairs(0))
            depth=std::max(depth,double(kp::overlapDepth(bodies[pair.a].part(pair.partA),bodies[pair.b].part(pair.partB))));
        if (!std::isfinite(depth)) return 4;
        peak=std::max(peak,depth), ++frames;
    }
    std::printf("frames=%d peak_mm=%.9f\n",frames,1000.0*peak);
    return frames==std::atoi(argv[3]) ? 0 : 3;
}
