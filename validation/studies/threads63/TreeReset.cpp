// Минимум для отказа после reset. Сдвинут третий лист, два первых пересекаются.
#include <dynamics/box_step/ShapeTree.h>
#include <cstdio>

int main() {
    using namespace kp;
    boxstep::ShapeTree tree;
    std::vector<Body> parts(3,Body::box({0.1,0.1,0.1},1000,{}));
    parts[1].position.x=0.15;
    parts[2].position.x=4;
    tree.reset(parts,{{0,0},{1,0},{2,0}});
    tree.begin(true);
    parts[2].position.x+=0.2;
    tree.update(2,parts[2]);
    tree.findPairs(nullptr);
    std::printf("pairs=%zu",tree.pairs().size());
    for (auto [i,j]:tree.pairs()) std::printf(" (%d,%d)",i,j);
    std::puts("");
    return tree.pairs()!=std::vector<boxstep::ShapeTree::Pair>{{0,1}};
}
