#pragma once
#include "AtomStateStream.h"
#include <utility>

namespace atomstudy {
// Одна строка на положительную решаемую площадку. Геометрия берётся перед подшагами;
// feature_id — в исходном порядке граней своего движка, normal — от меньшего ключа к большему.
class LiveKeys {
    File m_file{nullptr,&std::fclose};
public:
    LiveKeys() {
        if (const char* path=std::getenv("KP_ATOM_KEYS")) {
            m_file=open(path,"w");
            std::fputs("frame,body_a,body_b,part_a,part_b,rows,deepest_feature,min_gap_m,nx,ny,nz,recycled_patch,persisted_point\n",m_file.get());
        }
    }
    bool enabled() const { return bool(m_file); }
    void patch(int frame,std::pair<int,int> a,std::pair<int,int> b,int rows,unsigned feature,double gap,V3 normal,
               int recycled,int persisted) {
        if (b<a) { std::swap(a,b); normal=-1.0*normal; }
        if (std::fprintf(m_file.get(),"%d,%d,%d,%d,%d,%d,%u,%.9g,%.9g,%.9g,%.9g,%d,%d\n",
                         frame,a.first,b.first,a.second,b.second,rows,feature,gap,normal.x,normal.y,normal.z,recycled,persisted)<0)
            throw std::runtime_error("failed writing live key");
    }
    void finish() {
        if (m_file && std::fclose(m_file.release())!=0) throw std::runtime_error("failed closing live keys");
    }
};
} // namespace atomstudy
