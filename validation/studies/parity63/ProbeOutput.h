#pragma once
#include "Probe.h"
#include <fstream>
#include <algorithm>
#include <cstdlib>

extern "C" {
Totals probe{};
}

class Output {
    std::ofstream file;
    int frame = 0;
    uint64_t overhead = 0;
public:
    Output() {
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file.open(std::getenv("PARITY_DETAIL"));
        file << "frame,clock_ns,hits,calls,separated,fresh,width";
        for (const char* name : {"tree","faces","edges","clip","reduce","check","contact"})
            file << ',' << name << "_ns," << name << "_n";
        file << '\n';
        uint64_t ns[4096];
        for (auto& t : ns) {
            const auto start=tick();
            t=tick()-start;
        }
        std::sort(ns,ns+4096);
        overhead=ns[2048];
    }
    void write() {
        file << frame++ << ',' << overhead << ',' << probe.hits << ',' << probe.calls << ','
             << probe.separated << ',' << probe.fresh << ',' << probe.width;
        for (int i=0;i<Categories;++i) file << ',' << probe.ns[i] << ',' << probe.count[i];
        file << '\n';
        probe={};
    }
};
