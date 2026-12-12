#pragma once
#include "PcSamples.h"
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <stdexcept>
#include <string>
#include <vector>

// Нечётная метка в буфере сигнала означает фазу релаксации физического кадра index/2.
// CLOCK_THREAD_CPUTIME_ID исключает вытеснение; ввод, восстановление тел и запись CSV находятся за этим интервалом.
namespace pcgate {
inline std::vector<uint64_t> cpuNs;
inline uint64_t beginning;
inline unsigned frame;
inline uint64_t cpu() {
    timespec time{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID,&time)!=0) throw std::runtime_error("thread CPU clock");
    return uint64_t(time.tv_sec)*1000000000u+uint64_t(time.tv_nsec);
}
inline void start(unsigned frames) {
    cpuNs.reserve(frames);
    pcsample::start();
}
inline void enter() {
    beginning=cpu();
    pcsample::enter(2*frame);
}
inline void leave() {
    pcsample::leave();
    cpuNs.push_back(cpu()-beginning);
    ++frame;
}
inline void finish() {
    pcsample::finish();
    const char* from = std::getenv("KP_SAMPLE_OUT");
    if (!from) throw std::runtime_error("KP_SAMPLE_OUT required");
    const auto path=std::string(from)+".cpu.csv";
    auto* f=std::fopen(path.c_str(),"w");
    if (!f) throw std::runtime_error("open thread CPU record");
    std::fputs("frame,step_thread_cpu_ns\n",f);
    for (size_t i=0; i<cpuNs.size(); ++i) std::fprintf(f,"%zu,%llu\n",i,(unsigned long long)cpuNs[i]);
    const bool ok=!std::ferror(f);
    if (std::fclose(f)!=0 || !ok) throw std::runtime_error("write thread CPU record");
}
}

extern "C" int kpPcSetRelax(int next) {
    const int previous=pcsample::liveFrame.load(std::memory_order_relaxed);
    if (previous>=0 && next>=0) pcsample::enter((unsigned(previous)&~1u) | unsigned(next));
    return previous<0 ? -1 : (previous&1);
}
