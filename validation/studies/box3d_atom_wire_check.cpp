// Проверяет диагностический оракул чтения поз и скоростей, включая отрицательный ноль.
#include "AtomStateStream.h"

namespace {
using namespace atomstudy;
template<class Operation> bool rejected(Operation op,const char* where) {
    try { op(); }
    catch (const std::runtime_error& error) {return std::string(error.what()).find(where)!=std::string::npos;}
    return false;
}

bool invalidStates() {
    State valid{};
    valid.turn.w=1;
    const auto ok=pack(valid,12,7);
    for (size_t i=0;i<ok.size();++i) {
        auto a=ok;
        a[i]=std::numeric_limits<float>::infinity();
        const std::string where="frame=12 body=7 field="+std::to_string(i);
        if (!rejected([&]{unpack(a,12,7);},where.c_str())) return false;
    }
    auto observed=valid;
    observed.v.y=std::numeric_limits<double>::quiet_NaN();
    if (!rejected([&]{pack(observed,12,7);},"frame=12 body=7 field=8")) return false;
    observed=valid;
    observed.at.x=std::numeric_limits<double>::max();
    if (!rejected([&]{pack(observed,12,7);},"frame=12 body=7 field=0")) return false;
    observed=valid;
    observed.turn.w=0;
    return rejected([&]{pack(observed,12,7);},"frame=12 body=7 field=3");
}

bool readWire(const char* path) {
    State s{};
    s.turn.w=-1;
    s.at.x=-0.0;
    const auto source=pack(s,0,0);
    if (!std::signbit(source[0])) return false;
    Stream writer(1,1,path,nullptr);
    writer.next([&](size_t){return source;});
    writer.finish();
    Stream reader(1,1,nullptr,path);
    reader.next([](size_t){return Wire{};});
    const auto copy=pack(unpack(reader.rows()[0],0,0),0,0);
    reader.finish();
    return std::memcmp(source.data(),copy.data(),sizeof(source))==0;
}
} // namespace

int main(int argc,char** argv) {
    return argc==2 && invalidStates() && readWire(argv[1]) ? 0 : 1;
}
