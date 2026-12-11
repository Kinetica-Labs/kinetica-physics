#pragma once
#include "common.h"
#include <array>
#include <limits>
#include <memory>

// KPSTATE1, little endian. Все 13 binary32 относятся к началу тела в авторской сцене.
// p [м], q (wxyz), v в начале тела [м/с], omega [рад/с]. Кадр записан ДО шага.
namespace atomstudy {
using File = std::unique_ptr<std::FILE, decltype(&std::fclose)>;
using Wire = std::array<float,13>;
using Clock = std::chrono::steady_clock;

inline File open(const char* path,const char* mode) {
    File f(std::fopen(path,mode),&std::fclose);
    if (!f) throw std::runtime_error(std::string("cannot open ")+path);
    return f;
}
inline double milliseconds(Clock::time_point start) {
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}
inline void writeBodyCount(size_t moving) {
    const auto path=std::getenv("KP_ATOM_BODIES");
    if (!path) return;
    auto file=open(path,"w");
    if (std::fprintf(file.get(),"%zu\n",moving)<0 || std::fclose(file.release())!=0)
        throw std::runtime_error("failed writing moving-body count");
}
inline std::runtime_error invalid(std::uint32_t frame,size_t body,size_t field) {
    return std::runtime_error("invalid KPSTATE1 frame="+std::to_string(frame)+" body="+std::to_string(body)+
                              " field="+std::to_string(field));
}
inline void checkRotation(const Wire& a,std::uint32_t frame,size_t body) {
    const double q2=double(a[3])*a[3]+double(a[4])*a[4]+double(a[5])*a[5]+double(a[6])*a[6];
    if (std::abs(1-q2)>1e-5) throw invalid(frame,body,3);
}
inline Wire pack(const State& s,std::uint32_t frame,size_t body) {
    const double values[]={s.at.x,s.at.y,s.at.z,s.turn.w,s.turn.x,s.turn.y,s.turn.z,s.v.x,s.v.y,s.v.z,s.w.x,s.w.y,s.w.z};
    Wire a;
    for(size_t field=0;field<a.size();++field) {
        const double x=values[field];
        if (!std::isfinite(x) || std::abs(x)>std::numeric_limits<float>::max()) throw invalid(frame,body,field);
        a[field]=float(x);
    }
    checkRotation(a,frame,body);
    return a;
}
inline State unpack(const Wire& a,std::uint32_t frame,size_t body) {
    for (size_t i=0;i<a.size();++i) if (!std::isfinite(a[i])) throw invalid(frame,body,i);
    checkRotation(a,frame,body);
    return {{a[0],a[1],a[2]},{a[3],a[4],a[5],a[6]},{a[7],a[8],a[9]},{a[10],a[11],a[12]}};
}

class Stream {
    File file_{nullptr,&std::fclose};
    std::uint32_t count_, frames_, frame_=0;
    std::vector<Wire> rows_;
    bool writing_;
    void transfer(void* p,size_t bytes) {
        const size_t done=writing_ ? std::fwrite(p,1,bytes,file_.get()) : std::fread(p,1,bytes,file_.get());
        if (done!=bytes) throw std::runtime_error("incomplete KPSTATE1 record");
    }
public:
    Stream(size_t count,int frames,const char* capture,const char* replay) :
        count_(std::uint32_t(count)),frames_(std::uint32_t(frames)),rows_(count) {
        static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559 && sizeof(Wire)==52);
        const std::uint32_t endian=1;
        if (*reinterpret_cast<const unsigned char*>(&endian)!=1 || !count || count!=count_ || frames<=0)
            throw std::runtime_error("invalid KPSTATE1 dimensions or endianness");
        if (bool(capture)==bool(replay)) throw std::runtime_error("specify exactly one KP_ATOM_CAPTURE or KP_ATOM_REPLAY");
        writing_=capture!=nullptr;
        file_=open(writing_ ? capture : replay,writing_ ? "wb" : "rb");
        char magic[]="KPSTATE1";
        std::array<std::uint32_t,2> shape{count_,frames_};
        transfer(magic,8); transfer(shape.data(),sizeof(shape));
        if (std::memcmp(magic,"KPSTATE1",8) || shape[0]!=count_ || shape[1]!=frames_)
            throw std::runtime_error("incompatible KPSTATE1 header");
    }
    bool writing() const { return writing_; }
    std::uint32_t index() const { return frame_; }
    const std::vector<Wire>& rows() const { return rows_; }
    template<class ReadWire> void next(ReadWire read) {
        if (frame_>=frames_) throw std::runtime_error("too many states");
        auto marker=frame_;
        transfer(&marker,sizeof(marker));
        if (marker!=frame_) throw std::runtime_error("frame order changed");
        if (writing_) for (size_t i=0;i<rows_.size();++i) rows_[i]=read(i);
        transfer(rows_.data(),rows_.size()*sizeof(Wire));
        ++frame_;
    }
    void finish() {
        if (frame_!=frames_) throw std::runtime_error("missing KPSTATE1 frames");
        if (!writing_ && (std::fgetc(file_.get())!=EOF || std::ferror(file_.get()))) throw std::runtime_error("invalid KPSTATE1 tail");
        if (std::fclose(file_.release())!=0) throw std::runtime_error("failed to close KPSTATE1");
    }
};

// Максимальная ошибка постановки на кадре. Для q расстояние до ближайшего из q и −q.
struct Errors {
    double position{}, rotation{}, velocity{}, spin{};
    void observe(const State& have,const State& want) {
        const Q a=have.turn,b=want.turn;
        const double sign=a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z>=0 ? 1 : -1;
        const V3 d{a.x-sign*b.x,a.y-sign*b.y,a.z-sign*b.z};
        rotation=std::max(rotation,std::sqrt((a.w-sign*b.w)*(a.w-sign*b.w)+dot(d,d)));
        position=std::max(position,len(have.at-want.at));
        velocity=std::max(velocity,len(have.v-want.v));
        spin=std::max(spin,len(have.w-want.w));
    }
};
class Ledger {
    Stream states_;
    std::unique_ptr<Stream> readback_;
    File clock_{nullptr,&std::fclose};
    std::vector<State> decoded_;
    Clock::time_point start_;
    Errors errors_;
    double restore_=0;
public:
    Ledger(size_t n,int frames) :
        states_(n,frames,std::getenv("KP_ATOM_CAPTURE"),std::getenv("KP_ATOM_REPLAY")),decoded_(n) {
        if (const char* p=std::getenv("KP_ATOM_READBACK")) {
            if (states_.writing()) throw std::runtime_error("readback requires replay");
            readback_=std::make_unique<Stream>(n,frames,p,nullptr);
        }
        const char* path=std::getenv("KP_ATOM_CLOCK");
        if (!path) throw std::runtime_error("missing KP_ATOM_CLOCK");
        clock_=open(path,"w");
        std::fputs("frame,restore_ms,step_ms,position_error_m,rotation_error,velocity_error_m_s,spin_error_rad_s\n",clock_.get());
    }
    template<class ReadBody,class SetBody> void before(ReadBody read,SetBody set) {
        const auto frame=states_.index();
        states_.next([&](size_t i){return pack(read(i),frame,i);});
        errors_={};
        if (states_.writing()) return;
        const auto& rows=states_.rows();
        for (size_t i=0; i<rows.size(); ++i) decoded_[i]=unpack(rows[i],frame,i);
        const auto start=Clock::now();
        for (size_t i=0; i<rows.size(); ++i) set(i,decoded_[i]);
        restore_=milliseconds(start);
        const auto inspect=[&](size_t i) {
            const auto actual=read(i);
            const auto wire=pack(actual,frame,i);
            errors_.observe(actual,decoded_[i]);
            return wire;
        };
        if (readback_) readback_->next(inspect);
        else for (size_t i=0;i<rows.size();++i) inspect(i);
    }
    Clock::time_point start() { return start_=Clock::now(); }
    void stop() {
        const double step=milliseconds(start_);
        if (std::fprintf(clock_.get(),"%u,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g\n",unsigned(states_.index()-1),
                         restore_,step,errors_.position,errors_.rotation,errors_.velocity,errors_.spin)<0)
            throw std::runtime_error("failed writing step timer");
    }
    void finish() {
        states_.finish();
        if (readback_) readback_->finish();
        if (std::fclose(clock_.release())!=0) throw std::runtime_error("failed to close step timer");
    }
};
} // namespace atomstudy
