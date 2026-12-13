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
    File m_file{nullptr,&std::fclose};
    std::uint32_t m_count, m_frames, m_frame=0;
    std::vector<Wire> m_rows;
    bool m_writing;
    void transfer(void* p,size_t bytes) {
        const size_t done=m_writing ? std::fwrite(p,1,bytes,m_file.get()) : std::fread(p,1,bytes,m_file.get());
        if (done!=bytes) throw std::runtime_error("incomplete KPSTATE1 record");
    }
public:
    Stream(size_t count,int frames,const char* capture,const char* replay) :
        m_count(std::uint32_t(count)),m_frames(std::uint32_t(frames)),m_rows(count) {
        static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559 && sizeof(Wire)==52);
        const std::uint32_t endian=1;
        if (*reinterpret_cast<const unsigned char*>(&endian)!=1 || !count || count!=m_count || frames<=0)
            throw std::runtime_error("invalid KPSTATE1 dimensions or endianness");
        if (bool(capture)==bool(replay)) throw std::runtime_error("specify exactly one KP_ATOM_CAPTURE or KP_ATOM_REPLAY");
        m_writing=capture!=nullptr;
        m_file=open(m_writing ? capture : replay,m_writing ? "wb" : "rb");
        char magic[]="KPSTATE1";
        std::array<std::uint32_t,2> shape{m_count,m_frames};
        transfer(magic,8); transfer(shape.data(),sizeof(shape));
        if (std::memcmp(magic,"KPSTATE1",8) || shape[0]!=m_count || shape[1]!=m_frames)
            throw std::runtime_error("incompatible KPSTATE1 header");
    }
    bool writing() const { return m_writing; }
    std::uint32_t index() const { return m_frame; }
    const std::vector<Wire>& rows() const { return m_rows; }
    template<class ReadWire> void next(ReadWire read) {
        if (m_frame>=m_frames) throw std::runtime_error("too many states");
        auto marker=m_frame;
        transfer(&marker,sizeof(marker));
        if (marker!=m_frame) throw std::runtime_error("frame order changed");
        if (m_writing) for (size_t i=0;i<m_rows.size();++i) m_rows[i]=read(i);
        transfer(m_rows.data(),m_rows.size()*sizeof(Wire));
        ++m_frame;
    }
    void finish() {
        if (m_frame!=m_frames) throw std::runtime_error("missing KPSTATE1 frames");
        if (!m_writing && (std::fgetc(m_file.get())!=EOF || std::ferror(m_file.get()))) throw std::runtime_error("invalid KPSTATE1 tail");
        if (std::fclose(m_file.release())!=0) throw std::runtime_error("failed to close KPSTATE1");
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
    Stream m_states;
    std::unique_ptr<Stream> m_readback;
    File m_clock{nullptr,&std::fclose};
    std::vector<State> m_decoded;
    Clock::time_point m_start;
    Errors m_errors;
    double m_restore=0;
public:
    Ledger(size_t n,int frames) :
        m_states(n,frames,std::getenv("KP_ATOM_CAPTURE"),std::getenv("KP_ATOM_REPLAY")),m_decoded(n) {
        if (const char* p=std::getenv("KP_ATOM_READBACK")) {
            if (m_states.writing()) throw std::runtime_error("readback requires replay");
            m_readback=std::make_unique<Stream>(n,frames,p,nullptr);
        }
        const char* path=std::getenv("KP_ATOM_CLOCK");
        if (!path) throw std::runtime_error("missing KP_ATOM_CLOCK");
        m_clock=open(path,"w");
        std::fputs("frame,restore_ms,step_ms,position_error_m,rotation_error,velocity_error_m_s,spin_error_rad_s\n",m_clock.get());
    }
    template<class ReadBody,class SetBody> void before(ReadBody read,SetBody set) {
        const auto frame=m_states.index();
        m_states.next([&](size_t i){return pack(read(i),frame,i);});
        m_errors={};
        if (m_states.writing()) return;
        const auto& rows=m_states.rows();
        for (size_t i=0; i<rows.size(); ++i) m_decoded[i]=unpack(rows[i],frame,i);
        const auto start=Clock::now();
        for (size_t i=0; i<rows.size(); ++i) set(i,m_decoded[i]);
        m_restore=milliseconds(start);
        const auto inspect=[&](size_t i) {
            const auto actual=read(i);
            const auto wire=pack(actual,frame,i);
            m_errors.observe(actual,m_decoded[i]);
            return wire;
        };
        if (m_readback) m_readback->next(inspect);
        else for (size_t i=0;i<rows.size();++i) inspect(i);
    }
    Clock::time_point start() { return m_start=Clock::now(); }
    void stop() {
        const double step=milliseconds(m_start);
        if (std::fprintf(m_clock.get(),"%u,%.9f,%.9f,%.12g,%.12g,%.12g,%.12g\n",unsigned(m_states.index()-1),
                         m_restore,step,m_errors.position,m_errors.rotation,m_errors.velocity,m_errors.spin)<0)
            throw std::runtime_error("failed writing step timer");
    }
    void finish() {
        m_states.finish();
        if (m_readback) m_readback->finish();
        if (std::fclose(m_clock.release())!=0) throw std::runtime_error("failed to close step timer");
    }
};
} // namespace atomstudy
