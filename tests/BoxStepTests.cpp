// Оракулы режима сравнения: свободный полёт и независимость одинаковых пар при упаковке в AVX2.
#include "Check.h"
#include "../src/dynamics/box_step/threads/ColorPass.h"
#include "../src/dynamics/box_step/threads/FloatEnvironment.h"
#include "../src/dynamics/box_step/graph/PacketOrder.h"
#include "../src/dynamics/box_step/contact/Recycle.h"
#include "../src/dynamics/box_step/solver/ContactConstraint.h"
#include <cstring>
#include <body/CompoundBodyBuilder.h>
#include <collision/narrowphase/HullClip.h>
#include <math/WorkerPool.h>
#include <world/World.h>
#include <cmath>

namespace {
using namespace kp;
World falling(int count, bool withFloor) {
    World world;
    world.realtime=world.box3d=true;
    world.soft.substeps=32, world.soft.contactHertz=240, world.soft.jointHertz=480;
    if (withFloor) world.addBody(Body::box({2,0.1,2},0,{0,-0.1,0}));
    Body b=Body::box({0.1,0.1,0.1},1000,{0,0.12,0});
    b.filter.group=1;
    b.linearMomentum={3,-4,1};
    b.angularMomentum={0.003,0.002,0};
    for (int i=0;i<count;++i) world.addBody(b);
    return world;
}
void flight() {
    auto world=falling(1,false);
    const auto initial=world.body(BodyId(0));
    const Real dt=Real(1)/60,h=dt/world.soft.substeps;
    world.step(dt);
    const auto& b=world.body(BodyId(0));
    const Vector3 p=initial.position+dt*initial.linearVelocity()+(0.5*dt*(dt+h))*world.gravity;
    CHECK((b.position-p).length()<1e-7,"свободный полёт, м %.9g",(b.position-p).length());
    CHECK((b.linearVelocity()-initial.linearVelocity()-dt*world.gravity).length()<2e-6,"импульс тяжести");
}
// Неподвижное тело разделяет подвижные группы. В нескольких полосах срабатывает отсечка.
void flightLanes(int count) {
    auto group=falling(0,false);
    std::vector<World> separate;
    for (int i=0;i<2*count+1;++i) {
        Body b=Body::box({0.1,0.1,0.1},i==count ? 0 : 1000,{Real(i)*40,0,0});
        if (i!=count) {
            b.linearMomentum={i%4==1 ? 3600.0 : 2.0*i,-3,1};
            b.angularMomentum={0.01*i,i%3==1 ? 5.0 : 0.0,-0.04};
        }
        group.addBody(b);
        separate.emplace_back(falling(0,false)).addBody(b);
    }
    for (int frame=0;frame<3;++frame) {
        group.step(Real(1)/60);
        for (int i=0;i<2*count+1;++i) {
            separate[i].step(Real(1)/60);
            const auto& a=group.body(BodyId(i));
            const auto& b=separate[i].body(BodyId(0));
            const auto p=a.orientation,q=b.orientation;
            CHECK((a.position-b.position).lengthSquare()==0 && p.w==q.w && p.x==q.x && p.y==q.y && p.z==q.z &&
                  (a.linearMomentum-b.linearMomentum).lengthSquare()==0 && (a.angularMomentum-b.angularMomentum).lengthSquare()==0,
                  "сдвиг тел, размер %d, кадр %d, тело %d",count,frame,i);
        }
    }
}

void stepAlignment() {
    struct alignas(64) Line { std::array<unsigned char,64> data; };
    const auto check=[] {
        StepArray<char> odd(19);
        StepArray<Line> lines(13);
        lines.front().data.fill(3);
        lines.back().data.fill(7);
        CHECK(reinterpret_cast<std::uintptr_t>(lines.data())%64==0 && lines.front().data[1]==3 &&
              lines.back().data[63]==7 && odd.size()==19,"память шага для записей по 64 байта");
    };
    check();
    const StepMemory step;
    check();
}
void independentPairs() {
    auto nine=falling(9,true), one=falling(1,true);
    for (int frame=0;frame<45;++frame) {
        one.step(Real(1)/60), nine.step(Real(1)/60);
        const auto& expected=one.body(BodyId(1));
        for (int i=1;i<=9;++i) {
            const auto& b=nine.body(BodyId(i));
            CHECK((b.position-expected.position).length()<1e-6,"упаковка, кадр %d, тело %d",frame,i);
            CHECK((b.linearVelocity()-expected.linearVelocity()).length()<1e-5,"скорость пачки, кадр %d",frame);
        }
    }
}
void distinctLanes(Real rollingArm) {
    auto group = falling(9,true);
    group.soft.rollingResistance = rollingArm;
    std::vector<World> separate;
    for (int i=0; i<9; ++i) {
        separate.emplace_back(falling(1,true));
        separate.back().soft.rollingResistance = rollingArm;
        Body& b = group.body(BodyId(i+1));
        b.position.y = 0.105 + 0.002*i;
        b.orientation = Quaternion::fromRotationVector({0.02*i,-0.015*i,0.03*i});
        b.restitution = 0.2;
        separate.back().body(BodyId(1)) = b;
    }
    for (int frame=0; frame<12; ++frame) {
        group.step(Real(1)/60);
        for (int i=0; i<9; ++i) {
            separate[i].step(Real(1)/60);
            const auto& b = group.body(BodyId(i+1));
            const auto& a = separate[i].body(BodyId(1));
            CHECK((b.position-a.position).length()<1e-6,"кадр %d, полоса %d, ошибка положения %.9g м",frame,i,double((b.position-a.position).length()));
            CHECK((b.angularVelocity()-a.angularVelocity()).length()<1e-4,"кадр %d, полоса %d, ошибка вращения %.9g рад/с",frame,i,double((b.angularVelocity()-a.angularVelocity()).length()));
        }
    }
}

// Нижнее тело в части пар неподвижно. Маски записи для двух сторон различны.
void mixedLanes(int count,bool wide,int longLane=-1) {
    auto group=falling(0,false);
    std::vector<World> singles;
    for (int i=0;i<count;++i) {
        auto& one=singles.emplace_back(falling(0,false));
        Body a=Body::box({0.12,0.1,0.12},i%3==0 ? 0 : 900,{Real(i),0,0});
        Body b=Body::box({0.1,0.1,0.1},1000,{Real(i),0.199,0});
        if (longLane>=0 && i!=longLane) b=Body::sphere(0.1,1000,{Real(i),0.199,0});
        b.linearMomentum={0.2*i,-1-i*0.5,0.03*i};
        b.angularMomentum={0.003*i,0.002,-0.001*i};
        if (i%2) std::swap(a,b);
        for (auto* world : {&group,&one}) {
            world->addBody(a);
            world->addBody(b);
        }
    }
    for (int frame=0;frame<4;++frame) {
        group.step(Real(1)/60);
        if (frame==0) {
            const auto& step=StepObserver::boxStep(group);
            if (longLane>=0) CHECK(step.solvedPoints()==count+3,"одна площадка из четырёх точек, полоса %d",longLane);
            // Пачки режутся по цветам: пары тел — цвет 0, пары с полом (i % 3 == 0) — цвет 22.
            const auto full=[](int n) { return n-(n%8<4 ? n%8 : 0); };
            const int floor=(count+2)/3;
            const int packed=wide ? full(count-floor)+full(floor) : 0;
            CHECK(step.solvedContacts()==count && step.wideContacts()==packed,
                  "пар %d, живых полос %d, ожидалось %d",count,step.wideContacts(),packed);
        }
        for (int i=0;i<count;++i) {
            singles[i].step(Real(1)/60);
            for (int side=0;side<2;++side) {
                const auto& a=group.body(BodyId(2*i+side));
                const auto& b=singles[i].body(BodyId(side));
                CHECK((a.linearMomentum-b.linearMomentum).lengthSquare()==0 &&
                      (a.angularMomentum-b.angularMomentum).lengthSquare()==0,
                      "разные импульсы, пар %d, кадр %d, пара %d, сторона %d",count,frame,i,side);
            }
        }
    }
}
void release() {
    auto w=falling(1,true);
    for (int i=0;i<30;++i) w.step(Real(1)/60);
    auto& b=w.body(BodyId(1));
    b.position.y+=1;
    b.linearMomentum={};
    w.gravity={};
    w.step(Real(1)/60);
    CHECK(b.linearMomentum.dot(b.linearMomentum)==0,"разомкнувшаяся пара получила импульс");
}

void changingSlots() {
    auto pair=falling(2,true), single=falling(1,true);
    const Real dt=Real(1)/60;
    for (int frame=0; frame<48; ++frame) {
        if (frame==12 || frame==31) pair.body(BodyId(1)).position.x+=6;
        if (frame==21 || frame==40) pair.body(BodyId(1)).position.x-=6;
        pair.step(dt);
        single.step(dt);
        const auto& actual=pair.body(BodyId(2));
        const auto& expected=single.body(BodyId(1));
        CHECK((actual.position-expected.position).lengthSquare()==0,
              "кадр %d, смена ячейки независимой пары изменила положение",frame);
        CHECK((actual.angularMomentum-expected.angularMomentum).lengthSquare()==0,
              "кадр %d, смена ячейки независимой пары изменила момент",frame);
    }
}

void scheduleChanges() {
    auto world=falling(2,true);
    world.gravity={};
    for (int i=1; i<=2; ++i) {
        auto& b=world.body(BodyId(i));
        b.position={Real(i==1 ? 0 : 5),0.1,0};
        b.linearMomentum={}, b.angularMomentum={};
    }
    const auto check=[&](int count, bool reused) {
        world.step(Real(1)/60);
        const auto& step=StepObserver::boxStep(world);
        CHECK(step.solvedContacts()==count && step.reusedSchedule()==reused,
              "площадок %d, повтор порядка %d",step.solvedContacts(),int(step.reusedSchedule()));
    };
    check(1,false);
    check(1,true);
    world.body(BodyId(0)).mass=Body::box({2,0.1,2},1000,{}).mass;
    check(1,false);
    check(1,true);
    world.body(BodyId(1)).position.x=8;
    world.body(BodyId(2)).position.x=0;
    check(1,false);
    check(1,true);
    world.body(BodyId(2)).position.x=5;
    check(0,false);
    check(0,true);
}

bool samePoints(const ContactPair& a, const ContactPair& b) {
    if (a.distance!=b.distance || a.recycledIndex!=b.recycledIndex || a.manifold.count!=b.manifold.count) return false;
    static_assert(sizeof(Vector3)==3*sizeof(Real));
    for (int i=0; i<a.manifold.count; ++i) {
        const auto& p=a.manifold.points[i]; const auto& q=b.manifold.points[i];
        if (p.id!=q.id || std::memcmp(&p.separation,&q.separation,sizeof(Real)) ||
            std::memcmp(&p.onA,&q.onA,sizeof(Vector3)) || std::memcmp(&p.onB,&q.onB,sizeof(Vector3))) return false;
    }
    return true;
}

// Два слоя на общей опоре, пустые зазоры 30 мм, упругие удары и быстрые
// тела у края. Вторая неподвижная форма заставляет CCD пройти по дереву.
World twoLayers() {
    auto world=falling(0,false);
    world.soft.substeps=4;
    world.soft.contactHertz=30;
    world.addBody(Body::box({4,0.01,4},0,{0,-0.01,0}));
    world.addBody(Body::box({1,1,1},0,{0,-3,0}));
    for (int i=0;i<323;++i) {
        for (int layer=0;layer<2;++layer) {
            auto b=Body::box({0.1,0.1,0.1},1000,{0.23*(i%19-9),0.099+0.199*layer,0.23*(i/19-8)});
            b.restitution=0.4;
            b.linearMomentum={0.01*i,-Real(i%7),0};
            if (i<19) b.position.y+=0.4, b.linearMomentum.y=-80/b.mass.inverseMass;
            world.addBody(b);
        }
    }
    return world;
}

bool sameFrame(const World& one,const World& many) {
    if (one.bodies().size()!=many.bodies().size()) return false;
    const auto& left=StepObserver::contactPairs(one);
    const auto& right=StepObserver::contactPairs(many);
    if (left.size()!=right.size()) return false;
    for (size_t i=0;i<left.size();++i) {
        const auto& a=left[i]; const auto& b=right[i];
        if (a.a!=b.a || a.b!=b.b || a.partA!=b.partA || a.partB!=b.partB || !samePoints(a,b)) return false;
    }
    const auto same=[](const auto& a,const auto& b) { return !std::memcmp(&a,&b,sizeof(a)); };
    for (size_t i=0;i<one.bodies().size();++i) {
        const auto& a=one.bodies()[i]; const auto& b=many.bodies()[i];
        if (!same(a.position,b.position) || !same(a.orientation,b.orientation) ||
            !same(a.linearMomentum,b.linearMomentum) || !same(a.angularMomentum,b.angularMomentum) ||
            !same(a.linearVelocity(),b.linearVelocity()) || !same(a.angularVelocity(),b.angularVelocity())) return false;
    }
    return StepObserver::boxStep(one).recycledEmpty()==StepObserver::boxStep(many).recycledEmpty();
}

// Больше восьми подшагов в одном задании. Наблюдатель
// видит каждую стадию в вызывающем потоке, даже когда решатель работает по цветам.
void observedFrame() {
    struct Watch : StepObserver {
        std::thread::id caller=std::this_thread::get_id();
        int count=0;
        void after(StepStage,const World&) override {
            CHECK(std::this_thread::get_id()==caller,"наблюдатель вызван из потока пула");
            ++count;
        }
    } watch;
    auto one=twoLayers();
    one.soft.substeps=17;
    auto grouped=one, observed=one;
    observed.observer=&watch;
    WorkerPool::shared().resize(1);
    one.step(Real(1)/60);
    WorkerPool::shared().resize(4);
    grouped.step(Real(1)/60);
    observed.step(Real(1)/60);
    CHECK(sameFrame(one,grouped) && sameFrame(one,observed),"разошлись проходы при 17 подшагах");
    CHECK(watch.count==3+5*17,"стадий %d",watch.count);
}

// Без контактов сдвиг разбивается отдельно. Статические тела сдвигают
// границы восьмёрок, часть скоростей достигает ограничения 400 м/с.
void parallelFlight() {
    auto one=falling(0,false);
    one.soft.substeps=2;
    for (int i=0;i<2051;++i) {
        Body b=Body::box({0.1,0.1,0.1},i%97 ? 1000 : 0,{Real(i)*20,0,0});
        if (!b.isStatic()) {
            b.linearMomentum={i%4==1 ? 3600.0 : 2.0*i,-3,1};
            b.angularMomentum={0.01*i,i%3==1 ? 5.0 : 0.0,-0.04};
        }
        one.addBody(b);
    }
    auto many=one;
    WorkerPool::shared().resize(1);
    one.step(Real(1)/60);
    WorkerPool::shared().resize(4);
    many.step(Real(1)/60);
    CHECK(sameFrame(one,many),"разошёлся сдвиг тел без контактов");
}

void workerNumbers() {
    WorkerPool pool(4);
    const auto caller=std::this_thread::get_id();
    std::array<std::atomic<int>,4> visits{};
    std::atomic<int> errors{0};
    for (int round=0;round<32;++round) pool.runWorkers([&](int i,int n) {
        if (n!=4 || i<0 || i>=4 || ((i==0)!=(std::this_thread::get_id()==caller))) { ++errors; return; }
        ++visits[i];
        pool.runWorkers([&](int j,int count) { if (j || count!=1) ++errors; });
        pool.run(3,[&](size_t) { ++visits[i]; });
    });
    CHECK(!errors,"нарушены номера участников или вложенный вызов");
    for (auto& count:visits) CHECK(count==128,"повтор или пропуск задания");
}

void stageOwnership() {
    using namespace kp::boxstep;
    const std::vector<ColorStage> colors{{1,0},{18,4},{35,0},{292,4}};
    std::array<std::atomic<int>,292> hits{};
    std::atomic<int> errors{0};
    runSolver([&](ColorPass round) {
        for (int pass=0;pass<300;++pass) {
            const auto check=[&](size_t begin,size_t end) {
                for (size_t i=begin;i<end;++i) if (hits[i]++!=pass) ++errors;
            };
            round.contacts(Pass(pass%4),colors,hits.size(),check);
            if (hits.back()!=pass+1) ++errors;
        }
    });
    for (const auto& count:hits) if (count!=300) ++errors;
    CHECK(!errors,"потеря, дублирование или перестановка блоков");
}

// Оракул — перебор всех пар по раздутым брускам листьев: пара есть тогда и только тогда, когда бруски
// пересекаются, как у b3UpdateBroadPhasePairs. И ни одна пара в досягаемости без запаса не потеряна.
// После отметки перемещения меняем позу ещё раз, как при внешнем редактировании.
void movedBranches() {
    using namespace kp::boxstep;
    ShapeTree tree;
    const Real reach=kSpeculation+kContactDistance;
    std::vector<Body> bodies(513,Body::box({0.1,0.1,0.1},1000,{}));
    const auto oracle=[&] {
        std::vector<ShapeTree::Pair> all;
        for (int i=0;i<int(bodies.size());++i) for (int j=i+1;j<int(bodies.size());++j)
            if (overlapping(tree.box(i),tree.box(j))) all.emplace_back(i,j);
        return all;
    };
    const auto lost=[&] {
        int count=0;
        for (int i=0;i<int(bodies.size());++i) for (int j=i+1;j<int(bodies.size());++j)
            if (overlapping(shapeBounds(bodies[i],reach),shapeBounds(bodies[j],reach)) &&
                !std::binary_search(tree.pairs().begin(),tree.pairs().end(),ShapeTree::Pair{i,j})) ++count;
        return count;
    };
    for (int i=0;i<513;++i) bodies[i].position=0.27*Vector3{Real(i%9),Real(i/9%8),Real(i/72)};
    std::vector<ShapeTree::Pair> owners;
    for (int i=0;i<513;++i) owners.emplace_back(i,0);
    tree.reset(bodies,owners);
    unsigned seed=63;
    for (int frame=0;frame<32;++frame) {
        const bool parallel=frame%3!=1;
        tree.begin(parallel);
        for (auto& b:bodies) {
            seed=1664525u*seed+1013904223u;
            if (frame && seed%7<3) b.position.x+=seed%2 ? 0.053 : -0.053;
        }
        const auto move=[&](size_t i) {
            auto& b=bodies[i];
            tree.markMotion(int(i),b.pose(),b.boundingRadius());
            if ((i+frame)%17==0) b.position.z+=0.08;
            tree.update(int(i),b);
        };
        if (parallel) WorkerPool::shared().run(bodies.size(),move);
        else for (size_t i=0;i<bodies.size();++i) move(i);
        tree.findPairs(nullptr);
        CHECK(tree.pairs()==oracle(),"пары дерева не равны перебору брусков, кадр %d",frame);
        CHECK(!lost(),"потеряна пара в досягаемости, кадр %d",frame);
        tree.rebuild();
    }
}

void parallelFrame() {
    auto& pool=WorkerPool::shared();
    const int previous=pool.threads();
    auto one=twoLayers(), many=one;
    std::array<World,2> overlap{one,one};
    WorkerPool callers(2);
    for (int frame=0;frame<5;++frame) {
        pool.resize(1);
        one.step(Real(1)/60);
        pool.resize(4);
        many.step(Real(1)/60);
        CHECK(sameFrame(one,many),"разошлись пары, позы или скорости при 1 и 4 потоках на кадре %d",frame);
        callers.run(overlap.size(),[&](size_t i) { overlap[i].step(Real(1)/60); });
        for (const auto& world:overlap) CHECK(sameFrame(one,world),"одновременные шаги двух миров, кадр %d",frame);
        if (frame==0) CHECK(many.bodies()[2].position.y>0,"быстрое тело прошло сквозь пол");
    }
    stageOwnership();
    movedBranches();
    observedFrame();
    parallelFlight();
    pool.resize(previous);
}

// Общая опора, два больших цвета, остатки в пачке и насыщение всех
// двадцати цветов пар с двумя массами. Считаем записи в каждом диапазоне.
void colorStages(int hubEnd) {
    using namespace kp::boxstep;
    StepArray<BodySolverData> bodies(650);
    for (size_t i=1;i<bodies.size();++i) bodies[i].dynamic=true, bodies[i].invMass=1;
    PairList list;
    const auto add=[&](int a,int b) {
        auto& c=list.contacts.emplace_back();
        c.a=a, c.b=b, c.memorySlot=int(list.contacts.size()-1);
    };
    for (int i=1;i<=323;++i) { add(0,i); add(i,i+323); }
    for (int i=2;i<hubEnd;++i) add(1,i);
    ContactSchedule graph;
    std::vector<ContactMemory> memories(list.contacts.size());
    updateSchedule(graph,list,bodies,memories);
    CHECK(!graph.scalarStages.empty(),"не образовались скалярные цвета");
    // Пачки режутся по цветам, как у Box3D: 323 пары с полом и 323 пары тел дают серии из 16 пачек
    // при любом числе рёбер ступицы, а переполнение ступицы идёт отдельным последовательным участком.
    CHECK(!graph.packetStages.empty(),"нет параллельной серии, конец %d",hubEnd);
    // Изоляция полос: подвижное тело входит в пачку не больше одного раза, иначе сбор и запись
    // скоростей восьми полос теряют импульс одной из них.
    for (const auto& batch:graph.batches) {
        if (batch.packet<0) continue;
        std::vector<int> lanes(bodies.size());
        for (int k=0;k<batch.count;++k) {
            const auto& c=list.contacts[batch.contact[k]];
            for (int b:{c.a,c.b}) if (bodies[b].invMass>0) ++lanes[b];
        }
        CHECK(*std::max_element(lanes.begin(),lanes.end())<=1,"тело дважды в пачке цвета %d",batch.color);
    }
    for (bool wide:{false,true}) {
        const auto& stages=wide ? graph.packetStages : graph.scalarStages;
        if (stages.empty()) continue;
        size_t begin=0;
        for (const auto& stage:stages) {
            std::vector<int> writers(bodies.size());
            for (size_t i=begin;stage.grain && i<stage.end;++i) {
                const int count=wide ? graph.batches[i].count : 1;
                for (int k=0;k<count;++k) {
                    const auto& c=list.contacts[wide ? graph.batches[i].contact[k] : graph.scalarOrder[i]];
                    CHECK(memories[c.memorySlot].color!=23,"переполнение попало в параллельный проход");
                    for (int b:{c.a,c.b}) if (b) ++writers[b];
                }
            }
            CHECK(*std::max_element(writers.begin(),writers.end())<=1,"повторная запись в цвете");
            begin=stage.end;
        }
        CHECK(begin==(wide ? graph.batches.size() : graph.scalarOrder.size()),"потерян хвост прохода");
    }
}

// Острова: 30 колонн по три куба на полу, цепь из 600 тел (больше kIslandContacts площадок) и колонна,
// которой касается ведомое тело. Цепь и колонна с ведомым телом решаются общими стадиями, остальное —
// группами островов: каждая площадка ровно в одной пачке, тело пишет одна группа, полосы пачки не делят тел.
void islandGroups() {
    using namespace kp::boxstep;
    StepArray<BodySolverData> bodies(1+30*3+600+4);
    for (size_t i=1;i<bodies.size();++i) bodies[i].dynamic=bodies[i].moving=true, bodies[i].invMass=1;
    const int driven=int(bodies.size()-1);
    bodies[size_t(driven)].dynamic=false, bodies[size_t(driven)].invMass=0;
    PairList list;
    const auto add=[&](int a,int b) {
        auto& c=list.contacts.emplace_back();
        c.a=a, c.b=b, c.memorySlot=int(list.contacts.size()-1);
    };
    for (int k=0;k<31;++k) {
        const int base=k<30 ? 1+3*k : 1+90+600;
        add(0,base), add(base,base+1), add(base+1,base+2);
    }
    add(driven,1+90+600+2);
    for (int i=0;i<599;++i) add(91+i,92+i);
    ContactSchedule graph;
    std::vector<ContactMemory> memories(list.contacts.size());
    updateSchedule(graph,list,bodies,memories,true);
    std::vector<int> seen(list.contacts.size()), owner(bodies.size(),-1);
    for (size_t g=0;g<graph.islands.size();++g)
        for (size_t i=g ? graph.islands[g-1].bodyEnd : 0;i<graph.islands[g].bodyEnd;++i) {
            const int b=graph.islandBodies[i];
            CHECK(owner[size_t(b)]<0,"тело %d в двух группах",b);
            owner[size_t(b)]=int(g);
        }
    for (int b=91;b<691;++b) CHECK(owner[size_t(b)]<0,"тело цепи %d попало в остров",b);
    for (int b=691;b<694;++b) CHECK(owner[size_t(b)]<0,"колонна с ведомым телом попала в остров, тело %d",b);
    for (int b=1;b<91;++b) CHECK(owner[size_t(b)]>=0,"тело колонны %d не в острове",b);
    size_t group=0;
    for (size_t k=0;k<graph.batches.size();++k) {
        while (group<graph.islands.size() && k>=graph.islands[group].batchEnd) ++group;
        const int expected=k<graph.sharedBatches ? -1 : int(group);
        std::vector<int> lanes(bodies.size());
        for (int j=0;j<graph.batches[k].count;++j) {
            const int id=graph.batches[k].contact[size_t(j)];
            ++seen[size_t(id)];
            for (int b:{list.contacts[size_t(id)].a,list.contacts[size_t(id)].b}) if (bodies[size_t(b)].invMass>0) {
                CHECK(owner[size_t(b)]==expected,"площадка %d решается не своей группой",id);
                CHECK(graph.batches[k].packet<0 || ++lanes[size_t(b)]==1,"тело %d дважды в пачке",b);
            }
        }
    }
    CHECK(std::count(seen.begin(),seen.end(),1)==int(seen.size()),"площадка потеряна или повторена");
    CHECK(graph.islands.size()>1 && graph.islands.size()<30,"групп %d: острова не сгруппированы",int(graph.islands.size()));
}

void colorThreshold(int count) {
    using namespace kp::boxstep;
    StepArray<BodySolverData> bodies(count+1);
    PairList list;
    for (int i=0;i<count;++i) {
        bodies[i+1].dynamic=true;
        bodies[i+1].invMass=1;
        auto& c=list.contacts.emplace_back();
        c.a=0, c.b=i+1, c.memorySlot=i;
    }
    ContactSchedule graph;
    std::vector<ContactMemory> memories(count);
    updateSchedule(graph,list,bodies,memories);
    CHECK(graph.packetStages.size()==size_t(count>15*8),"порог 16 пачек, %d контактов",count);
}

void observedGaps() {
    std::vector<Body> bodies{Body::box({1,1,1},1000,{}),Body::box({1,1,1},1000,{})};
    ContactMemory c;
    c.key={0,1,0,0}; c.count=2; c.features={19,13};
    ContactPair fresh; fresh.manifold.normal={0,1,0};
    boxstep::RecycledContacts::remember(c.anchors,bodies[0],bodies[1],fresh);
    c.anchors.a[1]=c.anchors.b[1]={0.25,0.125,0.1875};
    c.anchors.gap={0x1p-10f,0x1p-11f};
    bodies[1].position.y=0x1p-44;
    bodies[0].orientation=Quaternion::fromRotationVector({0.001,0.003,0});
    bodies[1].orientation=Quaternion::fromRotationVector({0.002,-0.002,0});
    const std::vector<ContactMemory> old{c};
    const std::vector<Vector3> extents(2,Vector3{1,1,1});
    boxstep::RecycledContacts reader(old,bodies,extents);
    RecycledContactGaps gaps;
    gaps.begin(bodies,1);
    std::vector<ContactPair> delayed(1);
    ContactPair eager;
    CHECK(reader.recover(0,c.key,eager,nullptr) && reader.recover(0,c.key,delayed[0],&gaps.at(0)),
          "перенос при малом относительном повороте");
    bodies[1].position.y+=10;
    auto copy=gaps;
    auto copiedPairs=delayed;
    ContactMemory added; added.key={0,0,0,0};
    const std::vector<ContactMemory> reordered{added,c};
    gaps.observe(reordered,delayed);
    copy.observe(old,copiedPairs);
    CHECK(samePoints(eager,delayed[0]) && samePoints(eager,copiedPairs[0]),"мировые точки после сдвига и перестановки слотов");
    CHECK(eager.manifold.points[0].separation==0x1p-10+0x1p-44 &&
          Real(float(eager.manifold.points[0].separation))!=eager.manifold.points[0].separation,
          "зазор для прибора в метрах сохраняет младшие биты double");
}

void directPairOutput() {
    BoxStep step;
    SoftStep settings;
    const Real h=Real(1)/60;
    std::vector<ContactPair> pairs;
    std::vector<Body> bodies{Body::box({1,0.1,1},0,{0,-0.1,0}),Body::box({0.1,0.1,0.1},1000,{0,0.1,0})};
    step.run(bodies,{}, {},h,settings,pairs,{});
    step.run(bodies,{}, {},h,settings,pairs,{});
    CHECK(pairs.size()==1 && pairs[0].recycledIndex==0 && pairs[0].manifold.count==4,
          "прямой вызов вернул заполненную перенесённую площадку");
    int atPairs=-1;
    step.run(bodies,{}, {},h,settings,pairs,[&](StepStage phase) {
        if (phase==StepStage::Pairs && !pairs.empty()) atPairs=pairs[0].manifold.count;
    });
    CHECK(atPairs==4,"прямой наблюдатель получил %d точек при поиске",atPairs);
}

void thinWall() {
    const auto throwBall = [](Real speed, bool filtered) {
        World w;
        w.gravity = {};
        w.realtime = w.box3d = true;
        auto wall = Body::box({2,0.01,2},0,{0,0,0});
        auto ball = Body::sphere(0.05,1000,{0,1,0});
        ball.linearMomentum.y = speed/ball.mass.inverseMass;
        if (filtered) wall.filter.group = ball.filter.group = 1;
        w.addBody(wall);
        w.addBody(ball);
        w.step(Real(1)/60);
        return w.body(BodyId(1)).position.y;
    };
    const Real hit = throwBall(-120,false);
    CHECK(hit > 0.05 && hit < 0.065,"удар шара о плиту, y=%.6f м",double(hit));
    CHECK(throwBall(120,false) > 2.99,"шар, уходящий от плиты");
    CHECK(throwBall(-120,true) < -0.99,"фильтр непрерывного удара");
}

void wholeFace() {
    const Body floor = Body::box({2,0.1,2},0,{0,-0.1,0});
    Body block = Body::box({0.2,0.1,0.15},1000,{0,0.132,0});
    block.orientation = Quaternion::fromRotationVector({0,0,0.15});
    const auto pair = examineIncidentPair(floor,block,0.02,kOnBoundary,nullptr,0.02);
    CHECK(pair && pair->manifold.count==4,"четыре вершины наклонной грани");
    if (!pair) return;
    Real low=1,high=-1;
    for (const auto& p : pair->manifold.points) {
        low=std::min(low,p.separation);
        high=std::max(high,p.separation);
    }
    CHECK(low<0.02 && high>0.04,"часть грани внутри полосы, зазоры %.9g и %.9g м",double(low),double(high));
}

// Две параллельные грани. Путь до ближайшей точки и зазор SAT одинаковы в обоих порядках.
void speculativeBand() {
    const auto a = Body::box({0.1,0.1,0.1},1000,{});
    for (Real gap : {-0.009, -0.005, 0.0, 0.01999, 0.02001, 0.02009, 0.02011}) {
        const auto b = Body::box({0.1,0.1,0.1},1000,{0.2+gap,0,0});
        for (bool swap : {false,true}) {
            FarBound far;
            const auto pair = examineIncidentPair(swap ? b : a,swap ? a : b,0.02,kOnBoundary,&far,0.02);
            if (gap > 0.02+kContactDistance) {
                CHECK(!pair && far.distance > 0.02+kContactDistance, "зазор %.8g м за полосой",gap);
                continue;
            }
            CHECK(pair && pair->manifold.count == 4, "зазор %.8g м, ожидалось четыре точки",gap);
            if (!pair) continue;
            const auto& patch = pair->manifold;
            CHECK_NEAR(patch.normal.x, swap ? -1 : 1, 1e-12);
            for (const auto& point : patch.points) {
                CHECK_NEAR(point.separation, gap, 1e-12);
                CHECK_NEAR((point.onB-point.onA).dot(patch.normal), gap, 1e-12);
            }
        }
    }
}

void cachedAxis() {
    const Body a=Body::box({0.1,0.1,0.1},780,{});
    auto b=Body::box({0.1,0.1,0.1},780,{0.199,0,0});
    BoxAxisCache cache;
    const auto next=[&]() { return examineIncidentPair(a,b,0.02,kOnBoundary,nullptr,0.02,&cache); };
    const auto initial=next();
    CHECK(initial && initial->manifold.count==4 && cache.valid(),"первый контакт по x");
    b.position={0,0.199,0};
    const auto turned=next();
    CHECK(turned && turned->manifold.count==4 && turned->manifold.normal.y>0.999,"старая ось уступает новой по y");
    b.position.y=0.221;
    CHECK(!next(),"свежие опоры за границей");
    b.position={0,0,0.195};
    cache={BoxAxisCache::Kind::EdgePair,999,999};
    const auto changed=next();
    CHECK(changed && changed->manifold.normal.z>0.999,"смена списка рёбер");
}

void finiteFeatures() {
    const Body a = Body::box({0.1,0.1,0.1},1000,{});
    Body b = Body::box({0.1,0.1,0.1},1000,{0.205,0.206,0});
    const auto count = [&] {
        const auto p = examineIncidentPair(a,b,0.02,kOnBoundary,nullptr,0.02);
        return p ? p->manifold.count : 0;
    };
    CHECK(count()==0,"пустые многоугольники в полосе дали контакт");
    b.position.x=0.18;
    CHECK(count()==4,"перекрывающиеся грани с зазором 6 мм");
    Vector3 onA,onB;
    const auto edges = [&](Real x, Real y) {
        return clip::closestWithinEdges({},{1,0,0},{x,y,0.006},{0,1,0},onA,onB);
    };
    CHECK(edges(0.4,-0.7) && (onA-Vector3{0.4,0,0}).length()<1e-12 &&
          (onB-Vector3{0.4,0,0.006}).length()<1e-12,"общая нормаль конечных рёбер");
    CHECK(edges(1,-1),"контакт концов рёбер");
    CHECK(!edges(1.001,-0.7) && !edges(0.4,0.001),"проекция за одним из концов");
    CHECK(!clip::closestWithinEdges({},{1,0,0},{0,0,0.006},{-1,0,0},onA,onB),"параллельные рёбра");
}

void emptyContactLifetime() {
    std::vector<Body> bodies{Body::box({0.1,0.1,0.1},0,{}),Body::box({0.1,0.1,0.1},1000,{0.23,0,0})};
    ShapePairSearch search;
    EmptyPairMemory memory;
    std::vector<ContactPair> pairs;
    const auto rows = [&] {
        search.collect(bodies,{}, {},kOnBoundary,pairs,&memory);
        return pairs.empty() ? 0 : pairs.front().manifold.count;
    };
    CHECK(rows()==0 && memory.recovered()==0,"исходный зазор 30 мм");
    bodies[1].position.x=0.215;
    CHECK(rows()==0 && memory.recovered()==1,"перенос пустой пары после хода 15 мм");
    bodies[1].position.x=0.209;
    CHECK(rows()==4 && memory.recovered()==0,"свежая грань после суммарного хода 21 мм");
    bodies[1].position.x=0.23;
    CHECK(rows()==0,"повторный зазор 30 мм");
    bodies[1].placed=true;
    bodies[1].placement.position.x=-0.02;
    CHECK(rows()==4,"изменилось размещение формы при неподвижном теле");
    bodies[1].placed=false;
    CHECK(rows()==0,"форма вернулась в исходное положение");
    bodies[0].filter.group=bodies[1].filter.group=1;
    CHECK(rows()==0 && memory.recovered()==0,"пара выключена фильтром");
    bodies[1].filter.group=0;
    bodies[1].position.x=0.215;
    CHECK(rows()==4,"у вновь разрешённой пары нет прежнего пустого контакта");
}

void rotatingSweep() {
    std::vector<Body> bodies{Body::box({2,0.02,2},0,{0,0,0}),
        CompoundBodyBuilder::compound({Body::sphere(0.08,1000,{-0.6,0.36,0}),
                                       Body::sphere(0.08,1000,{0.6,0.36,0})})};
    ShapePairSearch geometry;
    std::vector<ContactPair> contacts;
    geometry.collect(bodies,{}, {},kOnBoundary,contacts);
    const Quaternion q = Quaternion::fromRotationVector({0,0,1.4});
    const Real t = geometry.sweepFraction(1,bodies,{},q);
    CHECK(t>0.2 && t<0.5,"время удара вращающейся смещённой части %.6f",double(t));
    bodies[0].drivenVelocity.x = 1;
    geometry.collect(bodies,{}, {},kOnBoundary,contacts);
    CHECK(geometry.sweepFraction(1,bodies,{},q)==1,"кинематическая опора в непрерывной фазе");
}

void sweepMiddle() {
    // Оба конца траектории выше грани. При повороте на пол-оборота одна сфера проходит через неё.
    std::vector<Body> bodies{Body::box({2,0.02,2},0,{}),
        CompoundBodyBuilder::compound({Body::sphere(0.08,1000,{-0.6,0.36,0}),
                                       Body::sphere(0.08,1000,{0.6,0.36,0})})};
    ShapePairSearch geometry;
    std::vector<ContactPair> pairs;
    const auto fraction = [&] {
        geometry.collect(bodies,{}, {},kOnBoundary,pairs);
        return geometry.sweepFraction(1,bodies,{},Quaternion{0,0,0,1});
    };
    const Real hit = fraction();
    CHECK(hit>0 && hit<0.5,"удар на дуге между концами хорды");
    bodies.push_back(Body::box({0.1,0.1,0.1},0,{50,50,50}));
    CHECK(fraction()==hit,"одиночная опора и общее дерево дают одну долю");
    bodies.pop_back();
    bodies[0].position.y=-1;
    CHECK(fraction()==1,"свободный поворот выше опоры");
    bodies[0].position={5,0,0};
    CHECK(fraction()==1,"свободный поворот сбоку от опоры");
    bodies[0].position={};
    bodies[0].filter.group=bodies[1].filter.group=1;
    CHECK(fraction()==1,"отключённая пара у единственной опоры");
}

void fastContactLifetime() {
    struct Watch : StepObserver {
        void after(StepStage stage, const World& world) override {
            if (stage==StepStage::Pairs && !contactPairs(world).empty()) index=contactPairs(world).front().recycledIndex;
        }
        int index=-2;
    } watch;
    World w;
    w.box3d=w.realtime=true;
    w.gravity={};
    w.observer=&watch;
    w.addBody(Body::box({2,0.1,2},0,{0,-0.1,0}));
    auto plate=Body::box({0.15,0.005,0.1},1000,{0,0.007,0});
    plate.linearMomentum={1/plate.mass.inverseMass,0,0}; // 1 м/с, за кадр 16,7 мм
    const auto id=w.addBody(plate);
    w.step(Real(1)/60);
    w.step(Real(1)/60);
    CHECK(watch.index==-1,"быстрая тонкая форма перенесла старую грань");
    w.body(id).linearMomentum={};
    w.step(Real(1)/60);
    w.step(Real(1)/60);
    CHECK(watch.index>=0,"прекратившая ход форма не вернулась к переносу");
}

void packetDependencies() {
    constexpr int n = 24;
    std::vector<boxstep::Batch> batches;
    boxstep::PacketOrder order(n,batches);
    std::array<std::vector<int>, n> expected, actual;
    std::vector<std::pair<int,int>> ends;
    for (int i = 0; i < 320; ++i) {
        const int a = (i * 7 + i / n) % n;
        const int b = (i % 3 == 0) ? -1 : (a + 1 + i % (n - 1)) % n;
        ends.push_back({a,b});
        order.insert(i,a,b);
        expected[a].push_back(i);
        if (b >= 0) expected[b].push_back(i);
    }
    int full = 0;
    for (const auto& batch : batches) {
        std::array<bool,n> touched{};
        full += batch.count == 8;
        for (int k = 0; k < batch.count; ++k) {
            const int id = batch.contact[k];
            for (int b : {ends[id].first, ends[id].second}) if (b >= 0) {
                CHECK(!touched[b], "две записи скорости одного тела в пачке");
                touched[b] = true;
                actual[b].push_back(id);
            }
        }
    }
    CHECK(full > 0 && actual == expected, "порядок всех импульсов каждого тела");
}

void floatControls() {
    using namespace kp::boxstep;
    const FloatControl caller = FloatControl::read();
    for (const FloatControl requested : {caller,caller.flush()}) {
        const ScopedFloatControl outer(requested);
        auto world = falling(1,false);
        const auto saved = FloatControl::read();
        const auto flushBits = FloatControl{}.flush().control;
        bool visited = false;
        StageObserver probe = [&](StepStage) {
            visited = true;
            CHECK((FloatControl::read().control & flushBits) ==
                  (requested.control & flushBits), "наблюдатель увидел чужой режим float");
            throw 7;
        };
        try {
            const ScopedFloatControl control(requested.flush());
            control.external(probe)(StepStage::Contacts);
        } catch (int code) { CHECK(code == 7, "исключение наблюдателя"); }
        CHECK(visited && FloatControl::read().control == saved.control,"восстановление после исключения");
        const auto before = FloatControl::read();
        world.step(Real(1)/60);
        const auto after = FloatControl::read();
        CHECK((before.control & ~std::uint64_t(0x3f)) == (after.control & ~std::uint64_t(0x3f)),"режим float после шага");
    }
}

// Один составной объект касается нескольких. Порядок (A,B,p,q) не совпадает
// с порядком листьев (A,p,B,q). Меняются ширина списка и число частей.
void partOrder() {
    const auto pairOfSpheres = [](Real x) {
        return CompoundBodyBuilder::compound({Body::sphere(0.1,500,{x,-0.11,0}),
                                              Body::sphere(0.1,500,{x, 0.11,0})});
    };
    std::vector<Body> bodies{pairOfSpheres(0),pairOfSpheres(0.15),pairOfSpheres(-0.15)};
    ShapePairSearch search;
    std::vector<ContactPair> pairs;
    for (int i=0; i<3; ++i) {
        search.collect(bodies,{}, {},kOnBoundary,pairs);
        std::vector<PairFinder::Key> keys;
        for (const auto& p : pairs) keys.push_back({p.a,p.b,p.partA,p.partB});
        CHECK(std::is_sorted(keys.begin(),keys.end()),"порядок пар на шаге %d",i);
        CHECK(std::adjacent_find(keys.begin(),keys.end())==keys.end(),"повтор пары на шаге %d",i);
        if (!i) CHECK(keys.size()>=4,"должны встретиться части обоих соседей");
        if (!i) bodies[2]=Body::sphere(0.13,400,{-0.15,0,0});
        else bodies.pop_back();
    }
}

void shapeCandidates() {
    const Body part = Body::box({0.09,0.12,0.15},750,{0.32,0.07,0});
    std::vector<Body> bodies{CompoundBodyBuilder::compound({part, Body::sphere(0.11,750,{-0.22,0,0})}),
                             Body::box({0.18,0.12,0.15},0,{0.58,0,0}), Body::sphere(0.08,500,{-0.41,0,0})};
    auto round = std::make_shared<Sphere>(0.08);
    bodies[2].shape = round;
    ShapePairSearch search;
    std::vector<ContactPair> seen;
    for (int frame=0; frame<20; ++frame) {
        bodies[0].orientation = Quaternion::fromRotationVector({0,0.035*frame,0.015*frame});
        bodies[0].position.z = -0.008*frame;
        bodies[0].filter.group = frame >= 5 && frame < 10 ? 1 : 0;
        bodies[2].filter.group = 1;
        if (frame==13) round->radius = 0.28;
        if (frame==16) bodies[1] = Body::sphere(0.19,600,{0.36,0.03,-0.15});
        search.collect(bodies,{}, {},kOnBoundary,seen);
        std::vector<PairFinder::Key> expected, actual;
        for (int a=0; a<int(bodies.size()); ++a) for (int b=a+1; b<int(bodies.size()); ++b) {
            if (!touches(bodies[a].filter,bodies[b].filter)) continue;
            for (int i=0; i<bodies[a].partCount(); ++i) for (int j=0; j<bodies[b].partCount(); ++j)
                if (examineIncidentPair(bodies[a].part(i),bodies[b].part(j),0.02,kOnBoundary,nullptr,0.02))
                    expected.push_back({a,b,i,j});
        }
        for (const auto& p : seen) actual.push_back({p.a,p.b,p.partA,p.partB});
        CHECK(actual==expected,"дерево частей и полный перебор, кадр %d",frame);
    }
}

}
void boxStepTests() {
    stepAlignment(); flight(); independentPairs(); distinctLanes(0); distinctLanes(0.003);
    for (int count : {0,7,8,9,16}) flightLanes(count);
    auto group=falling(8,true);
    group.step(Real(1)/60);
    const bool wide=StepObserver::boxStep(group).wideContacts()==8;
    for (int count : {3,4,5,6,7,8,9,12,15,16}) mixedLanes(count,wide);
    for (int lane=0;lane<4;++lane) mixedLanes(4,wide,lane);
    release(); changingSlots(); scheduleChanges(); observedGaps(); directPairOutput(); floatControls();
    thinWall(); wholeFace(); speculativeBand(); cachedAxis(); finiteFeatures(); emptyContactLifetime(); rotatingSweep(); sweepMiddle(); fastContactLifetime();
    packetDependencies(); partOrder(); shapeCandidates(); colorStages(30); colorStages(300);
    colorThreshold(120); colorThreshold(121); colorThreshold(128); islandGroups();
}

void boxStepParallelTests() {
    workerNumbers();
    parallelFrame();
}
