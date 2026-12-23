#pragma once
// Остров для точного решателя: тела — узлы, касания — рёбра, и какие точки касаний в задаче, а каким до встречи далеко. Точка с зазором
// импульса не несёт, пока за подшаг не сойдётся на весь зазор, поэтому ответ задачи без таких точек — ответ полной, если после толчка все они
// целы. Проверка дешевле решения в десятки раз. По той же причине касание, у которого в задаче нет ни одной точки, тел не связывает: остров
// решается кусками, а касания между ними — мосты — сверяются с путём тел потом.

#include "../body/BodyState.h"
#include <dynamics/box_step/Contact.h>
#include <math/StepMemory.h>

namespace kp::boxstep {

using Quad = float __attribute__((vector_size(16)));

// Сдвиг и поворот тела, м и рад.
struct Move {
    Quad linear{}, angular{};
};

struct Member {
    int body = 0;
    int piece = 0, place = 0; // кусок и место в нём
    bool lies = false;   // в прошлом кадре его что-то держало
    bool solved = false; // кусок тела решён, и мосты целы
    bool still = false;  // и за кадр не сдвинулся
    BodyState start;     // в начале кадра
};

// Касание острова: четыре точки разом; наборы точек — биты.
struct Link {
    Quad gap{}, after{}, normal{};   // м; after — зазор после проверенного сдвига
    Quad turnA[3]{}, turnB[3]{};     // r × n точек, оси мира
    int contact = 0, a = -1, b = -1; // касание кадра; его тела в members, −1 — тело без массы
    unsigned whole = 0, taken = 0;   // точки касания и те из них, что в задаче
    unsigned late = 0;               // сошедшиеся при последней проверке

    unsigned open() const { return whole & ~taken; }
    bool links() const { return a >= 0 && b >= 0; }
    void reopen(const Contact& from); // зазоры — снова начала кадра
    void measure(const Contact& from);
    // На сколько сдвиги тел меняют зазоры, м.
    Quad change(const Move& moveA, const Move& moveB) const;
    // Точки с зазором меньше spare, м.
    static unsigned below(const Quad& gap, float spare);
};

// Кусок острова: его тела — order[body, bodyEnd), касания — links[link, linkEnd).
struct Piece {
    size_t body = 0, bodyEnd = 0, link = 0, linkEnd = 0;
};

class IslandGraph {
public:
    StepArray<Member> members;
    StepArray<Link> links; // по кускам; мосты — последними
    StepArray<int> order;  // тела по кускам
    StepArray<Piece> pieces;

    void clear() { members.clear(), links.clear(); }
    // Сдвиги тел на этапах кадра; тело −1 — без массы, оно на месте.
    void layOut(size_t stages) { m_row = members.size() + 1, m_moves.assign(m_row * stages, Move{}); }
    Move& move(size_t stage, int member) { return m_moves[stage * m_row + size_t(member + 1)]; }

    // Сходится ли на этапе хоть одна точка вне задачи ближе spare, м: такие — в late.
    bool meet(const Piece& piece, size_t stage, float spare);
    // Проверенный сдвиг сделан.
    void advance(const Piece& piece);
    // Доля сдвига этапа, при которой ни одна точка вне задачи не доходит до касания.
    float share(const Piece& piece, size_t stage);
    // В задачу — касания, до которых ближе spare дойдут те, кто летит следом: тело, дошедшее до лежащего, встанет, и столбик, падающий с
    // зазорами, за кадр садится на несколько кубов. Сдвиги — этапа stage.
    void takeFollowing(size_t stage, float spare);

    // Куски — по точкам в задаче; порядок тел и касаний в каждом — прежний.
    void divide();
    size_t bridges() const { return pieces.back().linkEnd; } // первый мост
    bool bridged() const { return bridges() < links.size(); }

private:
    size_t namePieces(); // кусок каждого тела; ответ — сколько их

    StepArray<Move> m_moves;
    size_t m_row = 0; // мест у этапа
};

} // namespace kp::boxstep
