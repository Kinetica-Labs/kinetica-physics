#include "IslandGraph.h"

#include <algorithm>
#include <numeric>

namespace kp::boxstep {
namespace {

Quad turned(const Quad (&arm)[3], const Quad& turn) { return arm[0] * turn[0] + arm[1] * turn[1] + arm[2] * turn[2]; }

// Доля сдвига, на которой точки points сойдутся ближе spare, если тело, уходящее от соседа, встанет на своей доле stop, а идущее к нему дойдёт до
// конца; единица — не сойдутся.
float meeting(const Link& link, unsigned points, const Move& a, const Move& b, float stopA, float stopB, float spare)
{
    float when = 1;
    if (!points) return when;
    const Quad byA = link.change(a, {}), byB = link.change({}, b);
    for (int k = 0; k < 4; ++k) {
        if (!(points >> k & 1)) continue;
        const float room = std::max(0.0f, link.gap[k] - spare), pace = byA[k] + byB[k], stop = byA[k] > 0 ? stopA : stopB;
        const float closing = std::min(byA[k], 0.0f) + std::min(byB[k], 0.0f), middle = room + stop * pace;
        if (middle < 0) when = std::min(when, room / -pace);
        else if (middle + (1 - stop) * closing < 0) when = std::min(when, stop + middle / -closing);
    }
    return when;
}

// Устойчиво по возрастанию номера placeOf(i) < end.size(); end — концы номеров.
template<class Item, class PlaceOf> void arrange(StepArray<Item>& items, const PlaceOf& placeOf, StepArray<size_t>& end)
{
    for (const Item& item : items) ++end[placeOf(item)];
    std::partial_sum(end.begin(), end.end(), end.begin());
    StepArray<Item> sorted(items.size());
    for (size_t i = items.size(); i-- > 0;) sorted[--end[placeOf(items[i])]] = items[i];
    for (size_t k = 0; k + 1 < end.size(); ++k) end[k] = end[k + 1];
    end.back() = items.size(), items.swap(sorted);
}

} // namespace

void Link::reopen(const Contact& from)
{
    for (int k = 0; k < 4; ++k) gap[k] = from.points[size_t(k)].separation;
}

void Link::measure(const Contact& from)
{
    const F3 n = from.normal;
    normal = Quad{n.x, n.y, n.z, 0}, reopen(from);
    for (int k = 0; k < 4; ++k) {
        const F3 armA = from.points[size_t(k)].a.cross(n), armB = from.points[size_t(k)].b.cross(n);
        turnA[0][k] = armA.x, turnA[1][k] = armA.y, turnA[2][k] = armA.z;
        turnB[0][k] = armB.x, turnB[1][k] = armB.y, turnB[2][k] = armB.z;
    }
}

Quad Link::change(const Move& moveA, const Move& moveB) const
{
    const Quad along = normal * (moveB.linear - moveA.linear);
    return along[0] + along[1] + along[2] + (turned(turnB, moveB.angular) - turned(turnA, moveA.angular));
}

unsigned Link::below(const Quad& gap, float spare)
{
    const auto under = gap < Quad{spare, spare, spare, spare};
    return unsigned(under[0] & 1) | unsigned(under[1] & 2) | unsigned(under[2] & 4) | unsigned(under[3] & 8);
}

bool IslandGraph::meet(const Piece& piece, size_t stage, float spare)
{
    unsigned any = 0;
    for (size_t i = piece.link; i < piece.linkEnd; ++i) {
        Link& link = links[i];
        link.late = 0;
        if (!link.open()) continue;
        link.after = link.gap + link.change(move(stage, link.a), move(stage, link.b));
        any |= link.late = Link::below(link.after, spare) & link.open();
    }
    return any != 0;
}

void IslandGraph::advance(const Piece& piece)
{
    for (size_t i = piece.link; i < piece.linkEnd; ++i)
        if (links[i].open()) links[i].gap = links[i].after;
}

float IslandGraph::share(const Piece& piece, size_t stage)
{
    float part = 1;
    if (!meet(piece, stage, 0)) return part;
    for (size_t i = piece.link; i < piece.linkEnd; ++i)
        for (int k = 0; k < 4; ++k)
            if (const Link& link = links[i]; link.late >> k & 1) part = std::min(part, std::max(0.0f, link.gap[k] / (link.gap[k] - link.after[k])));
    return part;
}

void IslandGraph::takeFollowing(size_t stage, float spare)
{
    StepArray<float> stops(m_row, 1.0f); // по телам со второго места: доля сдвига, на которой тело встанет; ноль — лежит, единица — не встанет
    stops[0] = 0;
    for (size_t b = 0; b < members.size(); ++b)
        if (members[b].lies) stops[b + 1] = 0, move(stage, int(b)) = {};
    constexpr float kSooner = 1 / 64.0f;
    for (bool more = true; more;) {
        more = false;
        for (Link& link : links) {
            float &a = stops[size_t(link.a + 1)], &b = stops[size_t(link.b + 1)];
            if (a == b) continue;
            const Move &moveA = move(stage, link.a), &moveB = move(stage, link.b);
            float when = meeting(link, link.taken, moveA, moveB, a, b, spare);
            if (const float sooner = meeting(link, link.open(), moveA, moveB, a, b, spare); sooner < 1) when = std::min(when, sooner), link.taken = link.whole, more = true;
            float& later = a < b ? b : a;
            if (std::min(a, b) <= when && when < later) more |= when < later - kSooner, later = when;
        }
    }
}

// Каждое тело — к меньшему из связанных с ним: корень куска — его первое тело.
size_t IslandGraph::namePieces()
{
    StepArray<int> first(members.size());
    std::iota(first.begin(), first.end(), 0);
    const auto root = [&](int member) {
        while (first[size_t(member)] != member) member = first[size_t(member)] = first[size_t(first[size_t(member)])];
        return member;
    };
    for (const Link& link : links)
        if (link.taken && link.a >= 0 && link.b >= 0) {
            const int a = root(link.a), b = root(link.b);
            first[size_t(std::max(a, b))] = std::min(a, b);
        }
    int count = 0;
    for (size_t b = 0; b < members.size(); ++b) members[b].piece = first[b] == int(b) ? count++ : members[size_t(root(int(b)))].piece;
    return size_t(count);
}

void IslandGraph::divide()
{
    order.resize(members.size()), std::iota(order.begin(), order.end(), 0);
    pieces.assign(1, {0, members.size(), 0, links.size()});
    if (const size_t count = members.size() > 1 ? namePieces() : 1; count > 1) {
        StepArray<size_t> bodyEnd(count, 0), linkEnd(count + 1, 0);
        arrange(order, [&](int member) { return size_t(members[size_t(member)].piece); }, bodyEnd);
        arrange(links, [&](const Link& link) {
            const int a = members[size_t(link.a < 0 ? link.b : link.a)].piece, b = members[size_t(link.b < 0 ? link.a : link.b)].piece;
            return a == b ? size_t(a) : count;
        }, linkEnd);
        pieces.clear();
        for (size_t k = 0; k < count; ++k) pieces.push_back({k ? bodyEnd[k - 1] : 0, bodyEnd[k], k ? linkEnd[k - 1] : 0, linkEnd[k]});
    }
    for (const Piece& piece : pieces)
        for (size_t i = piece.body; i < piece.bodyEnd; ++i) members[size_t(order[i])].place = int(i - piece.body);
}

} // namespace kp::boxstep
