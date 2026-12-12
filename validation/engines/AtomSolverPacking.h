#pragma once

#include <stdio.h>
#include <stdlib.h>

/* Счётчики одного прохода перед первым подшагом. Заголовок общий для C17 Box3D и C++17 Kinetica. */
typedef struct AtomSolverCounts {
    long long packets, widePatches, wideRows, scalarPatches, scalarRows;
    long long dummyPatches, dummyRows, shortRows, vectorIterations;
    long long overflowPatches, overflowWide, zeroWarmRows, zeroPointPatches;
} AtomSolverCounts;

static inline void atomSolverRequire(int valid, const char* reason) {
    if (valid) return;
    fprintf(stderr, "solver packing: %s\n", reason);
    exit(EXIT_FAILURE);
}

static inline void atomSolverPacket(AtomSolverCounts* counts, const int* rows, int live) {
    int maximum = 0, total = 0;
    atomSolverRequire(live > 0 && live <= 8, "invalid W8 occupancy");
    for (int lane = 0; lane < live; ++lane) {
        atomSolverRequire(rows[lane] >= 0 && rows[lane] <= 4, "unexpected convex point count");
        if (rows[lane] > maximum) maximum = rows[lane];
        total += rows[lane];
        counts->zeroPointPatches += rows[lane] == 0;
    }
    ++counts->packets;
    counts->widePatches += live;
    counts->wideRows += total;
    counts->dummyPatches += 8 - live;
    counts->dummyRows += (8 - live) * maximum;
    counts->shortRows += live * maximum - total;
    counts->vectorIterations += maximum;
}

static inline void atomSolverScalar(AtomSolverCounts* counts, int rows) {
    atomSolverRequire(rows >= 0 && rows <= 4, "unexpected scalar point count");
    ++counts->scalarPatches;
    counts->scalarRows += rows;
    counts->zeroPointPatches += rows == 0;
}

static inline void atomSolverWrite(const char* path, const AtomSolverCounts* c) {
    static int frame;
    atomSolverRequire(8 * c->packets == c->widePatches + c->dummyPatches, "contact lanes");
    atomSolverRequire(8 * c->vectorIterations == c->wideRows + c->dummyRows + c->shortRows, "point lanes");
    atomSolverRequire(c->zeroWarmRows <= c->wideRows + c->scalarRows, "warm rows");
    FILE* file = fopen(path, frame ? "ab" : "wb");
    atomSolverRequire(file != NULL, "cannot open output");
    if (!frame)
        fputs("frame,packets,wide_patches,wide_rows,scalar_patches,scalar_rows,dummy_patches,dummy_rows,"
              "short_rows,vector_iterations,overflow_patches,overflow_wide,zero_warm_rows,zero_point_patches\n", file);
    int written = fprintf(file, "%d,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld\n",
                          frame++, c->packets, c->widePatches, c->wideRows, c->scalarPatches, c->scalarRows,
                          c->dummyPatches, c->dummyRows, c->shortRows, c->vectorIterations, c->overflowPatches,
                          c->overflowWide, c->zeroWarmRows, c->zeroPointPatches);
    atomSolverRequire(written > 0 && fclose(file) == 0, "incomplete output");
}
