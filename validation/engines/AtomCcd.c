#include "AtomCcd.h"
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static FILE* file;
static int sceneBody, physicsBody, selectedFrame, current, armed, sampled, written;
static double cut, seconds, massKg;
static AtomCcdState start, freeEnd;

static void fail(const char* msg) {
    fprintf(stderr, "CCD diagnostic: %s\n", msg);
    exit(2);
}

static int indexFrom(const char* var, int fallback) {
    const char* value = getenv(var);
    if (!value) return fallback;
    char* end;
    errno = 0;
    long index = strtol(value, &end, 10);
    if (errno || end == value || *end || index < 0 || index > INT_MAX) fail(var);
    return (int)index;
}

int atomCcdOpen(void) {
    const char* path = getenv("KP_CCD_OUTPUT");
    const char* threads = getenv("KP_THREADS");
    if (!threads || strcmp(threads, "1") || !path || !(file = fopen(path, "w")))
        fail("requires KP_THREADS=1 and a writable KP_CCD_OUTPUT");
    sceneBody = indexFrom("KP_CCD_BODY", 2);
    selectedFrame = indexFrom("KP_CCD_FRAME", 18);
    current = -1;
    armed = sampled = written = 0;
    fputs("frame,body,engine_body,phase,sampled,fraction,dt_s,mass_kg,"
          "com_x_m,com_y_m,com_z_m,qw,qx,qy,qz,vx_m_s,vy_m_s,vz_m_s,wx_rad_s,wy_rad_s,wz_rad_s\n", file);
    return sceneBody;
}

int atomCcdBegin(void) { return ++current == selectedFrame; }

void atomCcdArm(int id, double dt, double mass, AtomCcdState before) {
    if (armed || written || !(dt > 0) || !(mass > 0)) fail("requires one dynamic body");
    armed = 1;
    physicsBody = id;
    seconds = dt;
    massKg = mass;
    start = before;
}

int atomCcdSelected(int id) { return armed && id == physicsBody; }
int atomCcdArmed(void) { return armed; }

void atomCcdSample(double fraction, AtomCcdState uncut) {
    if (!armed || sampled || !(fraction >= 0 && fraction <= 1)) fail("invalid sweep observation");
    sampled = 1;
    cut = fraction;
    freeEnd = uncut;
}

static void row(const char* phase, const AtomCcdState* state) {
    fprintf(file, "%d,%d,%d,%s,%d,", current, sceneBody, physicsBody, phase, sampled);
    if (sampled) fprintf(file, "%.17g", cut);
    fprintf(file, ",%.17g,%.17g", seconds, massKg);
    for (int i=0; i<3; ++i) fprintf(file, ",%.17g", state->center[i]);
    for (int i=0; i<4; ++i) fprintf(file, ",%.17g", state->rotation[i]);
    for (int i=0; i<3; ++i) fprintf(file, ",%.17g", state->velocity[i]);
    for (int i=0; i<3; ++i) fprintf(file, ",%.17g", state->omega[i]);
    fputc('\n', file);
}

void atomCcdEnd(AtomCcdState after) {
    row("before", &start);
    if (sampled) row("uncut", &freeEnd);
    row("after", &after);
    armed = 0;
    written = 1;
}

void atomCcdClose(void) {
    if (!written || ferror(file) || fclose(file)) fail("selected step missing or output failed");
}
