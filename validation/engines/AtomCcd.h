#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double center[3], rotation[4], velocity[3], omega[3];
} AtomCcdState;

int atomCcdOpen(void);
int atomCcdBegin(void);
void atomCcdArm(int engineBody, double dt, double mass, AtomCcdState before);
int atomCcdSelected(int engineBody);
int atomCcdArmed(void);
void atomCcdSample(double fraction, AtomCcdState uncut);
void atomCcdEnd(AtomCcdState after);
void atomCcdClose(void);

#ifdef __cplusplus
}
#endif
