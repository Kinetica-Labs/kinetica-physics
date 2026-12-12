#include "AtomSearchKeys.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>

struct Shape { int body,part; };
struct Entry { int a,b,pa,pb; enum AtomSearchKind route; };
static struct Shape* shapes;
static struct Entry* entries;
static unsigned char* frames;
static int capacityShapes,capacityEntries,used,frame,frameCount;
static FILE* output;

static void failRoute(const char* s) { fprintf(stderr,"route probe: %s\n",s); exit(EXIT_FAILURE); }
static void* grow(void* buffer,int* old,int need,size_t stride) {
    if (need<0 || need>=INT_MAX/2) failRoute("index outside supported range");
    if (need<*old) return buffer;
    int next=*old ? *old : 16;
    while (next<=need) next=next<INT_MAX/2 ? next*2 : INT_MAX;
    void* bigger=realloc(buffer,(size_t)next*stride);
    if (!bigger) failRoute("allocation");
    *old=next;
    return bigger;
}
void atomRouteMapShape(int index,int body,int part) {
    int prev=capacityShapes;
    shapes=grow(shapes,&capacityShapes,index,sizeof(*shapes));
    for (int i=prev;i<capacityShapes;++i) shapes[i]=(struct Shape){-1,-1};
    if (shapes[index].body!=-1) failRoute("duplicate native shape");
    shapes[index]=(struct Shape){body,part};
}
static void openRoutes(void) {
    const char* filename=getenv("KP_ATOM_ROUTE_KEYS");
    const char* text=getenv("KP_ATOM_ROUTE_FRAMES");
    const char* count=getenv("FRAMES");
    if (!filename || !text || !*text || !count) failRoute("expected KP_ATOM_ROUTE_KEYS, KP_ATOM_ROUTE_FRAMES and FRAMES");
    frameCount=atoi(count);
    if (frameCount<=0) failRoute("invalid frame count");
    frames=calloc((size_t)frameCount,1);
    if (!frames) failRoute("frame flags");
    while (*text) {
        char* end=NULL;
        long requested=strtol(text,&end,10);
        if (end==text || requested<0 || requested>=frameCount || (*end && (*end!=',' || !end[1]))) failRoute("invalid selection");
        frames[requested]=1;
        text=end+(*end!=0);
    }
    output=fopen(filename,"w");
    if (!output || fputs("frame,body_a,body_b,part_a,part_b,operation\n",output)<0) failRoute("open output");
}
void atomRouteBegin(void) {
    if (!frames) openRoutes();
    if (frame>=frameCount) failRoute("too many frames");
    used=0;
}
void atomRoutePair(int a,int b,int pa,int pb,enum AtomSearchKind route) {
    if (!frames[frame]) return;
    if (b<a) { const int t=a,u=pa; a=b;b=t;pa=pb;pb=u; }
    entries=grow(entries,&capacityEntries,used,sizeof(*entries));
    entries[used++]=(struct Entry){a,b,pa,pb,route};
}
void atomRouteNative(int a,int b,enum AtomSearchKind route) {
    if (!frames[frame]) return;
    if (a<0 || a>=capacityShapes || b<0 || b>=capacityShapes || shapes[a].body<0 || shapes[b].body<0)
        failRoute("unknown native shape");
    atomRoutePair(shapes[a].body,shapes[b].body,shapes[a].part,shapes[b].part,route);
}
void atomRouteEnd(void) {
    for (int i=0;i<used;++i) {
        struct Entry e=entries[i];
        if (fprintf(output,"%d,%d,%d,%d,%d,%s\n",frame,e.a,e.b,e.pa,e.pb,atomSearchLabels[e.route])<0)
            failRoute("write output");
    }
    ++frame;
}
void atomRouteClose(void) {
    if (frame!=frameCount || !output || fclose(output)!=0) failRoute("incomplete output");
    free(entries); free(shapes); free(frames);
}
