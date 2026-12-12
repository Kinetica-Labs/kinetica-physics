"""Build an independent, single-thread, exclusive batch timer using private translation-unit copies."""
import argparse
import hashlib
import json
import os
from pathlib import Path

from box3d_atom_source import one
from box3d_linux_live_search import check, flags_for


def before(s,tag,code):
    return one(s,tag,code+'\n'+tag)


def after(s,tag,code):
    return one(s,tag,tag+'\n'+code)


def span(s,first,last,id):
    return after(before(s,first,'batchEnter('+id+');'),last,'batchLeave('+id+');')


def k_shapes(s):
    tree='const auto& neighbors = tree_.update(shapes_,reach,bounds,&changed);'
    s=one(s,tree,'batchEnter(kTree); '+tree+' batchLeave(kTree); batchAux[kTree]+=neighbors.size();')
    s=before(s,'return expanded(shapes_[i],slack);','++batchN[kTree];')
    s=span(s,'const bool newGeometry = updateShapes(bodies);','const bool newGeometry = updateShapes(bodies);','kProxies')
    s=before(s,'    if (empty) {','batchN[kProxies]+=shapes_.size(); batchAux[kProxies]+=bodies.size();')
    s=span(s,'    updateCandidates();','    updateCandidates();','kBroad')
    s=before(s,'    blocked_ = excluded(joints);','batchN[kBroad]+=shapes_.size(); batchAux[kBroad]+=candidates_.size();')
    s=span(s,'    blocked_ = excluded(joints);','    pairs.reserve(memory.size());','kFilter')
    s=before(s,'    for (const auto& candidate : candidates_) {','batchN[kFilter]+=joints.size(); batchAux[kFilter]+=memory.size();\nbatchEnter(kKeys);')
    s=before(s,'    // Каждого ключа кандидата','batchLeave(kKeys); batchN[kKeys]+=candidates_.size(); batchAux[kKeys]+=pairs.size();')
    tag='if (!far.fresh.empty() || far.kept.size()!=apart_.size()) apart_.replace(far.kept);'
    return one(s,tag,'if (!far.fresh.empty() || far.kept.size()!=apart_.size()) { batchEnter(kApart); apart_.replace(far.kept); '
               'batchLeave(kApart); batchN[kApart]+=far.kept.size(); batchAux[kApart]+=far.fresh.size(); }')


def k_prepare(s):
    return before(s,'        const unsigned char mask=roles(data[c.a],data[c.b]);','++batchN[kRows]; batchAux[kRows]+=c.count;')


def k_frame(s):
    s=before(s,'    Step step;','    size_t batchDynamic=0,batchMoving=0;')
    s=after(s,'data[i]=properties(bodies[i],gravity,h);','batchDynamic+=data[i].dynamic; batchMoving+=data[i].moving;')
    for line,id,n,aux in (
        ('gaps_.begin(bodies,last_.size());','kGaps','last_.empty()?0:bodies.size()','last_.size()'),
        ('Frame frame(bodies,gravity,soft,h,watch,schedule_);','kBodies','bodies.size()','frame.batchMoving'),
        ('JointRows jointRows(joints,bodies,jointImpulses_);','kJoints','joints.size()','joints.empty()?0:bodies.size()'),
        ('prepare(frame.list,pairs,bodies,frame.data,frame.states,last_,next_,frame.step,gaps_,1);','kRows','0','0'),
        ('updateSchedule(schedule_,frame.list,frame.data,last_);','kColor','schedule_.reused?0:last_.size()','schedule_.reused?0:schedule_.batches.size()'),
        ('store(frame.list,last_);','kStore','last_.size()','batchAux[kRows]')):
        s=one(s,line,'batchEnter('+id+'); '+line+' batchLeave('+id+'); batchN['+id+']+=('+n+'); batchAux['+id+']+=('+aux+');')
    s=span(s,'#ifdef KP_BOX_W8','    wideContacts_ = frame.wide ? frame.wide->wideContacts() : 0;','kPack')
    s=before(s,'    notify(watch,StepStage::Contacts);','batchN[kPack]+=last_.size(); batchAux[kPack]+=wideContacts_;')
    for source,id,n,aux in (
        ('for (size_t i=0;i<data.size();++i) if (data[i].dynamic) integrateVelocity(states[i],data[i],bodies[i],step.h);','kVel','batchDynamic','1'),
        ('joints.apply(states,Pass::warm,step); solve(Pass::warm);','kWarm','batchAux[kRows]','batchN[kRows]'),
        ('joints.apply(states,Pass::push,step); solve(Pass::push);','kPush','batchAux[kRows]','batchN[kRows]'),
        ('for (size_t i=0;i<data.size();++i) if (data[i].moving) integratePosition(states[i],step.h,maxSpin);','kMotion','batchMoving','1'),
        ('joints.apply(states,Pass::relax,step); solve(Pass::relax);','kRelax','batchAux[kRows]','batchN[kRows]')):
        s=one(s,source,'batchEnter('+id+'); '+source+' batchLeave('+id+'); batchN['+id+']+='+n+'; batchAux['+id+']+='+aux+';')
    s=one(s,'if (frame.list.bounce) for (int i=0;i<2;++i) frame.solve(Pass::bounce);',
          'if (frame.list.bounce) { batchEnter(kBounce); for (int i=0;i<2;++i) frame.solve(Pass::bounce); batchLeave(kBounce); '
          'batchN[kBounce]+=2*batchAux[kRows]; batchAux[kBounce]+=2*batchN[kRows]; }')
    s=one(s,'if (frame.wide) frame.wide->finish(frame.list);',
          'if (frame.wide) { batchEnter(kUnpack); frame.wide->finish(frame.list); batchLeave(kUnpack); '
          'batchN[kUnpack]+=wideContacts_; batchAux[kUnpack]+=wideContacts_/8; }')
    s=before(s,'    for (size_t i=0;i<bodies.size();++i) if (frame.data[i].moving) {','batchN[kPublish]+=frame.batchMoving; batchEnter(kPublish);')
    s=before(s,'        if (fraction < 1) restrictMotion','batchAux[kPublish]+=fraction<1;')
    return before(s,'    started_=true;','batchLeave(kPublish);')


def k_continuous(s):
    s=before(s,'    const Quaternion q=bodies[id].orientation;','    ++batchN[kCcd]; batchEnter(kCcd);')
    return one(s,'return fast_[id] ? sweepFraction(id,bodies,delta,turn) : 1;',
               'batchAux[kCcd]+=fast_[id]!=0; const auto result=fast_[id] ? sweepFraction(id,bodies,delta,turn) : 1; '
               'batchLeave(kCcd); return result;')


def b_broad(s):
    s=before(s,'b3DynamicTree_Rebuild( world->broadPhase.trees + b3_dynamicBody, false );','batchEnter(bRebuild);')
    for kind in ('dynamic','kinematic'):
        tag='b3DynamicTree_Rebuild( world->broadPhase.trees + b3_'+kind+'Body, false );'
        s=one(s,tag,'batchN[bRebuild]+='+tag+' ++batchAux[bRebuild];')
    s=before(s,'b3TracyCZoneEnd( tree_task );','batchLeave(bRebuild);')
    s=before(s,'b3TracyCZoneNC( update_pairs,','batchEnter(bSeeds);')
    s=after(s,'int crossMoveCount = staticSeedCount + kinematicSeedCount;','batchN[bSeeds]+=dynamicMoveCount; batchAux[bSeeds]+=crossMoveCount;')
    s=before(s,'b3TracyCZoneEnd( update_pairs );','batchLeave(bSeeds);')
    s=before(s,'b3TracyCZoneNC( create_contacts,','batchEnter(bCreate);')
    s=after(s,'B3_ASSERT( keyCount == pairCount );','batchN[bCreate]+=keyCount;')
    s=before(s,'b3CreateContact( world, shapeA, shapeB, childIndex );','++batchAux[bCreate];')
    return before(s,'b3TracyCZoneEnd( create_contacts );','batchLeave(bCreate);')


def b_world(s):
    s=span(s,'b3UpdateBroadPhasePairs( world );','b3UpdateBroadPhasePairs( world );','bPairs')
    s=span(s,'b3Collide( &context );','b3Collide( &context );','bCollide')
    s=after(s,'int contactCount = touchingCount + nonTouchingCount;','batchN[bCollide]+=contactCount; batchAux[bCollide]+=touchingCount;')
    call='b3ParallelFor( world, b3CollideTask, contactCount, minRange, context, "collide" );'
    s=one(s,call,'batchEnter(bRoutes); '+call+' batchLeave(bRoutes); batchN[bRoutes]+=contactCount; batchAux[bRoutes]+=touchingCount;')
    s=before(s,'b3TracyCZoneNC( contact_state,','batchEnter(bState);')
    s=before(s,'// Process contact state changes. Iterate over set bits','batchAux[bState]+=bitSet->blockCount;')
    s=after(s,'int contactId = (int)( 64 * k + ctz );','++batchN[bState];')
    return before(s,'b3TracyCZoneEnd( contact_state );','batchLeave(bState);')+NATIVE_COUNTS


NATIVE_COUNTS=r"""
#include "dynamic_tree.h"
// Outside the timed physical step. Restoration can itself mark proxies, so inspect the actual incoming tree.
void batchNativeBefore(b3WorldId id) {
    const b3World* w=b3GetWorldFromId(id);
    for (int t=0;t<b3_bodyTypeCount;++t) {
        const b3DynamicTree* tree=w->broadPhase.trees+t;
        batchAux[bPairs]+=tree->proxyCount;
        for (int j=0;j<tree->nodeEnd;++j) {
            const b3TreeNode* node=tree->nodes+j;
            batchN[bPairs]+=b3IsLeaf(node) && !b3IsEmptyNode(node) && b3IsNodeMoved(node);
        }
    }
}
// Sleep is disabled. Between preparation and the end of this solver step the graph membership is fixed.
void batchNativeAfter(b3WorldId id) {
    const b3World* w=b3GetWorldFromId(id);
    if (w->enableSleep || w->workerCount!=1) batchInvalid("requires awake, serial Box3D");
    uint64_t patches=0,rows=0;
    for (int i=0;i<B3_GRAPH_COLOR_COUNT;++i) {
        const b3GraphColor* c=w->constraintGraph.colors+i;
        if (c->jointSims.count) batchInvalid("contact-only tape required");
        for (int j=0;j<c->convexContacts.count+c->contacts.count;++j) {
            const int k=j<c->convexContacts.count ? c->convexContacts.data[j] : c->contacts.data[j-c->convexContacts.count].contactId;
            const b3Contact* p=w->contacts.data+k;
            if (p->manifoldCount!=1) batchInvalid("one manifold per prepared patch required");
            ++patches; rows+=p->manifolds[0].pointCount;
        }
    }
    if (patches!=batchN[bSetup]) batchInvalid("prepared and published graph membership counts differ");
    batchN[bRows]=batchCalls[bRows]*patches; batchAux[bRows]=batchCalls[bRows]*rows;
    batchN[bStore]=batchCalls[bStore]*patches; batchAux[bStore]=batchCalls[bStore]*rows;
    const enum BatchId phases[]={bWarm,bPush,bRelax,bBounce};
    for (unsigned i=0;i<sizeof(phases)/sizeof(*phases);++i) {
        const enum BatchId p=phases[i];
        uint64_t passes=batchN[p]; batchN[p]=passes*rows; batchAux[p]=passes*patches;
    }
}
"""


def b_solver(s):
    s=before(s,'uint64_t setupTicks = b3GetTicks();','batchEnter(bSetup);')
    s=after(s,'int colorJointCount = color->jointSims.count;','batchN[bSetup]+=colorConvexContactCount+colorMeshContactCount;')
    tag='world->profile.solverSetup = b3GetMillisecondsAndReset( &setupTicks );'
    s=before(s,tag,'batchN[bSetup]+=overflow->contacts.count; batchAux[bSetup]+=wideContactCount; batchLeave(bSetup);')
    passes=(('// Prepare joint constraints','prepareConstraints','bRows',''),
      ('// Integrate velocities\n','integrateVelocities','bVel','batchN[bVel]+=context->world->bodyMoveEvents.count; ++batchAux[bVel];'),
      ('// Warm start constraints','warmStart','bWarm','++batchN[bWarm];'),
      ('// Solve constraints\n','solveImpulses','bPush','batchN[bPush]+=ITERATIONS;'),
      ('// Integrate positions\n','integratePositions','bMotion','batchN[bMotion]+=context->world->bodyMoveEvents.count; ++batchAux[bMotion];'),
      ('// Relax constraints','relaxImpulses','bRelax','batchN[bRelax]+=RELAX_ITERATIONS;'),
      ('for ( int j = 0; j < restitutionIterations; ++j )','restitution','bBounce','batchN[bBounce]+=restitutionIterations;'),
      ('// Store impulses\n','storeImpulses','bStore',''))
    for start,field,id,count in passes:
        s=before(s,start,'batchEnter('+id+');')
        s=before(s,'profile->'+field+' += b3GetMillisecondsAndReset( &ticks );','batchLeave('+id+'); '+count)
    s=before(s,'uint64_t transformTicks = b3GetTicks();','batchEnter(bTransforms);')
    s=after(s,'int awakeIslandCount = awakeSet->islandSims.count;','batchN[bTransforms]+=awakeBodyCount; batchAux[bTransforms]+=awakeIslandCount;')
    s=before(s,'world->profile.transforms = b3GetMilliseconds( transformTicks );','batchLeave(bTransforms);')
    s=before(s,'b3TracyCZoneNC( finalize_bodies,','batchEnter(bPublish); batchN[bPublish]+=endIndex-startIndex;')
    s=before(s,'b3TracyCZoneEnd( finalize_bodies );','batchLeave(bPublish);')
    marker='// For fast bullet bodies the AABB will be updated at a later stage'
    lo,hi=s.split(marker)
    s=lo+marker+before(hi,'b3AABB aabb = b3ComputeFatShapeAABB( shape, transform, speculativeScalar );','++batchAux[bPublish];')
    s=before(s,'b3TracyCZoneNC( ccd,','batchEnter(bCcd); ++batchN[bCcd];')
    s=before(s,'b3Shape* fastShape = b3Array_Get( world->shapes, shapeId );','++batchAux[bCcd];')
    s=before(s,'b3TracyCZoneEnd( ccd );','batchLeave(bCcd);')
    return span(s,'b3DynamicTree_Refit( world->broadPhase.trees + b3_kinematicBody );',
                'b3DynamicTree_Refit( world->broadPhase.trees + b3_dynamicBody );','bRefit')


def b_tree(s):
    start=s.index('void b3DynamicTree_Refit( b3DynamicTree* tree )')
    lead,part=s[:start],s[start:]
    part=before(part,'for ( int pair = tree->nodeEnd - 2; pair >= 0; pair -= 2 )','batchN[bRefit]+=tree->nodeEnd/2;')
    part=before(part,'int children1 = refit1 ?', 'batchAux[bRefit]+=refit1+refit2;')
    return lead+part


def driver(s,native):
    tag='atoms.ledger.start();' if native else 'stages.last=atoms.ledger.start();'
    s=before(s,tag,'batchBeginFrame();'+(' batchNativeBefore(world);' if native else ''))
    s=after(s,'atoms.ledger.stop();',('batchNativeAfter(world); ' if native else '')+'batchEndFrame();')
    s=after(s,'atoms.finish();','batchClose();')
    if native:
        tag='#include "AtomBox3D.h"'
        s=after(s,tag,'extern "C" void batchNativeBefore(b3WorldId);\nextern "C" void batchNativeAfter(b3WorldId);')
    return s


def build(args):
    out=args.out.resolve(); out.mkdir(parents=True,exist_ok=True)
    eng=Path('validation/engines').resolve(); ref=args.ref.resolve(); ks=Path('src/dynamics/box_step').resolve()
    flags={'K':flags_for(args.kin,'kinetica-physics','CXX'),'B':flags_for(args.box,'box3d','C')}
    objs={'K':[],'B':[]}; images={'AtomBatch.h':sha(eng/'AtomBatch.h'),'AtomBatch.c':sha(eng/'AtomBatch.c')}
    jobs=[(ks/'ShapePairs.cpp',k_shapes),(ks/'Prepare.cpp',k_prepare),(ks/'Frame.cpp',k_frame),(ks/'Continuous.cpp',k_continuous)]
    jobs.extend((ref/'src'/name,fn) for name,fn in [('broad_phase.c',b_broad),('physics_world.c',b_world),('solver.c',b_solver),('dynamic_tree.c',b_tree)])
    for orig,edit in jobs:
        side='K' if orig.suffix=='.cpp' else 'B'; compiler='g++' if side=='K' else 'gcc'
        extra=['-DKP_BOX_W8'] if edit==k_frame else []
        dest=out/orig.name
        contents=orig.read_text(); dest.write_text('#include "AtomBatch.h"\n'+edit(contents))
        obj=dest.with_suffix('.o')
        check([compiler,*flags[side],*extra,'-I'+str(eng),'-I'+str(orig.parent),'-c',dest,'-o',obj])
        objs[side].append(obj); images[dest.name]={'original':sha(orig),'edited':sha(dest)}
    runtime=out/'batch-clock.o'
    check(['gcc','-std=gnu17','-O3','-c',eng/'AtomBatch.c','-o',runtime])
    for name,side,lib in (('ours','K',args.kin),('box','B',args.box)):
        src='ours.cpp' if side=='K' else 'box3d.cpp'; dest=out/src
        dest.write_text('#include "AtomBatch.h"\n'+driver((args.harness/'src'/src).read_text(),side=='B'))
        fp=['-DBOX3D_DOUBLE_PRECISION'] if side=='B' and '-DBOX3D_DOUBLE_PRECISION' in flags['B'] else []
        check(['g++','-std=c++17','-O3','-DNDEBUG','-ffp-contract=off','-DKP_ATOM_PREPARED_COUNTS',*fp,'-I'+str(eng),
               '-Iinclude','-I'+str(ks),'-I'+str(ref/'include'),dest,*objs[side],runtime,lib,'-lpthread','-o',out/(name+'.next')])
        images[name]={'elf':sha(out/(name+'.next')),'archive':sha(lib),'driver':sha(dest)}
    for name in ('ours','box'): (out/(name+'.next')).replace(out/name)
    (out/'images.json').write_text(json.dumps(images,indent=2)+'\n')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ('harness','kin','box','out'): ap.add_argument(name,type=Path)
    ap.add_argument('--ref',type=Path,default=Path(os.environ.get('KP_BOX_REF','research/refs/box3d')))
    build(ap.parse_args())
