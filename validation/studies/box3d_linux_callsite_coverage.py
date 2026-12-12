"""Только RIP нынешнего ELF. Из других проходов используются верифицированные числа исполненных операций."""
from collections import Counter
from pathlib import Path

from box3d_atom_results import ENGINES
from box3d_linux_atoms import write_csv
from box3d_linux_common import census, rank
from box3d_linux_cross import common_states, group, table
from box3d_linux_pc_labels import classify
from box3d_linux_pc_results import LINUX_LINES
from box3d_linux_run import sha


def verified_lines(ref):
    root=Path(__file__).resolve().parents[2]
    approved={'ours':set(),'box':set()}
    names={'ours':(root/'src/dynamics/box_step',('ContactKernel.h','Wide.cpp')),
           'box':(ref/'src',('contact_solver.c','contact_solver_wide.inl'))}
    for p,(directory,files) in names.items():
        for name in files:
            f=directory/name
            if f.is_file() and sha(f)==LINUX_LINES[p][name]:
                approved[p].add(name)
    return approved


def classify_hit(tag,stack,both,engine,batch,dens,core):
    # Сигналы на самом вводе измерительных меток сохраняются в знаменателе.
    if any(f in ('AtomCallsite.h','AtomCallsite.c','PcSamples.cpp','box3d_linux_pc_gate.h') for f,_,_ in stack):
        return 'observer',''
    if not any(name!='??' for _,_,name in stack):
        return 'open','unidentified_or_external'
    if tag.startswith('gjk_'):
        if tag=='gjk_other':
            return 'open','gjk_caller_unknown'
        unit=tag+'_query'
        grade='atom' if core else 'procedure'
        return (grade if all(v[tag][0] for v in dens) else 'one_sided'),unit
    # Образ не помечал push/relax. Общая единица годна только когда обе интерпретации согласны.
    labels=tuple(classify(stack,engine,phase) for phase in (0,1))
    ranks=tuple(rank(lab,both,engine,batch) for lab in labels)
    if ranks[0]==ranks[1] and ranks[0][0]!='open':
        return ranks[0]
    if tag=='ccd' and all(v[tag][0] for v in dens):
        return 'procedure','swept_body'
    # Обе реализации ведут свои деревья. Установка fat leaf, отметка движения и помеченные
    # пары братьев/междеревные seed — разные натуральные единицы даже при общих позах.
    if tag in ('proxy_poses','k_place_proxy','b_mark_proxy','broad','rebuild','refit'):
        return 'engine_specific',tag
    label=labels[0] if labels[0]==labels[1] else 'phase_ambiguous'
    return 'open',label


def report(runs,addresses,tables,batch_tables,ref,out,query_pattern):
    previous=table(tables/'pc-identity.csv')
    batch_id=table(batch_tables/'batch-integrity.csv')
    pc=group(table(tables/'pc-whole-units.csv','operation'))
    geometry=group(table(tables/'search-detail.csv','operation'))
    batch=group(table(batch_tables/'batch-operations.csv','operation'))
    units={k:census(pc[k],geometry[k]) for k in common_states(previous,batch_id)}
    if set(units)!=set(runs):
        raise ValueError('different replay grid in prior count and current caller data')
    # Имена функций берутся из нового ELF. Номера строк четырёх неизменённых модулей применимы
    # при подтверждённом SHA. Строки частных копий после инструментирования сдвинуты.
    whitelists=verified_lines(ref)
    coverage,details=[],[]
    for key,run in runs.items():
        s,source,r,p=key
        evidence=(run['rec']['identity']['input_sha256'],run['rec']['trace_sha256'],run['rec']['readback_sha256'])
        if tuple(x.lower() for x in evidence)!=tuple(previous[key][x].lower() for x in ('tape_sha','trace_sha','readback_sha')):
            raise ValueError(f'{key}: independent operation counts have different tape/readback/TRACE')
        pair=tuple((*key[:3],engine) for engine in ENGINES)
        both=tuple(units[k] for k in pair)
        dens=tuple(runs[k]['counts'] for k in pair)
        known={}
        for name,kn,kc,bn in [('swept_body','k_finish_motion','aux','b_solve_continuous'),
                             ('offered_bounce_row','k_restitution','n','b_restitution'),
                             ('finalized_body','k_publish_bodies','n','b_finalize_bodies')]:
            known[name]=min(float(batch[pair[0]][kn][kc]),float(batch[pair[1]][bn]['n']))>0
        grades=Counter()
        buckets=Counter()
        for (tag,address),amount in run['hits'].items():
            original=addresses[p].get(address,())
            core=any(query_pattern[p].search(name) for _,_,name in original)
            # Проверку попадания в сам прибор делать до удаления номеров строк.
            stack=[(fn if fn in whitelists[p] or 'Callsite' in fn or fn in ('PcSamples.cpp','box3d_linux_pc_gate.h') else '??',
                    line if fn in whitelists[p] else 0,name) for fn,line,name in original]
            grade,unit=classify_hit(tag,stack,both,p,known,dens,core)
            grades[grade]+=amount
            buckets[grade,unit]+=amount
        n=run['meta']['samples_in_step']
        unfinished=run['meta']['timer_overruns']
        if sum(grades.values())!=n:
            raise ValueError(f'{key}: a signal was lost or counted twice')
        denom=n+unfinished
        atom,proc=grades['atom'],grades['procedure']
        coverage.append((*key,n,unfinished,atom,proc,grades['one_sided'],grades['engine_specific'],
                         grades['observer'],grades['open'],100*atom/denom,100*(atom+proc)/denom))
        details.extend((*key,g,u,hit) for (g,u),hit in sorted(buckets.items()))
    head=('scene','source','round','engine')
    write_csv(out/'callsite-coverage.csv',(*head,'samples','overruns','common_atom','common_procedure','one_sided',
              'engine_specific','observer','open','strict_common_pct','with_procedures_pct'),coverage)
    write_csv(out/'callsite-coverage-detail.csv',(*head,'grade','unit_or_reason','samples'),details)
