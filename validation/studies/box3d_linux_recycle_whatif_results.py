"""Summarize comparisons of a hypothetical transferred manifold with the actual same-key fresh result."""
from array import array
from collections import Counter
import csv
import math


def distribution(numbers,worst):
    if not numbers:
        return None
    ranked=sorted(numbers)
    return dict(n=len(ranked),median=ranked[(len(ranked)-1)//2],p95=ranked[math.ceil(.95*len(ranked))-1],
                max=ranked[-1],max_at=worst)


def details(path,totals):
    classes,veto_outcomes,quality,positive_veto=Counter(),Counter(),Counter(),Counter()
    measures={k:array('d') for k in ('abs_gap_delta_mm','normal_angle_deg','midpoint_hausdorff_mm')}
    maxima={k:(-1,None) for k in measures}
    with path.open(newline='') as file:
        for r in csv.DictReader(file):
            raw,actual,copied=(int(r[x]) for x in ('actual_raw','actual_rows','recovered_rows'))
            veto,cf=r['actual_veto'],r['counterfactual']
            if not (0<=actual<=raw and 0<=copied<=4 and (cf=='pass')==(copied>0)):
                raise ValueError('invalid what-if row')
            observed='actual_empty' if raw==0 else 'actual_without_rows' if actual==0 else 'actual_with_rows'
            classes[observed+'/'+cf]+=1
            veto_outcomes[veto+'/'+cf]+=1
            if raw: positive_veto[veto]+=1
            if not actual or not copied:
                continue
            values={k:float(r[k]) for k in ('abs_gap_delta_mm','midpoint_hausdorff_mm')}
            cs=float(r['normal_cos'])
            if abs(cs)>1.000000001 or not math.isfinite(cs):
                raise ValueError('invalid manifold normals')
            values['normal_angle_deg']=math.degrees(math.acos(min(1,max(-1,cs))))
            for k,v in values.items():
                if not math.isfinite(v) or v<0: raise ValueError('invalid gap, point distance or angle')
                measures[k].append(v)
                if v>maxima[k][0]:
                    maxima[k]=(v,[int(r[i]) for i in ('frame','body_a','body_b','part_a','part_b')])
            shared=int(r['features_common'])
            if not 0<=shared<=min(actual,copied): raise ValueError('invalid matched features')
            quality['both_nonempty']+=1
            quality['same_row_count']+=actual==copied
            quality['same_feature_multiset']+=actual==copied==shared
    if any(positive_veto[c]!=totals[c] for c in ('fast_a','fast_b','fast_both')):
        raise ValueError('positive what-if keys do not match directly measured vetoes')
    return dict(actual_and_hypothetical=classes,veto_and_hypothetical=veto_outcomes,comparable=quality,
                errors={k:distribution(v,maxima[k][1]) for k,v in measures.items()})
