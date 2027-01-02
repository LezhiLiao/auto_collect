"""Pure checks. Operator decisions and diagnostics cannot convert a failure to a pass."""
import math
from collections import Counter

def coverage_action(report, used_batch=False, candidates=0):
    if not report['objects'] or report['training_views']<=0:
        raise ValueError('empty evidence')
    if report['passed'] and all(r['passed'] for r in report['objects'].values()):
        return 'clearance_event'
    if not used_batch and 1<=candidates<=12 and report['requests']:
        return 'request_verified_supplement'
    return 'report_unresolved'

def final(coverage, phases, targets, extraction, composite, *, require_overview=True):
    reasons=[]
    if not targets or len(set(targets))!=len(targets):
        raise ValueError('unique targets required')
    if set(coverage['objects'])!=set(targets) or coverage_action(coverage,True)!='clearance_event':
        reasons.append('coverage_failed')
    for phase in ('objects','background'):
        result=phases[phase]
        if result['result']!='completed':
            reasons.append(phase+'_incomplete')
            continue
        v=result['verify']
        held=v['heldout_stops']
        if (v['phase']!=phase or v['status']!='scored' or not held or len(set(held))!=len(held)
                or set(held)!=set(result['heldout']) or set(held)&set(result['dataset']['train_stops'])
                or v['summary']['wrist']['frames']!=len(held)
                or not math.isfinite(v['summary']['wrist']['psnr_db'])):
            reasons.append(phase+'_invalid_evaluation')
        if require_overview and not v['fixed_used']:
            reasons.append(phase+'_overview_unregistered')
    exported=Counter(a['label'] for a in extraction['assets'] if not a['fragment'])
    if exported!=Counter(targets):
        reasons.append('incomplete_assets')
    if extraction['finite_audit']['excluded'] or composite['finite_audit']['excluded']:
        reasons.append('invalid_source_rows')
    if not composite['passed']:
        reasons.append('composite_failed')
    return dict(passed=not reasons,reasons=reasons,motion_authorized=False)
