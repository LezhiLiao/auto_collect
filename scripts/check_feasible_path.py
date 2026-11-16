"""Offline sampled path audit via a supplied geometry adapter; never controls hardware."""
import argparse
import importlib.util
import json
from pathlib import Path
import numpy as np

def audit(plan, check, max_joint_step=.005):
    if not np.isfinite(max_joint_step) or max_joint_step <= 0:
        raise ValueError('max_joint_step must be finite and positive')
    start = np.asarray(plan['start_q_rad'], dtype=float)
    limits = np.asarray(plan['joint_limits_rad'], dtype=float)
    points = [start] + [np.asarray(v['q_rad'], dtype=float) for v in plan['waypoints']]
    if start.ndim != 1 or not start.size or limits.shape != (len(start), 2):
        raise ValueError('Invalid joint vector or limits shape')
    if not np.isfinite(limits).all() or np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError('Invalid joint limits')
    if any(q.shape != start.shape or not np.isfinite(q).all() for q in points):
        raise ValueError('Non-finite or mismatched waypoint')
    report = {'sampled_model_pass': False, 'real_execution_ready': False,
              'max_joint_step_rad': max_joint_step, 'samples_checked': 0, 'segments': [],
              'limitation': 'Sampled approximate model only; coverage, live freshness, sensor visibility and hidden geometry are separate checks.'}
    segments = list(zip(points[:-1], points[1:])) or [(start, start)]
    for index, (a, b) in enumerate(segments):
        count = max(2, int(np.ceil(np.max(np.abs(b-a))/max_joint_step))+1)
        for fraction in np.linspace(0., 1., count):
            q = a + fraction*(b-a)
            report['samples_checked'] += 1
            if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
                ok, reason, detail = False, 'joint_limits', {}
            else:
                ok, reason, detail = check(q)
            if not ok:
                report['failure'] = {'segment': index, 'fraction': float(fraction), 'q_rad': q.tolist(), 'reason': reason, 'detail': detail}
                return report
        report['segments'].append({'index': index, 'samples': count})
    report['sampled_model_pass'] = True
    return report

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--adapter', type=Path, required=True)
    p.add_argument('--plan', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--max-joint-step', type=float, default=.005)
    a=p.parse_args()
    spec=importlib.util.spec_from_file_location('offline_geometry_adapter', a.adapter)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    result=audit(json.loads(a.plan.read_text()), module.check, a.max_joint_step)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='segments'},indent=2))
    return 0 if result['sampled_model_pass'] else 2

if __name__=='__main__':
    raise SystemExit(main())
