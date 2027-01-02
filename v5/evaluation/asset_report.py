"""Build a checked index from small, archived receipts. Run from the local v5 root."""
import hashlib
import json
from pathlib import Path


def require(condition, why):
    if not condition:
        raise ValueError(why)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def build(root):
    dest = root / 'assets'
    e = read(dest / 'extraction.json')
    c = read(dest / 'composite.json')
    require(c['source_sha256'] == sha(dest / 'extraction.json'), 'wrong source')
    require(c['source_script_sha256'] == sha(Path(__file__).with_name('compose_assets.py')), 'compose source')
    require(e['source_script'] == sha(Path(__file__).with_name('export_assets.py')), 'export source')
    for phase, model in [('objects', e['source_model']), ('background', c['empty'])]:
        d = root / phase
        require(read(d / 'model.json') == model, 'checkpoint')
        split = read(d / 'split_stops.json')
        require(not set(split['train']).intersection(split['heldout']), 'overlapping splits')
        require(model['train_views'] == len(split['train']) + int(read(d / 'prepared.json')['fixed_used']), 'unexpected cameras')
    obj = read(root / 'objects/split_stops.json')
    checks = c['render_checks']
    stops = {r['stop'] for r in checks}
    require(len(checks) == len(stops) == 5 and stops <= set(obj['train']), 'smoke sample')
    require(c['passed'] and not c['offsets_m'] and not c['omitted'], 'default composite')
    poses = {a['key']: a['T_base_asset'] for a in e['assets']}
    require(len(poses) == len(e['assets']) and poses == c['poses'], 'pose mismatch')
    require(sum(a['gaussians'] for a in e['assets']) == c['asset_gaussians'], 'inconsistent count')
    assets = {}
    for a in e['assets']:
        assets[a['key']] = {k:a[k] for k in ('label', 'fragment', 'gaussians', 'coverage', 'ply',
                                               'sha256', 'T_base_asset', 'association')}
        assets[a['key']]['pose_file'] = str(Path(a['ply']).with_name('pose.json'))
    skipped = [{k:part.get(k) for k in ('component','label','points','gaussians','coverage','decision')}
               for part in e['components'] if not part['exported']]
    root_server = Path(c['composite']).parents[3]
    return dict(scope=e['scope'], smoke_scope=c['scope'], command_cwd=str(root_server),
                commands=[e['command'], c['command']], source_model=e['source_model'], empty=c['empty'],
                small_board_points_excluded=e['small_board_excluded'],
                large_board_points_in_core=e['large_board_points_in_core'],
                unresolved=skipped, tiny_component_points=e['points_in_tiny_components'],
                names=e['names'], asset_count=len(assets), asset_gaussians=c['asset_gaussians'],
                assets=assets, composite=c['composite'], composite_sha256=c['composite_sha256'],
                composite_gaussians=c['empty_gaussians'] + c['asset_gaussians'],
                smoke_passed=c['passed'], training_view_smoke=checks,
                local_sha256={k:sha(dest/k) for k in ('extraction.json','composite.json','components.csv')})


if __name__ == '__main__':
    root = Path('logs/results')
    result = build(root)
    (root / 'assets/summary.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(result['command_cwd'], result['asset_count'], result['asset_gaussians'], result['smoke_passed'])
    print([(v['stop'], v['changed_pixels_gt2']) for v in result['training_view_smoke']])
