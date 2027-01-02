"""Single-run offline preparation, training, geometry, and independent scoring."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

from .build_scene import COUNTS, TEST, read, save, sha, require


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase', choices=COUNTS)
    parser.add_argument('--base',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--gpu',type=int,choices=(0,1),required=True)
    args=parser.parse_args()
    phase, base, out = args.phase, args.base.resolve(), args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    target=out/'scene'
    require(read(base/'handeye/verdict.json')['passed'],'fresh hand-eye is not accepted')
    start=time.time()
    state=dict(phase=phase,started_utc_unix=start,gpu=args.gpu,hardware=False,automatic_retries=0,
               training_scope='fresh only',result='running',heldout=list(TEST[phase]),
               handeye_sha256=sha(base/'handeye/calibration_with_corners.json'),
               source_sha256={p.name:sha(p) for p in sorted(Path(__file__).parent.glob('*.py'))},
               stages={})
    children={}
    env=dict(os.environ,CUDA_VISIBLE_DEVICES=str(args.gpu),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='3',
             MKL_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',HF_HUB_OFFLINE='1')

    def persist():
        state['elapsed_s']=time.time()-start
        save(out/'status.json',state)

    def launch(key, module, tail):
        cmd=[sys.executable,'-B','-u','-m','reconstruction.'+module]+list(map(str,tail))
        stage=state['stages'][key]=dict(command=cmd,start=time.time())
        with (out/(key+'.log')).open('x') as log:
            children[key]=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                                           env=env,cwd=Path(__file__).resolve().parents[1])
        stage['pid']=children[key].pid
        print(key,'started',stage['pid'],flush=True)
        persist()

    def wait(keys):
        pending=set(keys)
        while pending:
            for key in list(pending):
                rc=children[key].poll()
                if rc is None:
                    continue
                stage=state['stages'][key]
                stage.update(elapsed_s=time.time()-stage['start'],returncode=rc)
                print(key,'ended',rc,flush=True)
                pending.remove(key)
                persist()
            if pending:
                time.sleep(.5)
        require(all(state['stages'][k]['returncode']==0 for k in keys),'failure in '+str(keys))
    try:
        persist()
        for index in range(COUNTS[phase]):
            require((base/phase/f'{index:03d}'/'sample.json').is_file(),'missing stop '+str(index))
        common=[phase,'--base',base,'--out',target]
        launch('prepare','build_scene',common+['--stage','prepare'])
        wait(['prepare'])
        state['dataset']=read(target/'prepared.json')
        launch('pgsr','build_scene',common+['--stage','train','--gpu',args.gpu])
        launch('geometry','geometry',['--scene',target])
        wait(['geometry','pgsr'])
        state['model']=read(target/'model.json')
        state['geometry']=read(target/'geometry/result.json')
        launch('verify','verify_scene',['--base',base,'--out',target,'--gpu',args.gpu])
        wait(['verify'])
        state['verify']=read(target/'verify/result.json')
        state['result']='completed'
    except Exception as e:
        state.update(result='failed',reason=str(e))
        raise
    finally:
        persist()


if __name__=='__main__':
    main()
