import argparse,json,urllib.request
from pathlib import Path
from .server import serve

def main():
    ap=argparse.ArgumentParser();sub=ap.add_subparsers(dest='command',required=True)
    s=sub.add_parser('serve');s.add_argument('--host',default='127.0.0.1');s.add_argument('--port',type=int,default=8765);s.add_argument('--data-dir');s.add_argument('--token-file')
    a=sub.add_parser('agent');a.add_argument('operation',choices=['next','heartbeat','event','complete','fail']);a.add_argument('--url',default='http://127.0.0.1:8765');a.add_argument('--token-file',required=True);a.add_argument('--task-id');a.add_argument('--json-file')
    w=sub.add_parser('worker',help='Persistent worker using an existing device plugin; no SSH creation')
    w.add_argument('--url',default='http://127.0.0.1:8765');w.add_argument('--token-file',required=True)
    w.add_argument('--plugin',required=True,help='path.py:factory exposing handlers')
    w.add_argument('--run-id',required=True);w.add_argument('--execute',action='store_true')
    args=ap.parse_args()
    if args.command=='worker':
        from .worker import serve_worker
        return serve_worker(args.url,args.token_file,args.plugin,args.run_id,args.execute)
    if args.command=='serve':return serve(args.host,args.port,args.data_dir,args.token_file)
    token=Path(args.token_file).read_text().strip()
    if args.operation=='next':path='/api/agent/next';data=None
    else:
        if not args.task_id:ap.error('--task-id is required')
        path=f'/api/agent/tasks/{args.task_id}/{args.operation}';data=Path(args.json_file).read_bytes() if args.json_file else b'{}'
    request=urllib.request.Request(args.url+path,data=data,headers={'Authorization':'Bearer '+token,'Content-Type':'application/json'})
    with urllib.request.urlopen(request,timeout=10) as response:print(response.read().decode())
if __name__=='__main__':main()
