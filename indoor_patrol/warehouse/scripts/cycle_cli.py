#!/usr/bin/env python3
"""Pure-command client for the existing local workbench; starts no services."""
import argparse
import json
from pathlib import Path
import sys
import time
import urllib.error
import urllib.request

URL = 'http://127.0.0.1:8765'


def request(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(URL+path, data=data,
        headers={'Content-Type':'application/json'} if data else {})
    try:
        with urllib.request.urlopen(req,timeout=35) as response:
            return json.load(response)
    except urllib.error.HTTPError as exc:
        raise RuntimeError(exc.read().decode()) from exc


def compact(state):
    cycle = state.get('cycle') or {}
    return {key:cycle.get(key) for key in ('cycle_id','status','phase','scenario','seed','sequence_no',
        'sequence_total','error')} | {'busy':state.get('busy'),'reserved':state.get('reserved'),
        'orders':len(cycle.get('work_orders',[])),
        'closed':sum(order['status']=='closed' for order in cycle.get('work_orders',[]))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command',required=True)
    start = commands.add_parser('start')
    start.add_argument('--scenario',default='mixed',choices=['normal','wrong_cabinet','missing','occluded','mixed','seeded','manual'])
    start.add_argument('--seed',type=int,default=42)
    start.add_argument('--rounds',type=int,default=1)
    start.add_argument('--interval',type=float,default=0)
    start.add_argument('--layout',type=Path,help='JSON object containing overrides and/or occluded, for manual layout')
    commands.add_parser('status')
    commands.add_parser('history')
    commands.add_parser('stop')
    resume = commands.add_parser('resume')
    resume.add_argument('--note',required=True)
    wait = commands.add_parser('wait')
    wait.add_argument('--timeout',type=float,default=1200)
    export = commands.add_parser('export')
    export.add_argument('cycle_id')
    export.add_argument('output',type=Path)
    args = parser.parse_args()
    if args.command=='start':
        body = {'scenario':args.scenario,'seed':args.seed,'rounds':args.rounds,'interval_seconds':args.interval}
        if args.layout:
            layout = json.loads(args.layout.read_text())
            body.update({key:layout[key] for key in ('overrides','occluded') if key in layout})
        result = request('/api/cycle/start',body)
    elif args.command=='resume':
        result = request('/api/cycle/resume',{'action':'clear_occlusion_and_recheck','note':args.note})
    elif args.command=='stop':
        result = request('/api/cycle/stop',{})
    elif args.command=='status':
        result = compact(request('/api/cycle/state'))
    elif args.command=='history':
        result = request('/api/cycle/history')
    elif args.command=='export':
        if args.output.exists():
            raise ValueError('Export target already exists; choose a new filename')
        with urllib.request.urlopen(URL+'/api/cycle/archive/'+args.cycle_id,timeout=60) as response:
            data = response.read()
        # Exclusive creation protects an existing evidence archive.
        with args.output.open('xb') as output:
            output.write(data)
        result = {'export':str(args.output),'bytes':len(data)}
    else:
        deadline = time.monotonic()+args.timeout
        previous = None
        while time.monotonic()<deadline:
            state = request('/api/cycle/state')
            result = compact(state)
            marker = (result['cycle_id'],result['phase'],result['orders'],result['closed'],result['busy'])
            if marker!=previous:
                print(json.dumps(result,ensure_ascii=False),flush=True)
                previous=marker
            if not state['busy']:
                return 0 if result['status']=='completed' else 2
            time.sleep(1)
        raise TimeoutError('Wait timed out; no implicit cancel or scene mutation was sent')
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0


if __name__=='__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print(str(error),file=sys.stderr)
        sys.exit(1)
