#!/usr/bin/env python3
"""Restore the two owned visible cabinets to the independent plan while idle.

This is simulator fixture setup, never an inspection result or anomaly closure.
"""
import json
from pathlib import Path
import urllib.request

from cycle_scene import apply_layout, build_layout

ROOT=Path(__file__).resolve().parents[1]


def idle_guard():
    with urllib.request.urlopen('http://127.0.0.1:8765/api/cycle/state',timeout=5) as response:
        state=json.load(response)
    robot=state['robot']
    return (not state['busy'] and not state['reserved'] and not robot['manual']
        and not robot['active_actions'] and all(abs(value)<.025 for value in robot['velocity'])
        and all(robot['ages'].get(key,999)<1.5 for key in ('camera','clock','scan','odom')))


if __name__=='__main__':
    plan=json.loads((ROOT/'config/cabinet_plan.json').read_text())
    result=apply_layout(build_layout(plan,'normal',0),root=ROOT,guard=idle_guard,
                        evidence_dir=ROOT/'logs/cycle_scene_restore')
    print(json.dumps({'completed':result['completed'],'evidence_dir':result['evidence_dir'],
                      'scope':'Gazebo setup only; no observation or work-order changes'},indent=2))
