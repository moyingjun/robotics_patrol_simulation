#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.57 — build the 16-slot small-warehouse Gazebo assets.

One generator, one resolved scene:
  design/rack_layout.yaml + plan_w257.yaml + sku_catalog.yaml
      -> config/scene_resolved.json   (every world pose / volume / marker plane)
      -> models/w257_low_rack_2x2     (same geometry as W2.55's low rack)
      -> models/w257_placard_<id>     (0.05 m quiet zone, like W2.55)
      -> models/w257_bin_<n>          (B2-D visuals, per-instance marker 20-29)
      -> world/w257_scn_a.sdf     (8x6 room, 4 racks, bins, placards, pads)
      -> config/build_checks.json     (geometry / collision / FOV checks)

The W2.55 design and B2-D assets are read only.  B2-D is imported for its
plate_visuals / box_visuals / collision / inertial helpers; nothing there is
written.

Rack local frame (same as W2.55): origin on the floor at the rack centre,
+x points to the rack BACK, the front face is local x = -0.50, width along y.
Rows: A yaw = +90 deg (front faces south, into the central aisle),
      B yaw = -90 deg (front faces north).
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
W257 = HERE.parent
ART = W257.parent
DESIGN = W257 / 'design'
B2D = ART / 'w2_54_b2_d_assets'

sys.path.insert(0, str(B2D / 'tools'))
import build_assets as b2d               # noqa: E402  (functions only; file untouched)

BACK_T, PLATE_T, CELL_T = b2d.BACK_T, b2d.PLATE_T, b2d.CELL_T
PLACARD_MARGIN_M = 0.05                   # W2.55 finding: 1-module quiet zone
BIN_MARGIN_M = 0.05
CAM_Z_M = 0.567
CAM_FWD_M = 0.08
CAM_W, CAM_H = 960, 540
HFOV = 1.1


# --------------------------------------------------------------------- maths --
def load_yaml(name):
    with open(DESIGN / name, 'r', encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def rot2(v, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


def world_of(rack, local):
    dx, dy = rot2((local[0], local[1]), rack['yaw_rad'])
    return (rack['pose_world_m'][0] + dx, rack['pose_world_m'][1] + dy, local[2])


def aabb_of_box(center, size, yaw, n=8):
    """World AABB of an oriented box (yaw about z)."""
    hx, hy, hz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
    pts = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                dx, dy = rot2((sx * hx, sy * hy), yaw)
                pts.append((center[0] + dx, center[1] + dy, center[2] + sz * hz))
    lo = tuple(min(p[i] for p in pts) for i in range(3))
    hi = tuple(max(p[i] for p in pts) for i in range(3))
    return lo, hi


def aabb_overlap(a, b, eps=1e-6):
    return all(a[0][i] < b[1][i] - eps and b[0][i] < a[1][i] - eps for i in range(3))


def aabb_contains(outer, inner, eps=1e-6):
    return all(outer[0][i] <= inner[0][i] + eps and inner[1][i] <= outer[1][i] + eps
               for i in range(3))


# ---------------------------------------------------------------- resolution --
def resolve(layout, plan, catalog):
    racks = {}
    for r in layout['racks']:
        racks[r['rack_id']] = {
            'rack_id': r['rack_id'], 'row': r.get('row'),
            'pose_world_m': list(r['pose_world_m']), 'yaw_rad': float(r['yaw_rad']),
            'model': r['model'],
        }
    model = layout['rack_model']
    levels = {lv['level_id']: lv for lv in model['levels']}
    bays = {b['column']: b for b in model['bays']}

    # rack part solids in world AABBs (same construction as the SDF builder)
    part_rows = []
    for p in model['parts']:
        if 'at_xy' in p:
            z0, z1 = p['center_z_range']
            for i, (px, py) in enumerate(p['at_xy']):
                part_rows.append({'name': f'{p["name"]}_{i}',
                                  'local_center': [px, py, (z0 + z1) / 2.0],
                                  'size': list(p['size'])})
        else:
            part_rows.append({'name': p['name'], 'local_center': list(p['center']),
                              'size': list(p['size'])})

    slots = {}
    order = []           # placard-ID order: rack order, then L1/L2, C1/C2
    rid_order = [r['rack_id'] for r in layout['racks']]
    for rid in rid_order:
        rack = racks[rid]
        for lv in (levels['L1'], levels['L2']):
            for col in ('C1', 'C2'):
                bay = bays[col]
                sid = f'{rid}-{lv["level_id"]}-{col}'
                local_lo = [-0.46, bay['local_y'] - bay['usable_half_width'],
                            lv['clear_z'][0]]
                local_hi = [0.46, bay['local_y'] + bay['usable_half_width'],
                            lv['clear_z'][1]]
                local_center = [(local_lo[i] + local_hi[i]) / 2.0 for i in range(3)]
                lo, hi = aabb_of_box(
                    world_of(rack, local_center),
                    (local_hi[0] - local_lo[0], local_hi[1] - local_lo[1],
                     local_hi[2] - local_lo[2]), rack['yaw_rad'])
                f = rot2((-1.0, 0.0), rack['yaw_rad'])
                slots[sid] = {
                    'slot_id': sid, 'rack_id': rid, 'level': lv['level_id'],
                    'column': col,
                    'rack_yaw_rad': rack['yaw_rad'],
                    'level_index': int(lv['level_id'][1]) - 1,
                    'deck_top_z_m': float(lv['deck_top_z']),
                    'clear_z': list(lv['clear_z']),
                    'bay_local_y': bay['local_y'],
                    'volume_min_world_m': [round(v, 4) for v in lo],
                    'volume_max_world_m': [round(v, 4) for v in hi],
                    'front_normal_world': [round(f[0], 6), round(f[1], 6), 0.0],
                    'placard_mount_world_m': [round(v, 4) for v in world_of(
                        rack, (-0.515, bay['local_y'], lv['deck_top_z'] + 0.15))],
                    'placard_mount_yaw_rad': rack['yaw_rad'],
                    'placard_marker_id': None,
                }
                # reference pose = centre of the slot opening plane (front face)
                ref = world_of(rack, (-0.46, bay['local_y'],
                                      (lv['clear_z'][0] + lv['clear_z'][1]) / 2.0))
                slots[sid]['reference_pose_world_m'] = [round(v, 4) for v in ref]
                order.append(sid)
    for i, sid in enumerate(order):
        slots[sid]['placard_marker_id'] = i

    # observation poses: one per rack, on the aisle side of its front face
    obs = []
    for o in layout['observation_poses']:
        rid = o['rack_id']
        obs.append({
            'pose_id': o['pose_id'], 'rack_id': rid,
            'pose_m': [float(v) for v in o['pose_m']],
            'yaw_rad': float(o['yaw_rad']),
            'distance_to_front_face_m': float(o.get('distance_to_front_face_m', 2.5)),
            'slots': [s['slot_id'] for s in slots.values() if s['rack_id'] == rid],
        })

    # plan: bins and placards with computed world poses
    scen = next(s for s in plan['scenarios'] if s['scenario_id'] == plan['default_scene'])
    sku = {s['sku_id']: s for s in catalog['skus']}
    bin_by_obj = {b['object_id']: b for b in catalog['bins']}
    bins, placards = [], []
    for sid in order:
        a = scen['slot_assignment'][sid]
        s = slots[sid]
        rack = racks[s['rack_id']]
        if a['state'] == 'OCCUPIED':
            b = bin_by_obj[a['object_id']]
            sk = sku[b['sku_id']]
            d = sk['dimensions_m']
            local = (-0.46 + d['x'] / 2.0, s['bay_local_y'], s['deck_top_z_m'] + d['z'] / 2.0)
            wc = world_of(rack, local)
            out = rot2((-1.0, 0.0), rack['yaw_rad'])
            right = (-out[1], out[0])          # up x outward, up = +z
            plate = (wc[0] + out[0] * (d['x'] / 2.0 + BACK_T + PLATE_T / 2.0),
                     wc[1] + out[1] * (d['x'] / 2.0 + BACK_T + PLATE_T / 2.0),
                     wc[2])
            patt = (plate[0] + out[0] * (PLATE_T / 2.0 + CELL_T / 2.0),
                    plate[1] + out[1] * (PLATE_T / 2.0 + CELL_T / 2.0), plate[2])
            bins.append({
                'object_id': b['object_id'], 'sku_id': b['sku_id'],
                'marker_id': int(b['marker_id']),
                'entity': b['object_id'].lower().replace('-', '_'),
                'model': b['model'],
                'slot_id': sid, 'plan_slot': sid,
                'pose_world_m': [round(v, 4) for v in wc],
                'yaw_rad': rack['yaw_rad'],
                'size_m': [d['x'], d['y'], d['z']],
                'marker_size_m': float(sk['label']['marker_size_m']),
                'plate_center_world': [round(v, 5) for v in plate],
                'pattern_center_world': [round(v, 5) for v in patt],
                'outward_world': [round(out[0], 6), round(out[1], 6), 0.0],
                'right_world': [round(right[0], 6), round(right[1], 6), 0.0],
            })
        elif a['state'] == 'EMPTY':
            assert int(a['placard_marker_id']) == s['placard_marker_id'], (
                sid, a['placard_marker_id'], s['placard_marker_id'])
            wc = s['placard_mount_world_m']
            out = rot2((-1.0, 0.0), rack['yaw_rad'])
            right = (-out[1], out[0])
            patt = [wc[0] + out[0] * (PLATE_T / 2.0 + CELL_T / 2.0),
                    wc[1] + out[1] * (PLATE_T / 2.0 + CELL_T / 2.0), wc[2]]
            placards.append({
                'marker_id': int(a['placard_marker_id']), 'slot_id': sid,
                'entity': f'placard_{a["placard_marker_id"]}',
                'model': f'w257_placard_{a["placard_marker_id"]}',
                'pose_world_m': [round(v, 4) for v in wc],
                'yaw_rad': rack['yaw_rad'],
                'marker_size_m': 0.24,
                'plate_center_world': [round(v, 5) for v in wc],
                'pattern_center_world': [round(v, 5) for v in patt],
                'outward_world': [round(out[0], 6), round(out[1], 6), 0.0],
                'right_world': [round(right[0], 6), round(right[1], 6), 0.0],
            })
        else:
            raise SystemExit(f'{sid}: unsupported state {a["state"]}')

    # solids: rack structure + bins (world AABBs)
    solids = []
    for rid, rack in racks.items():
        for p in part_rows:
            c = world_of(rack, p['local_center'])
            lo, hi = aabb_of_box(c, p['size'], rack['yaw_rad'])
            solids.append({'name': f'{rid}:{p["name"]}', 'kind': 'rack',
                           'aabb_min': [round(v, 5) for v in lo],
                           'aabb_max': [round(v, 5) for v in hi]})
    for b in bins:
        lo, hi = aabb_of_box(b['pose_world_m'], b['size_m'], b['yaw_rad'])
        solids.append({'name': f'{b["object_id"]}:bin', 'kind': 'bin',
                       'aabb_min': [round(v, 5) for v in lo],
                       'aabb_max': [round(v, 5) for v in hi]})

    markers = {}
    for b in bins:
        markers[int(b['marker_id'])] = {
            'marker_id': int(b['marker_id']), 'kind': 'bin', 'object_id': b['object_id'],
            'sku_id': b['sku_id'], 'slot_id': b['slot_id'],
            'size_m': b['marker_size_m'],
            'plate_center_world': b['plate_center_world'],
            'pattern_center_world': b['pattern_center_world'],
            'outward_world': b['outward_world'], 'right_world': b['right_world'],
        }
    for p in placards:
        markers[int(p['marker_id'])] = {
            'marker_id': int(p['marker_id']), 'kind': 'placard', 'object_id': None,
            'sku_id': None, 'slot_id': p['slot_id'], 'size_m': 0.24,
            'plate_center_world': p['plate_center_world'],
            'pattern_center_world': p['pattern_center_world'],
            'outward_world': p['outward_world'], 'right_world': p['right_world'],
        }

    scene_cfg = layout['scene']
    return {
        'schema': 'w257.scene_resolved.v1',
        'scene_name': scene_cfg['name'],
        'room': scene_cfg['room'],
        'floor_z': scene_cfg['floor_z'],
        'aisle': scene_cfg['aisle'],
        'home': {'pose_m': scene_cfg['home_pose']['pose_m'],
                 'yaw_rad': scene_cfg['home_pose']['yaw_rad']},
        'map_offset': {'x': round(-scene_cfg['home_pose']['pose_m'][0], 4),
                       'y': round(-scene_cfg['home_pose']['pose_m'][1], 4),
                       'note': 'map = world + offset; SLAM anchors map at HOME spawn'},
        'receive_zone': scene_cfg['receive_zone'],
        'ship_zone': scene_cfg['ship_zone'],
        'rack_model': {'model_name': model['model_name'],
                       'parts': part_rows,
                       'levels': model['levels'], 'bays': model['bays']},
        'racks': list(racks.values()),
        'slots': [slots[sid] for sid in order],
        'observation_poses': obs,
        'bins': bins, 'placards': placards, 'markers': markers,
        'solids': solids,
        'camera': layout['camera'],
        'plan': {'scenario_id': scen['scenario_id'],
                 'slot_assignment': scen['slot_assignment'],
                 'expected_observation': scen['expected_observation'],
                 'counts': scen['counts'],
                 'expected_anomalies': scen.get('expected_anomalies') or []},
    }


# -------------------------------------------------------------- scenarios --
def scenario_entities(rc_ref, catalog, scen):
    """Bins / placards / markers / solids of one scenario, on the reference geometry.

    The reference resolved scene (SCN-A) supplies slot volumes, rack poses and
    the marker identity table.  A scenario only changes WHICH bin sits in WHICH
    slot and which placard is mounted where; every world pose is recomputed with
    the same rack-rotation maths as resolve(), so a misplaced bin is generated
    where it physically stands, never where the plan says it should be.
    """
    slots = {s['slot_id']: s for s in rc_ref['slots']}
    racks = {r['rack_id']: r for r in rc_ref['racks']}
    sku = {s['sku_id']: s for s in catalog['skus']}
    bin_by_obj = {b['object_id']: b for b in catalog['bins']}
    bins, placards = [], []
    for sid in [s['slot_id'] for s in rc_ref['slots']]:
        a = scen['slot_assignment'][sid]
        s = slots[sid]
        rack = racks[s['rack_id']]
        if a['state'] == 'OCCUPIED':
            b = bin_by_obj[a['object_id']]
            sk = sku[b['sku_id']]
            d = sk['dimensions_m']
            local = (-0.46 + d['x'] / 2.0, s['bay_local_y'],
                     s['deck_top_z_m'] + d['z'] / 2.0)
            wc = world_of(rack, local)
            out = rot2((-1.0, 0.0), rack['yaw_rad'])
            right = (-out[1], out[0])
            plate = (wc[0] + out[0] * (d['x'] / 2.0 + BACK_T + PLATE_T / 2.0),
                     wc[1] + out[1] * (d['x'] / 2.0 + BACK_T + PLATE_T / 2.0),
                     wc[2])
            patt = (plate[0] + out[0] * (PLATE_T / 2.0 + CELL_T / 2.0),
                    plate[1] + out[1] * (PLATE_T / 2.0 + CELL_T / 2.0), plate[2])
            bins.append({
                'object_id': b['object_id'], 'sku_id': b['sku_id'],
                'marker_id': int(b['marker_id']),
                'entity': b['object_id'].lower().replace('-', '_'),
                'model': b['model'],
                'slot_id': sid, 'plan_slot': sid,
                'pose_world_m': [round(v, 4) for v in wc],
                'yaw_rad': rack['yaw_rad'],
                'size_m': [d['x'], d['y'], d['z']],
                'marker_size_m': float(sk['label']['marker_size_m']),
                'plate_center_world': [round(v, 5) for v in plate],
                'pattern_center_world': [round(v, 5) for v in patt],
                'outward_world': [round(out[0], 6), round(out[1], 6), 0.0],
                'right_world': [round(right[0], 6), round(right[1], 6), 0.0],
            })
        elif a['state'] == 'EMPTY':
            assert int(a['placard_marker_id']) == s['placard_marker_id'], (
                sid, a['placard_marker_id'], s['placard_marker_id'])
            wc = s['placard_mount_world_m']
            out = rot2((-1.0, 0.0), rack['yaw_rad'])
            right = (-out[1], out[0])
            patt = [wc[0] + out[0] * (PLATE_T / 2.0 + CELL_T / 2.0),
                    wc[1] + out[1] * (PLATE_T / 2.0 + CELL_T / 2.0), wc[2]]
            placards.append({
                'marker_id': int(a['placard_marker_id']), 'slot_id': sid,
                'entity': f'placard_{a["placard_marker_id"]}',
                'model': f'w257_placard_{a["placard_marker_id"]}',
                'pose_world_m': [round(v, 4) for v in wc],
                'yaw_rad': rack['yaw_rad'],
                'marker_size_m': 0.24,
                'plate_center_world': [round(v, 5) for v in wc],
                'pattern_center_world': [round(v, 5) for v in patt],
                'outward_world': [round(out[0], 6), round(out[1], 6), 0.0],
                'right_world': [round(right[0], 6), round(right[1], 6), 0.0],
            })
        else:
            raise SystemExit(f'{sid}: unsupported state {a["state"]}')

    solids = [dict(s) for s in rc_ref['solids'] if s['kind'] == 'rack']
    for b in bins:
        lo, hi = aabb_of_box(b['pose_world_m'], b['size_m'], b['yaw_rad'])
        solids.append({'name': f'{b["object_id"]}:bin', 'kind': 'bin',
                       'aabb_min': [round(v, 5) for v in lo],
                       'aabb_max': [round(v, 5) for v in hi]})

    markers = {}
    for b in bins:
        markers[int(b['marker_id'])] = {
            'marker_id': int(b['marker_id']), 'kind': 'bin',
            'object_id': b['object_id'], 'sku_id': b['sku_id'],
            'slot_id': b['slot_id'], 'size_m': b['marker_size_m'],
            'plate_center_world': b['plate_center_world'],
            'pattern_center_world': b['pattern_center_world'],
            'outward_world': b['outward_world'], 'right_world': b['right_world'],
        }
    for p in placards:
        markers[int(p['marker_id'])] = {
            'marker_id': int(p['marker_id']), 'kind': 'placard', 'object_id': None,
            'sku_id': None, 'slot_id': p['slot_id'], 'size_m': 0.24,
            'plate_center_world': p['plate_center_world'],
            'pattern_center_world': p['pattern_center_world'],
            'outward_world': p['outward_world'], 'right_world': p['right_world'],
        }

    occluders = []
    for o in scen.get('occluders') or []:
        px, py, pz = o['pose_m']
        sx, sy, sz = o['size_m']
        occluders.append({
            'id': o['id'], 'pose_m': list(o['pose_m']), 'size_m': list(o['size_m']),
            'aabb_min': [round(px - sx / 2.0, 5), round(py - sy / 2.0, 5),
                         round(pz - sz / 2.0, 5)],
            'aabb_max': [round(px + sx / 2.0, 5), round(py + sy / 2.0, 5),
                         round(pz + sz / 2.0, 5)],
        })
    return bins, placards, markers, solids, occluders


# ------------------------------------------------------------------- models --
def write_model(name, sdf, description, static):
    d = W257 / 'models' / name
    d.mkdir(parents=True, exist_ok=True)
    (d / 'model.sdf').write_text(sdf, encoding='utf-8')
    (d / 'model.config').write_text(
        '<?xml version="1.0" ?>\n<model>\n'
        f'  <name>{name}</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.9">model.sdf</sdf>\n'
        '  <author><name>W2.57</name></author>\n'
        f'  <description>{description}</description>\n</model>\n', encoding='utf-8')


def build_low_rack(rack_model, name='w257_low_rack_2x2'):
    parts = {p['name']: p for p in rack_model['parts']}
    vis, col = [], []
    metal = (0.42, 0.44, 0.47, 1.0)
    deck_c = (0.55, 0.57, 0.60, 1.0)
    plinth_c = (0.18, 0.19, 0.20, 1.0)
    mu = {'mu': 0.9, 'mu2': 0.9}

    p = parts['plinth']
    vis.append(b2d.visual('plinth', p['size'], p['center'], plinth_c, 0.10))
    col.append(b2d.collision('plinth_c', p['size'], p['center'], mu['mu'], mu['mu2']))
    for pname, colour, spec in (('posts', metal, 0.25), ('deck_L1', deck_c, 0.30),
                                ('deck_L2', deck_c, 0.30),
                                ('top_beam_front', metal, 0.25),
                                ('top_beam_back', metal, 0.25)):
        prt = parts[pname]
        if 'at_xy' in prt:
            z0, z1 = prt['center_z_range']
            for i, (px, py) in enumerate(prt['at_xy']):
                c = (px, py, (z0 + z1) / 2.0)
                vis.append(b2d.visual(f'{pname}_{i}', prt['size'], c, colour, spec))
                col.append(b2d.collision(f'{pname}_{i}_c', prt['size'], c, mu['mu'], mu['mu2']))
        else:
            vis.append(b2d.visual(pname, prt['size'], prt['center'], colour, spec))
            col.append(b2d.collision(f'{pname}_c', prt['size'], prt['center'],
                                     mu['mu'], mu['mu2']))
    body = ('\n'.join(vis) + '\n' + '\n'.join(col))
    sdf = ('<?xml version="1.0" ?>\n<sdf version="1.9">\n'
           f'  <model name="{name}">\n    <static>true</static>\n    <link name="link">\n'
           f'{body}\n    </link>\n  </model>\n</sdf>\n')
    return sdf


def build_placard(marker_id, pattern):
    name = f'w257_placard_{marker_id}'
    visuals = [b2d.plate_visuals('marker', (0.0, 0.0, 0.0), '-x', pattern, 0.24,
                                 PLACARD_MARGIN_M)]
    visuals.append(b2d.visual('bracket', (0.03, 0.02, 0.06), (0.018, 0.0, -0.145),
                              (0.55, 0.55, 0.58, 1.0), 0.2))
    visuals.append(b2d.visual('foot', (0.10, 0.10, 0.012), (0.018, 0.0, -0.176),
                              (0.35, 0.36, 0.38, 1.0), 0.2))
    sdf = ('<?xml version="1.0" ?>\n<sdf version="1.9">\n'
           f'  <model name="{name}">\n    <static>true</static>\n    <link name="link">\n'
           + '\n'.join(visuals) +
           '\n    </link>\n  </model>\n</sdf>\n')
    return sdf


def build_bin(bin_info, sku_design, b2d_sku, pattern):
    """Dynamic bin: B2-D body visuals + this instance's marker plate."""
    name = bin_info['model']
    d = sku_design['dimensions_m']
    dims = (float(d['x']), float(d['y']), float(d['z']))
    sku = dict(b2d_sku)                          # copy; B2-D dict untouched
    sku['_pattern'] = pattern
    sku['label'] = dict(sku['label'])
    sku['label']['marker_size_m'] = float(sku_design['label']['marker_size_m'])
    sku['label']['plate_margin_m'] = BIN_MARGIN_M
    sku['label']['side'] = '-x'
    mats = {'plastic': (0.70, 0.65), 'metal': (0.45, 0.40),
            'cardboard': (0.55, 0.50)}[sku.get('material', 'plastic')]
    body = '\n'.join([
        b2d.inertial_xml(float(sku.get('mass_kg', 2.0)), dims),
        b2d.collision('collision', dims, (0, 0, 0), mats[0], mats[1]),
        b2d.box_visuals(sku),
    ])
    sdf = ('<?xml version="1.0" ?>\n<sdf version="1.9">\n'
           f'  <model name="{name}">\n    <static>false</static>\n    <link name="link">\n'
           f'{body}\n    </link>\n  </model>\n</sdf>\n')
    return sdf


# -------------------------------------------------------------------- world --
def build_world(rc):
    room = rc['room']
    rx0, rx1 = room['x_min'], room['x_max']
    ry0, ry1 = room['y_min'], room['y_max']
    wh, wt = room['wall_height'], room['wall_thickness']
    wx = (rx1 - rx0) + 2 * wt
    wy = (ry1 - ry0) + 2 * wt
    wall_c = (0.42, 0.44, 0.46, 1.0)
    floor_c = (0.55, 0.57, 0.58, 1.0)
    cx, cy = (rx0 + rx1) / 2.0, (ry0 + ry1) / 2.0

    def mat(rgba, specular=0.15):
        r, g, b, a = rgba
        return (f'<material><ambient>{r:.4f} {g:.4f} {b:.4f} {a}</ambient>'
                f'<diffuse>{r:.4f} {g:.4f} {b:.4f} {a}</diffuse>'
                f'<specular>{specular:.2f} {specular:.2f} {specular:.2f} 1</specular>'
                '<emissive>0 0 0 1</emissive></material>')

    def pad(name, zone, rgba):
        px, py, _ = zone['pose_m']
        sx, sy = zone['size_m'][:2]
        return (f'    <model name="{name}"><static>true</static><pose>{px} {py} 0.002 0 0 0</pose>'
                f'<link name="link"><visual name="v"><geometry><box><size>{sx} {sy} 0.004</size>'
                f'</box></geometry>{mat(rgba, 0.05)}</visual></link></model>')

    lines = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.9">',
        '  <world name="default">',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
        '      <render_engine>ogre2</render_engine>',
        '    </plugin>',
        '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <physics name="3ms" type="ode">',
        '      <max_step_size>0.003</max_step_size>',
        '      <real_time_factor>1</real_time_factor>',
        '    </physics>',
        '    <scene><ambient>0.62 0.62 0.62 1</ambient><shadows>false</shadows></scene>',
        '    <light type="directional" name="sun">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 10 0 0 0</pose>',
        '      <diffuse>0.8 0.8 0.8 1</diffuse><specular>0.15 0.15 0.15 1</specular>',
        '      <direction>-0.3 0.2 -0.9</direction>',
        '    </light>',
        '    <light type="directional" name="fill">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 8 0 0 0</pose>',
        '      <diffuse>0.35 0.35 0.38 1</diffuse><specular>0.05 0.05 0.05 1</specular>',
        '      <direction>0.65 -0.35 -0.67</direction>',
        '    </light>',
        f'    <model name="floor"><static>true</static><pose>{cx} {cy} -0.05 0 0 0</pose>'
        f'<link name="link">'
        f'<collision name="c"><geometry><box><size>{wx} {wy} 0.1</size></box></geometry></collision>'
        f'<visual name="v"><geometry><box><size>{wx} {wy} 0.1</size></box></geometry>'
        f'{mat(floor_c)}</visual></link></model>',
    ]
    for nm, px, py, sx, sy in (
            ('south_wall', cx, ry0 - wt / 2.0, wx, wt),
            ('north_wall', cx, ry1 + wt / 2.0, wx, wt),
            ('west_wall', rx0 - wt / 2.0, cy, wt, wy),
            ('east_wall', rx1 + wt / 2.0, cy, wt, wy)):
        lines.append(
            f'    <model name="{nm}"><static>true</static><pose>{px} {py} {wh / 2.0} 0 0 0</pose>'
            f'<link name="link">'
            f'<collision name="c"><geometry><box><size>{sx} {sy} {wh}</size></box></geometry></collision>'
            f'<visual name="v"><geometry><box><size>{sx} {sy} {wh}</size></box></geometry>'
            f'{mat(wall_c)}</visual></link></model>')

    lines.append(pad('receive_pad', rc['receive_zone'], (0.10, 0.42, 0.18, 1.0)))
    lines.append(pad('ship_pad', rc['ship_zone'], (0.72, 0.55, 0.08, 1.0)))

    for r in rc['racks']:
        px, py, pz = r['pose_world_m']
        lines.append(
            f'    <include><uri>model://{r["model"]}</uri>'
            f'<name>{r["rack_id"].lower()}_rack</name>'
            f'<pose>{px} {py} {pz} 0 0 {r["yaw_rad"]}</pose></include>')
    for b in rc['bins']:
        px, py, pz = b['pose_world_m']
        lines.append(
            f'    <include><uri>model://{b["model"]}</uri>'
            f'<name>{b["entity"]}</name>'
            f'<pose>{px} {py} {pz} 0 0 {b["yaw_rad"]}</pose></include>')
    for p in rc['placards']:
        px, py, pz = p['pose_world_m']
        lines.append(
            f'    <include><uri>model://{p["model"]}</uri>'
            f'<name>{p["entity"]}</name>'
            f'<pose>{px} {py} {pz} 0 0 {p["yaw_rad"]}</pose></include>')
    # SCN-D static occluder(s): plain static boxes (the pallet stack proxy).  They
    # are part of the world's collision geometry and of the camera's line of
    # sight; the visibility check uses the same AABB.
    for o in rc.get('occluders') or []:
        px, py, pz = o['pose_m']
        sx, sy, sz = o['size_m']
        lines.append(
            f'    <model name="{o["id"].lower().replace("-", "_")}"><static>true</static>'
            f'<pose>{px} {py} {pz} 0 0 0</pose><link name="link">'
            f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
            f'<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'{mat((0.55, 0.42, 0.26, 1.0))}</visual></link></model>')
    lines.append('  </world>\n</sdf>\n')
    return '\n'.join(lines)


# ------------------------------------------------------------------- checks --
def camera_of(pose, yaw):
    return (pose[0] + CAM_FWD_M * math.cos(yaw),
            pose[1] + CAM_FWD_M * math.sin(yaw), CAM_Z_M, yaw)


def to_camera(pt, cam):
    cx, cy, cz, yaw = cam
    dx, dy, dz = pt[0] - cx, pt[1] - cy, pt[2] - cz
    fwd = (math.cos(yaw), math.sin(yaw), 0.0)
    right = (math.sin(yaw), -math.cos(yaw), 0.0)
    return (dx * right[0] + dy * right[1], -dz, dx * fwd[0] + dy * fwd[1])


def project(pt, cam):
    x, y, z = to_camera(pt, cam)
    if z <= 0.02:
        return None
    fx = (CAM_W / 2.0) / math.tan(HFOV / 2.0)
    return (fx * x / z + CAM_W / 2.0, fx * y / z + CAM_H / 2.0)


def box_corners(lo, hi):
    return [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
            for z in (lo[2], hi[2])]


def seg_hits_aabb(o, p, lo, hi, eps=1e-9):
    """Does segment o->p hit the AABB [lo, hi]?  (slab test, same as B2-B's model)"""
    t0, t1 = 0.0, 1.0
    for i in range(3):
        d = p[i] - o[i]
        if abs(d) < eps:
            if o[i] < lo[i] or o[i] > hi[i]:
                return False
        else:
            ta = (lo[i] - o[i]) / d
            tb = (hi[i] - o[i]) / d
            if ta > tb:
                ta, tb = tb, ta
            if ta > t0:
                t0 = ta
            if tb < t1:
                t1 = tb
            if t0 > t1:
                return False
    return True


def slot_visible_fraction(slot, cam, solids, n=5):
    """Visible fraction of a slot opening, middle 80 %, 1 cm in front of the face."""
    lo, hi = slot['volume_min_world_m'], slot['volume_max_world_m']
    nrm = slot['front_normal_world']
    axis = 0 if abs(nrm[0]) > 0.5 else 1
    sign = 1.0 if nrm[axis] > 0 else -1.0
    lat = 1 - axis
    plane = (hi[axis] + 0.01) if sign > 0 else (lo[axis] - 0.01)
    origin = (cam[0], cam[1], cam[2])
    seen = 0
    for i in range(n):
        for j in range(n):
            p = [0.0, 0.0, 0.0]
            p[axis] = plane
            p[lat] = lo[lat] + (hi[lat] - lo[lat]) * (0.1 + 0.8 * (i + 0.5) / n)
            p[2] = lo[2] + (hi[2] - lo[2]) * (0.1 + 0.8 * (j + 0.5) / n)
            if not any(seg_hits_aabb(origin, p, s['aabb_min'], s['aabb_max'])
                       for s in solids):
                seen += 1
    return seen / float(n * n)


def dist_point_aabb(px, py, box):
    dx = max(box['aabb_min'][0] - px, 0.0, px - box['aabb_max'][0])
    dy = max(box['aabb_min'][1] - py, 0.0, py - box['aabb_max'][1])
    return math.hypot(dx, dy)


def run_scenario_checks(rc, scen):
    """S12 visibility pattern (occluded slots must really be blocked) + S13
    occluder placement: no intersection with racks/bins, clear of the robot route."""
    results = []

    def chk(cid, ok, detail):
        results.append({'id': cid, 'status': 'PASS' if ok else 'FAIL', 'detail': detail})
        return ok

    slots = {s['slot_id']: s for s in rc['slots']}
    struct = ([s for s in rc['solids'] if s['kind'] == 'rack']
              + [{'aabb_min': o['aabb_min'], 'aabb_max': o['aabb_max'],
                  'name': f'occluder:{o["id"]}', 'kind': 'occluder'}
                 for o in rc.get('occluders') or []])
    expected = scen['expected_observation']
    vis_rows, bad = {}, []
    for o in rc['observation_poses']:
        cam = camera_of(o['pose_m'], o['yaw_rad'])
        for sid in o['slots']:
            v = round(slot_visible_fraction(slots[sid], cam, struct), 3)
            vis_rows[f'{o["pose_id"]}:{sid}'] = v
            exp = expected.get(sid) or {}
            want_occluded = (exp.get('state') == 'UNKNOWN'
                             and exp.get('unknown_reason') == 'OCCLUDED')
            if want_occluded and not (v < 0.90):
                bad.append((sid, 'expected_occluded_but_visible', v))
            if not want_occluded and v < 0.90:
                bad.append((sid, 'unexpected_occlusion', v))
    chk('S12', not bad, f'visibility pattern matches scenario: {bad or "ok"} '
                        f'(min visible {min(vis_rows.values()):.2f})')

    occ_bad, clearances = [], {}
    for o in rc.get('occluders') or []:
        box = {'aabb_min': o['aabb_min'], 'aabb_max': o['aabb_max']}
        for s in rc['solids']:
            if aabb_overlap((box['aabb_min'], box['aabb_max']),
                            (s['aabb_min'], s['aabb_max'])):
                occ_bad.append(f'{o["id"]}~{s["name"]}')
        pts = [rc['home']['pose_m']] + [p['pose_m'] for p in rc['observation_poses']]
        seq = pts + [rc['home']['pose_m']]
        dmin = 1e9
        for a, b in zip(seq[:-1], seq[1:]):
            n = max(2, int(math.dist(a[:2], b[:2]) / 0.02))
            for k in range(n + 1):
                t = k / float(n)
                px = a[0] + (b[0] - a[0]) * t
                py = a[1] + (b[1] - a[1]) * t
                dmin = min(dmin, dist_point_aabb(px, py, box))
        clearances[o['id']] = round(dmin, 3)
        if dmin < 0.55:
            occ_bad.append(f'{o["id"]}~route:{dmin:.2f}m')
    chk('S13', not occ_bad, f'occluders clear of racks/bins and route >= 0.55 m: '
                            f'{occ_bad or "ok"} {clearances}')
    return {'results': results, 'visibility': vis_rows, 'clearances': clearances}


def run_checks(rc):
    results = []

    def chk(cid, ok, detail):
        results.append({'id': cid, 'status': 'PASS' if ok else 'FAIL', 'detail': detail})
        return ok

    slots = {s['slot_id']: s for s in rc['slots']}
    racks = {r['rack_id']: r for r in rc['racks']}
    rack_solids = [s for s in rc['solids'] if s['kind'] == 'rack']
    bin_solids = [s for s in rc['solids'] if s['kind'] == 'bin']

    # S01: 16 slots, 4 racks, unique ids, unique placard ids
    chk('S01', len(slots) == 16 and len(racks) == 4
        and len({s['placard_marker_id'] for s in rc['slots']}) == 16,
        f'slots={len(slots)} racks={len(racks)} unique placard ids')

    # S02: every bin fully inside its slot volume; marker plate in front of it
    bad = []
    for b in rc['bins']:
        s = slots[b['slot_id']]
        lo, hi = aabb_of_box(b['pose_world_m'], b['size_m'], b['yaw_rad'])
        if not aabb_contains((s['volume_min_world_m'], s['volume_max_world_m']), (lo, hi),
                             eps=0.005):
            bad.append(b['object_id'])
    chk('S02', not bad, f'bins inside slot volumes: {bad or "ok"}')

    # S03: no bin-bin or bin-rack collision
    hits = []
    for i, a in enumerate(bin_solids):
        box = (a['aabb_min'], a['aabb_max'])
        for other in bin_solids[i + 1:] + rack_solids:
            if aabb_overlap(box, (other['aabb_min'], other['aabb_max'])):
                hits.append(f'{a["name"]}~{other["name"]}')
    chk('S03', not hits, f'no bin intersections: {hits or "ok"}')

    # S04: racks do not intersect each other and leave the stated aisle / end gaps
    rh = []
    for i, a in enumerate(racks.values()):
        for b in list(racks.values())[i + 1:]:
            aabbs = []
            for r in (a, b):
                parts = [s for s in rack_solids if s['name'].startswith(r['rack_id'] + ':')]
                aabbs.append((min(p['aabb_min'][0] for p in parts),
                              max(p['aabb_max'][0] for p in parts),
                              min(p['aabb_min'][1] for p in parts),
                              max(p['aabb_max'][1] for p in parts)))
            (ax0, ax1, ay0, ay1), (bx0, bx1, by0, by1) = aabbs
            if ax0 < bx1 and bx0 < ax1 and ay0 < by1 and by0 < ay1:
                rh.append(f'{a["rack_id"]}~{b["rack_id"]}')
    chk('S04', not rh, f'racks disjoint: {rh or "ok"}')

    # S05: every observation pose is 2.50 m from its rack front face and outside solids
    bad = []
    for o in rc['observation_poses']:
        rack = racks[o['rack_id']]
        f = rot2((-1.0, 0.0), rack['yaw_rad'])
        front = (rack['pose_world_m'][0] + 0.50 * f[0],
                 rack['pose_world_m'][1] + 0.50 * f[1])
        d = math.hypot(o['pose_m'][0] - front[0], o['pose_m'][1] - front[1])
        if abs(d - o['distance_to_front_face_m']) > 1e-3:
            bad.append((o['pose_id'], round(d, 3)))
    chk('S05', not bad, f'observation distance 2.50 m: {bad or "ok"}')

    # S06: all 32 slot-volume corners of the 4 responsible slots project in frame,
    #      and the same-row neighbour rack is NOT fully in frame (no cross evidence)
    proj_bad, neighbour_in = [], []
    for o in rc['observation_poses']:
        cam = camera_of(o['pose_m'], o['yaw_rad'])
        for sid in o['slots']:
            s = slots[sid]
            pts = [project(p, cam) for p in box_corners(s['volume_min_world_m'],
                                                        s['volume_max_world_m'])]
            if any(p is None or not (0 <= p[0] < CAM_W and 0 <= p[1] < CAM_H) for p in pts):
                proj_bad.append((o['pose_id'], sid))
        for sid, s in slots.items():
            if s['rack_id'] == o['rack_id']:
                continue
            pts = [project(p, cam) for p in box_corners(s['volume_min_world_m'],
                                                        s['volume_max_world_m'])]
            if all(p is not None and 0 <= p[0] < CAM_W and 0 <= p[1] < CAM_H for p in pts):
                neighbour_in.append((o['pose_id'], sid))
    chk('S06', not proj_bad, f'responsible slots fully in frame: {proj_bad or "ok"}')
    chk('S07', not neighbour_in, f'other racks not fully in frame: {neighbour_in or "ok"}')

    # S08: nominal marker side at the observation poses
    fx = (CAM_W / 2.0) / math.tan(HFOV / 2.0)
    sides = {}
    for o in rc['observation_poses']:
        cam = camera_of(o['pose_m'], o['yaw_rad'])
        vals = []
        for m in rc['markers'].values():
            if m['slot_id'].split('-')[0] != o['rack_id']:
                continue
            d = math.dist((cam[0], cam[1], cam[2]), m['pattern_center_world'])
            vals.append(round(m['size_m'] * fx / d, 1))
        sides[o['pose_id']] = min(vals) if vals else None
    chk('S08', all(v is not None and v >= 55 for v in sides.values()),
        f'min marker side px per pose: {sides} (reliable floor 45 px)')

    # S09: bin marker plate is just in front of the bin body and only
    #      protrudes a few mm beyond the slot's opening plane (into the aisle)
    bad = []
    for b in rc['bins']:
        s = slots[b['slot_id']]
        out = b['outward_world']
        body_front = (b['pose_world_m'][0] + out[0] * b['size_m'][0] / 2.0,
                      b['pose_world_m'][1] + out[1] * b['size_m'][0] / 2.0)
        plate = (b['pattern_center_world'][0], b['pattern_center_world'][1])
        ahead = ((plate[0] - body_front[0]) * out[0] + (plate[1] - body_front[1]) * out[1])
        vc = [(s['volume_min_world_m'][i] + s['volume_max_world_m'][i]) / 2.0
              for i in range(3)]
        half_depth = ((s['volume_max_world_m'][0] - s['volume_min_world_m'][0]) / 2.0
                      if abs(out[0]) > 0.5
                      else (s['volume_max_world_m'][1] - s['volume_min_world_m'][1]) / 2.0)
        protrude = ((plate[0] - vc[0]) * out[0] + (plate[1] - vc[1]) * out[1]) - half_depth
        if ahead <= 0 or not (-0.01 <= protrude <= 0.03):
            bad.append((b['object_id'], round(ahead, 4), round(protrude, 4)))
    chk('S09', not bad, f'bin markers face outward, protrude <= 3 cm: {bad or "ok"}')

    # S10: slot volumes of different racks do not overlap; same rack columns separated
    ov = []
    ids = list(slots)
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            sa, sb = slots[a], slots[b]
            if aabb_overlap((sa['volume_min_world_m'], sa['volume_max_world_m']),
                            (sb['volume_min_world_m'], sb['volume_max_world_m']),
                            eps=0.02):
                ov.append(f'{a}~{b}')
    chk('S10', not ov, f'slot volumes disjoint: {ov or "ok"}')

    # S11: marker corner order is [TL, TR, BR, BL] as seen from the observation
    #      pose that faces the rack (guards the outward/right-vector signs)
    bad = []
    for o in rc['observation_poses']:
        cam = camera_of(o['pose_m'], o['yaw_rad'])
        for m in rc['markers'].values():
            if m['slot_id'].split('-')[0] != o['rack_id']:
                continue
            c, h, r = m['pattern_center_world'], m['size_m'] / 2.0, m['right_world']
            corners = [(c[0] - r[0] * h, c[1] - r[1] * h, c[2] + h),
                       (c[0] + r[0] * h, c[1] + r[1] * h, c[2] + h),
                       (c[0] + r[0] * h, c[1] + r[1] * h, c[2] - h),
                       (c[0] - r[0] * h, c[1] - r[1] * h, c[2] - h)]
            pr = [project(p, cam) for p in corners]
            if any(p is None for p in pr):
                bad.append((o['pose_id'], m['marker_id'], 'behind'))
                continue
            if not (pr[0][0] < pr[1][0] - 1 and pr[0][1] < pr[3][1] - 1
                    and pr[2][0] > pr[3][0] + 1 and pr[2][1] > pr[1][1] + 1):
                bad.append((o['pose_id'], m['marker_id'], 'order'))
    chk('S11', not bad, f'marker corners TL-TR-BR-BL from facing pose: {bad or "ok"}')

    return {'schema': 'w257.build_checks.v1', 'checks': len(results),
            'failed': sum(1 for r in results if r['status'] == 'FAIL'),
            'results': results}


# --------------------------------------------------------------------- main --
def slug(scenario_id):
    return scenario_id.lower().replace('-', '_')


def main():
    import argparse
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    ap = argparse.ArgumentParser()
    ap.add_argument('--no-world', action='store_true', help='resolve + checks only')
    args = ap.parse_args()

    layout = load_yaml('rack_layout.yaml')
    plan = load_yaml('plan_w257.yaml')
    catalog = load_yaml('sku_catalog.yaml')
    patterns = json.loads((B2D / 'config/aruco_patterns.json').read_text(encoding='utf-8'))
    b2d_cat = yaml.safe_load((B2D / 'config/sku_catalog.yaml').read_text(encoding='utf-8'))
    b2d_sku = {s['sku_id']: s for s in b2d_cat['skus']}

    # Reference resolution (SCN-A): slot geometry + the marker identity table.
    # Every consumer (vision / GT / inventory / console) reads this file, so the
    # identity table never contains the abnormal placement's answer.
    rc_ref = resolve(layout, plan, catalog)
    (W257 / 'config').mkdir(parents=True, exist_ok=True)
    (W257 / 'config' / 'scene_resolved.json').write_text(
        json.dumps(rc_ref, ensure_ascii=False, indent=2), encoding='utf-8')
    print(f'resolved {W257 / "config" / "scene_resolved.json"} '
          f'({len(rc_ref["slots"])} slots, {len(rc_ref["bins"])} bins, '
          f'{len(rc_ref["placards"])} placards)')

    scenarios = plan['scenarios']
    rc_sc = {}
    all_out = {'schema': 'w257.build_checks.v1', 'reference_scene': plan['reference_plan'],
               'scenarios': {}, 'failed': 0, 'checks': 0}
    for scen in scenarios:
        sid = scen['scenario_id']
        bins, placards, markers, solids, occluders = scenario_entities(
            rc_ref, catalog, scen)
        row = dict(rc_ref)
        row.update({
            'bins': bins, 'placards': placards, 'markers': markers, 'solids': solids,
            'occluders': occluders,
            'plan': {'scenario_id': sid,
                     'slot_assignment': scen['slot_assignment'],
                     'expected_observation': scen['expected_observation'],
                     'counts': scen['counts'],
                     'expected_anomalies': scen.get('expected_anomalies') or [],
                     'deviations_from_plan': scen.get('deviations_from_plan') or []},
        })
        rc_sc[sid] = row
        checks = run_checks(row)
        scen_chk = run_scenario_checks(row, scen)
        results = checks['results'] + scen_chk['results']
        failed = sum(1 for r in results if r['status'] == 'FAIL')
        all_out['scenarios'][sid] = {
            'checks': len(results), 'failed': failed, 'results': results,
            'visibility': scen_chk['visibility'],
            'occluder_clearances': scen_chk['clearances'],
        }
        all_out['checks'] += len(results)
        all_out['failed'] += failed
        print(f'--- {sid}: {len(results) - failed}/{len(results)} checks passed')
        for r in results:
            print(f'[{r["status"]}] {sid}/{r["id"]} {r["detail"]}')

    (W257 / 'config' / 'build_checks.json').write_text(
        json.dumps(all_out, ensure_ascii=False, indent=2), encoding='utf-8')
    print(f'-> build checks {all_out["checks"] - all_out["failed"]}/'
          f'{all_out["checks"]} passed')

    if args.no_world:
        return 0 if all_out['failed'] == 0 else 1

    # ---- models (union across scenarios: same physical bins / placards) ------
    write_model('w257_low_rack_2x2', build_low_rack(layout['rack_model']),
                'W2.57 low two-level rack: 2.40 x 1.00 x 1.34 m, decks 0.43/0.88', True)
    placard_models = {}
    bin_models = {}
    for sid, row in rc_sc.items():
        for p in row['placards']:
            placard_models[int(p['marker_id'])] = p
        for b in row['bins']:
            bin_models[b['object_id']] = b
    for mid in sorted(placard_models):
        p = placard_models[mid]
        write_model(p['model'], build_placard(mid, patterns['ids'][str(mid)]),
                    f'W2.57 empty-slot placard; marker_id={mid}; '
                    f'marker_size_m=0.24; plate_margin_m={PLACARD_MARGIN_M}', True)
    sku_design = {s['sku_id']: s for s in catalog['skus']}
    for oid in sorted(bin_models):
        b = bin_models[oid]
        write_model(b['model'], build_bin(b, sku_design[b['sku_id']],
                                          b2d_sku[b['sku_id']],
                                          patterns['ids'][str(b['marker_id'])]),
                    f'W2.57 bin instance {oid}; sku={b["sku_id"]}; '
                    f'marker_id={b["marker_id"]}; marker_size_m={b["marker_size_m"]}', False)
    print(f'models: 1 rack + {len(placard_models)} placards + {len(bin_models)} bins')

    # ---- per-scenario world + entities + manifest ---------------------------
    (W257 / 'world').mkdir(parents=True, exist_ok=True)
    for scen in scenarios:
        sid = scen['scenario_id']
        row = rc_sc[sid]
        world = build_world(row)
        world_name = f'w257_{slug(sid)}.sdf'
        (W257 / 'world' / world_name).write_text(world, encoding='utf-8')
        (W257 / 'config' / f'scene_entities_{slug(sid)}.json').write_text(
            json.dumps({'schema': 'w257.scene_entities.v1', 'scenario_id': sid,
                        'bins': row['bins'], 'placards': row['placards'],
                        'occluders': row['occluders'],
                        'expected_observation': scen['expected_observation'],
                        'expected_anomalies': scen.get('expected_anomalies') or [],
                        'deviations_from_plan': scen.get('deviations_from_plan') or [],
                        'counts': scen['counts']},
                       ensure_ascii=False, indent=2), encoding='utf-8')
        man = {
            'schema': 'w257.scene_manifest.v1',
            'world': f'world/{world_name}',
            'scene_id': sid,
            'models_built': (['w257_low_rack_2x2']
                             + [f'w257_placard_{m}' for m in sorted(placard_models)]
                             + [f'w257_bin_{n}' for n in range(101, 111)]),
            'models_reused': ['artifacts/w2_54_b2_d_assets (visuals only, read-only)'],
            'room': row['room'],
            'racks': [{'rack_id': r['rack_id'], 'pose': r['pose_world_m'],
                       'yaw': r['yaw_rad']} for r in row['racks']],
            'bins': row['bins'], 'placards': row['placards'],
            'occluders': row['occluders'],
        }
        (W257 / 'config' / f'scene_manifest_{slug(sid)}.json').write_text(
            json.dumps(man, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'world {W257 / "world" / world_name}')

    # ---- patrol route in the WORLD frame (fixed map-frame copy reused) ------
    rc = rc_ref
    stations = []
    for o in rc['observation_poses']:
        stations.append({
            'name': o['pose_id'], 'target': o['rack_id'],
            'world': [round(o['pose_m'][0], 4), round(o['pose_m'][1], 4)],
            'yaw': round(o['yaw_rad'], 6),
            'observe_s': 18.0, 'slots': o['slots'],
        })
    route = {
        'schema': 'w257.route.v1',
        'description': 'HOME -> obs_A1 -> obs_A2 -> obs_B1 -> obs_B2 -> HOME '
                       '(W2.57, world frame)',
        'frame': 'world',
        'stations': stations,
        'home': {'name': 'HOME',
                 'world': [round(rc['home']['pose_m'][0], 4),
                           round(rc['home']['pose_m'][1], 4)],
                 'yaw': float(rc['home']['yaw_rad'])},
    }
    (W257 / 'routes').mkdir(parents=True, exist_ok=True)
    (W257 / 'routes' / 'w257_patrol_world.json').write_text(
        json.dumps(route, ensure_ascii=False, indent=2), encoding='utf-8')
    print(f'route {W257 / "routes" / "w257_patrol_world.json"}')
    return 0 if all_out['failed'] == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
