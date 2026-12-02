#!/usr/bin/env python3
"""Apply bounded cabinet fixtures to Gazebo; never supplies observations to vision.

All created models use a reserved project prefix. Existing world, robot, map,
and old inspection labels are kept. Removing our overlay restores the old demo.
"""
import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time
import urllib.request
import xml.etree.ElementTree as ET
from zoneinfo import ZoneInfo

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
PREFIX = 'patrol_cabinet_grid_v1_'
SIZE = (1200, 600)
WIDTH, HEIGHT = .65, .325
PALETTE = {'red': (229,34,34), 'yellow': (246,205,27),
           'blue': (21,79,229), 'green': (22,173,72)}
# This is scene fixture truth, deliberately independent from cabinet_plan.json.
BASELINE = {
    'A': ['red','yellow','red','yellow','red','empty','yellow','empty'],
    'B': ['blue','green','blue','green','green','blue','empty','empty'],
}
POSES = {'A': [-4.57,1.0,.58], 'B': [-.95,1.0,.58]}
CELL_IDS = [f'r{r}c{c}' for r in (1,2) for c in (1,2,3,4)]


def now():
    return datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='milliseconds')


def add(parent, tag, text=None, **attrs):
    item = ET.SubElement(parent, tag, attrs)
    if text is not None:
        item.text = str(text)
    return item


def geometry():
    rectangles, samples = {}, {}
    for index, cell in enumerate(CELL_IDS):
        x, y = 440+(index%4)*175, 75+(index//4)*235
        rectangles[cell] = [x+12,y+12,x+163,y+223]
        samples[cell] = [x+40,y+50,x+135,y+185]
    return rectangles, samples


def prepare():
    folder = ROOT/'assets/cabinet_grids/materials/textures'
    folder.mkdir(parents=True, exist_ok=True)
    rectangles, samples = geometry()
    qr_rect = None
    for cabinet in ('A','B'):
        image = Image.new('RGB', SIZE, '#f5f5f5')
        draw = ImageDraw.Draw(image)
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',32)
        draw.text((30,28), 'CAB:'+cabinet+'  /  SLOT CHECK', fill='#162d39', font=font)
        code = cv2.QRCodeEncoder_create().encode('CAB:'+cabinet)
        code = cv2.copyMakeBorder(code,4,4,4,4,cv2.BORDER_CONSTANT,value=255)
        code = cv2.resize(code,(360,360),interpolation=cv2.INTER_NEAREST)
        image.paste(Image.fromarray(code),(30,120))
        # Detect actual inner code corners, not the encoder's quiet zone.
        value, corners, _ = cv2.QRCodeDetector().detectAndDecode(np.asarray(image))
        if value != 'CAB:'+cabinet:
            raise RuntimeError('Generated cabinet QR is not independently decodable')
        points = corners.reshape(4,2)
        current = [float(points[0,0]),float(points[0,1]),
                   float(points[1,0]-points[0,0]),float(points[3,1]-points[0,1])]
        if qr_rect is not None and current != qr_rect:
            raise RuntimeError('QR geometry differs between cabinets')
        qr_rect = current
        for cell, (x0,y0,x1,y1) in rectangles.items():
            draw.rectangle((x0-3,y0-3,x1+3,y1+3), fill='#253a46')
            # Positive empty evidence is a known checker surface, not failure
            # to find a colored object. White/gray covers erase this texture.
            for y in range(y0,y1):
                for x in range(x0,x1):
                    v = 155 if ((x//20)+(y//20))%2 else 255
                    image.putpixel((x,y),(v,v,v))
        image.save(folder/f'{cabinet}.png')
        digest = hashlib.sha256((folder/f'{cabinet}.png').read_bytes()).hexdigest()[:12]
        image.save(folder/f'{cabinet}_{digest}.png')
    calibration = {'schema_version':1,'image_size':list(SIZE),'qr_rect':qr_rect,
        'cells':samples,'minimum_color_ratio':.65,'minimum_cell_area_px':100,
        'empty_pattern':{'tile_px':20,'minimum_correlation':.65,'minimum_std':12,'maximum_shift_px':8},
        'description':'Image geometry and known empty-surface texture only; no actual or planned slot contents.'}
    path = ROOT/'config/cabinet_calibration.json'
    if path.exists() and json.loads(path.read_text()) != calibration:
        backup = ROOT/'backups'/('cabinet_calibration_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.json')
        backup.parent.mkdir(exist_ok=True)
        backup.write_bytes(path.read_bytes())
    path.write_text(json.dumps(calibration,indent=2)+'\n')
    return calibration


def model_xml(cabinet, scenario):
    rectangles, _ = geometry()
    truth = dict(zip(CELL_IDS,BASELINE[cabinet]))
    if cabinet == 'A':
        if scenario == 'mismatch': truth['r1c1'] = 'green'
        if scenario == 'missing': truth['r1c1'] = 'empty'
    root = ET.Element('sdf',version='1.6')
    model = add(root,'model',name=PREFIX+cabinet)
    add(model,'static','true')
    add(model,'pose',' '.join(map(str,[*POSES[cabinet],math.pi/2,0,-math.pi/2])))
    link = add(model,'link',name='link')
    visual = add(link,'visual',name='calibrated_board')
    plane = add(add(visual,'geometry'),'plane')
    add(plane,'normal','0 0 1'); add(plane,'size',f'{WIDTH} {HEIGHT}')
    mat = add(visual,'material')
    add(mat,'ambient','1 1 1 1'); add(mat,'diffuse','1 1 1 1')
    metal = add(add(mat,'pbr'),'metal')
    digest = hashlib.sha256((ROOT/f'assets/cabinet_grids/materials/textures/{cabinet}.png').read_bytes()).hexdigest()[:12]
    add(metal,'albedo_map',f'model://cabinet_grids/materials/textures/{cabinet}_{digest}.png')
    add(metal,'roughness','1'); add(metal,'metalness','0')
    def block(cell, color, suffix='', z=.008):
        x0,y0,x1,y1 = rectangles[cell]
        x = ((x0+x1)/2/SIZE[0]-.5)*WIDTH
        y = (.5-(y0+y1)/2/SIZE[1])*HEIGHT
        item = add(link,'visual',name='cargo_'+cell+suffix)
        add(item,'pose',f'{x} {y} {z} 0 0 0')
        box = add(add(item,'geometry'),'box')
        add(box,'size',f'{(x1-x0)/SIZE[0]*WIDTH} {(y1-y0)/SIZE[1]*HEIGHT} .012')
        material = add(item,'material')
        rgba = ' '.join(map(str,[*(v/255 for v in color),1]))
        add(material,'ambient',rgba); add(material,'diffuse',rgba)
    for cell,color in truth.items():
        if color != 'empty': block(cell,PALETTE[color])
    cover = None
    if cabinet == 'A' and scenario in ('occluded','white_occluded'):
        cover = 'r1c1'
        block(cover,(45,45,45) if scenario=='occluded' else (245,245,245),'_cover',.030)
    return ET.tostring(root,encoding='unicode'), {'cells':truth,'occluded_cell':cover}


def service(operation, request, request_type):
    response = subprocess.run(['gz','service','-s','/world/default/'+operation,
        '--reqtype',request_type,'--reptype','gz.msgs.Boolean','--timeout','4000','--req',request],
        capture_output=True,text=True,timeout=7)
    ok = response.returncode == 0 and 'data: true' in response.stdout
    return ok, response.stdout[-300:]+response.stderr[-300:]


def check_idle():
    try:
        with urllib.request.urlopen('http://127.0.0.1:8765/api/cycle/state',timeout=2) as response:
            cycle = json.load(response)
        if cycle.get('busy') or cycle.get('reserved'):
            raise RuntimeError('Business cycle owns the scene; fixture update refused')
    except urllib.error.HTTPError as exc:
        if exc.code != 404: raise
    except OSError:
        pass
    try:
        with urllib.request.urlopen('http://127.0.0.1:8765/api/state',timeout=2) as response:
            state = json.load(response)
    except OSError:
        return
    robot = state['robot']
    if robot['active_actions'] or any(abs(v)>.025 for v in robot['velocity']):
        raise RuntimeError('Robot moving or navigation active; fixture update refused')
    if state['mission']['state'] in ('starting','navigating','observing','retrying','review_required','canceling'):
        raise RuntimeError('Patrol in progress; fixture update refused')
    try:
        with urllib.request.urlopen('http://127.0.0.1:8765/api/cabinet/state',timeout=2) as response:
            if json.load(response).get('busy'):
                raise RuntimeError('Cabinet observation in progress; fixture update refused')
    except urllib.error.HTTPError as exc:
        if exc.code != 404: raise


def apply(scenario):
    check_idle()
    prepare()
    generated = ROOT/'generated/cabinets'
    generated.mkdir(parents=True,exist_ok=True)
    state = {'timestamp':now(),'scenario':scenario,'source':'simulator_fixture_truth_only',
             'model_prefix':PREFIX,'cabinets':{},'operations':[],'map_geometry_changed':False,
             'bounds_bottom_z':.58-HEIGHT/2,'collision_geometry_added':False}
    for cabinet in ('A','B'):
        name = PREFIX+cabinet
        removed, text = service('remove','name: '+json.dumps(name)+' type: MODEL','gz.msgs.Entity')
        state['operations'].append({'operation':'remove_owned_overlay','name':name,'removed':removed,'response':text})
        if scenario == 'restore': continue
        xml, truth = model_xml(cabinet,scenario)
        sdf_path = generated/f'{scenario}_{cabinet}.sdf'
        sdf_path.write_text(xml+'\n')
        ok, text = service('create','sdf: '+json.dumps(xml)+' allow_renaming: false','gz.msgs.EntityFactory')
        state['operations'].append({'operation':'create','name':name,'success':ok,'response':text})
        if not ok:
            state['completed'] = False
            state['error'] = 'Gazebo create acknowledgement failed; partial scene must be inspected.'
            with (ROOT/'logs/cabinet_scene_events.jsonl').open('a') as output:
                output.write(json.dumps(state,ensure_ascii=False)+'\n')
            raise RuntimeError('Cabinet overlay create failed: '+text)
        state['cabinets'][cabinet] = {**truth,'pose':POSES[cabinet],'sdf_sha256':hashlib.sha256(xml.encode()).hexdigest()}
    time.sleep(1.2)
    state['completed'] = True
    path = ROOT/'logs/cabinet_scene_state.json'
    path.write_text(json.dumps(state,ensure_ascii=False,indent=2)+'\n')
    with (ROOT/'logs/cabinet_scene_events.jsonl').open('a') as output:
        output.write(json.dumps(state,ensure_ascii=False)+'\n')
    print(json.dumps({'scenario':scenario,'created':list(state['cabinets']),'evidence':str(path)},ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario',choices=('prepare','normal','mismatch','missing','occluded','white_occluded','restore'))
    args = parser.parse_args()
    if args.scenario == 'prepare':
        print(json.dumps(prepare(),indent=2))
    else:
        apply(args.scenario)
