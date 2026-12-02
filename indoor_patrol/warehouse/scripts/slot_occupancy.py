"""Conservative configured A-rack occupancy from LOC-normalized camera pixels.

This is a fixed-fixture appearance profile, not general object recognition.
No MAT identity, SKU, simulator state or scene-edit dictionary is an input.
"""
from copy import deepcopy
from collections import Counter
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from slot_identity import _geometry, evaluate_identity

_PROFILE_BYTES = (Path(__file__).resolve().parents[1]/'config/slot_appearance_profiles.json').read_bytes()
_CONFIG = json.loads(_PROFILE_BYTES)
PROFILE = _CONFIG['profile']
APPEARANCES = _CONFIG['appearances']
PROFILE_SHA256 = hashlib.sha256(_PROFILE_BYTES).hexdigest()
GEOMETRY_PROFILE = 'LOC_inner_right_wall_v2'
if set(APPEARANCES) != {'blue','yellow'}:
    raise ValueError('Only the reviewed blue/yellow appearance profiles are supported')
for _name, _p in APPEARANCES.items():
    if (len(_p['hue'])!=2 or not 0<=_p['hue'][0]<=_p['hue'][1]<=179
            or not 70<=_p['saturation_min']<=255 or not 25<=_p['value_min']<=255):
        raise ValueError('Invalid appearance HSV limits: '+_name)
BANDS = {'left':(-1.02,-.78,-2.40,-1.18),
         # Keep the right band inside the bin wall. The old outer band partly
         # sampled the shelf at a valid Nav2 stopping pose (real W2.30 RGB).
         'right':(.82,1.02,-2.40,-1.18),
         'top':(-.9,1.15,-2.57,-2.43),
         'bottom':(-.9,1.15,-1.08,-.97),
         'rail':(-.95,1.1,-1.34,-1.15)}


def classify_occupancy(frame, decoded):
    """Return independent PRESENT/EMPTY/UNKNOWN, only for uniquely read LOCs."""
    result = {'profile':PROFILE,'profile_sha256':PROFILE_SHA256,'geometry_profile':GEOMETRY_PROFILE,'source':'camera_pixels','results':{},
              'scope':'960x540 inspection_a; configured blue/yellow bins and fixed shelf only',
              'truth_used':False,'color_determines_SKU':False}
    if frame is None or frame.shape != (540,960,3):return result
    locs = [x for x in decoded if x.get('text','').startswith('LOC:')]
    counts = Counter(x['text'] for x in locs)
    geometries = [_geometry(x,[960,540]) for x in locs]
    for item,g in zip(locs,geometries):
        code = item['text'];e = {'state':'UNKNOWN','profile':PROFILE,'source':'camera_pixels',
                                 'profile_sha256':PROFILE_SHA256,'geometry_profile':GEOMETRY_PROFILE,'matched_appearance':None,
                                 'location_code':code,'empty_positive_evidence':False,'reason':'LOC或图像证据不足'}
        result['results'][code] = e
        if counts[code]!=1 or g is None or g['edge_px']<60:continue
        if any(other is not g and other and abs(other['center'][0]-g['center'][0])<
               .8*(other['edge_px']+g['edge_px']) for other in geometries):continue
        H = cv2.getPerspectiveTransform(np.array([[-.5,-.5],[.5,-.5],[.5,.5],[-.5,.5]],np.float32),
                                       np.array(item['corners'],np.float32))
        def sample(bounds):
            u0,u1,v0,v1=bounds
            uv=np.stack(np.meshgrid(np.linspace(u0,u1,80),np.linspace(v0,v1,40)),axis=-1).astype(np.float32)
            xy=cv2.perspectiveTransform(uv.reshape(-1,1,2),H).reshape(40,80,2)
            if np.any(xy[:,:,0]<0) or np.any(xy[:,:,0]>=960) or np.any(xy[:,:,1]<0) or np.any(xy[:,:,1]>=540):return None
            return cv2.remap(frame,xy[:,:,0],xy[:,:,1],cv2.INTER_LINEAR)
        anchor=sample((-.5,.5,-.5,.5))
        if anchor is None:continue
        sharp=float(cv2.Laplacian(cv2.cvtColor(anchor,cv2.COLOR_BGR2GRAY),cv2.CV_64F).var())
        e['LOC_laplacian_variance']=sharp
        if sharp<100:e['reason']='位置标签局部清晰度不足';continue
        features={};complete=True
        for name,bounds in BANDS.items():
            crop=sample(bounds)
            if crop is None:complete=False;break
            hsv=cv2.cvtColor(crop,cv2.COLOR_BGR2HSV);h,s,v=cv2.split(hsv)
            fractions={key:float(((h>=p['hue'][0])&(h<=p['hue'][1])&
                       (s>=p['saturation_min'])&(v>=p['value_min'])).mean()) for key,p in APPEARANCES.items()}
            gray=s<45
            features[name]={'bounds_LOC_units':list(bounds),'blue_fraction':fractions['blue'],
                            'appearance_fractions':fractions,
                            'chromatic_fraction':float(((s>=70)&(v>=25)).mean()),
                            'dark_gray_fraction':float((gray&(v>=35)&(v<=125)).mean()),
                            'light_gray_fraction':float((gray&(v>=125)&(v<=230)).mean()),
                            'median_value':float(np.median(v))}
        e['features']=features
        if not complete:e['reason']='箱体/托盘几何取样区超出相机视野';continue
        bands=('left','right','top','bottom')
        present_profiles=[key for key in APPEARANCES if
                          sum(features[k]['appearance_fractions'][key]>=.70 for k in bands)>=3]
        # The REAL empty shelf has yellow rack beams in its background. A color
        # anywhere in the ROI is not a bin. Require a box-like structure before
        # treating unknown chromatic edges as a veto; retain the old blue veto
        # and both independent positive shelf cues without lowering thresholds.
        chromatic=[features[k]['chromatic_fraction'] for k in bands]
        unknown_box_structure=(sum(x>=.70 for x in chromatic)>=3 or
                               (chromatic[0]>=.70 and chromatic[1]>=.70))
        empty=(not present_profiles and not unknown_box_structure
               and max(features[k]['blue_fraction'] for k in bands)<.05 and features['rail']['dark_gray_fraction']>=.85
               and features['bottom']['light_gray_fraction']>=.85
               and features['bottom']['median_value']-features['rail']['median_value']>=50)
        e['empty_positive_evidence']=bool(empty)
        if len(present_profiles)==1:e.update(state='PRESENT',matched_appearance=present_profiles[0],
            reason='至少三条分离边框符合已配置的'+APPEARANCES[present_profiles[0]]['label']+'箱结构；不依赖MAT是否可读')
        elif empty:e.update(state='EMPTY',reason='LOC归属有效，无完整箱体边框结构且灰托盘/暗横梁均明确可见')
        else:e['reason']='既无充分箱体结构，也无充分空托盘/横梁证据；不从缺码推断空位'
    return result


def evaluate_inventory(frame, decoded, ledger, resolution=(960,540)):
    """Compose existing identity rules with independent occupancy evidence."""
    identity=evaluate_identity(decoded,ledger,resolution)
    occupancy=classify_occupancy(frame,decoded)
    for row in identity['results']:
        row['identity_status']=row['status']
        evidence=deepcopy(occupancy['results'].get(row['location_code'],
            {'state':'UNKNOWN','profile':PROFILE,'source':'camera_pixels','empty_positive_evidence':False,'reason':'LOC未唯一识别'}))
        row['occupancy']=evidence['state'];row['occupancy_evidence']=evidence
        if row.get('observed_location')!=row['location_code']:
            row.update(occupancy='UNKNOWN',status='UNKNOWN');continue
        if evidence['state']=='EMPTY':
            if row.get('actual_material') or any(x.get('accepted') for x in row['geometry']['candidates']):
                row.update(occupancy='UNKNOWN',status='UNKNOWN',reason='空位外观与MAT身份候选冲突，保留UNKNOWN')
            else:row.update(status='MISSING',reason=evidence['reason'],actual_material=None,actual_sku=None)
        elif evidence['state']=='UNKNOWN':
            row.update(status='UNKNOWN',reason=evidence['reason'])
        elif row['status']=='UNKNOWN':
            row['reason']='箱体PRESENT，但物料身份或归属不确定；不判缺货。'+row['reason']
    identity.update(occupancy_profile=PROFILE,occupancy_observation=occupancy,
                    empty_detection=PROFILE,quantity=None)
    return identity
