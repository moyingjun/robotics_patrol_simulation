"""Bounded, persistent Gazebo transport and actual-world mutation confirmation.

An RPC reply timeout is an *unknown result*, not proof of an unexecuted request.
We retain the original acknowledgement and independently read the real Scene
service. This is simulator execution evidence, never robot vision evidence.
Only the two existing project-owned cabinet names may be changed here.
"""
import math
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

OWNED_NAMES = ('patrol_cabinet_grid_v1_A', 'patrol_cabinet_grid_v1_B')


def _numbers(text, default):
    return [float(value) for value in text.split()] if text else list(default)


def _quaternion(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r/2), math.sin(r/2), math.cos(p/2), math.sin(p/2), math.cos(y/2), math.sin(y/2)
    return [sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy]


def expected_model(xml):
    """The rendered geometry, pose and material expected from the saved SDF."""
    model = ET.fromstring(xml).find('model')
    pose = _numbers(model.findtext('pose'), [0]*6)
    result = {'name': model.attrib['name'], 'position': pose[:3],
              'orientation': _quaternion(*pose[3:]), 'visuals': {}}
    for visual in model.findall('link/visual'):
        pose = _numbers(visual.findtext('pose'), [0]*6)
        item = {'position': pose[:3], 'orientation': _quaternion(*pose[3:]),
                'ambient': _numbers(visual.findtext('material/ambient'), [0,0,0,1]),
                'diffuse': _numbers(visual.findtext('material/diffuse'), [0,0,0,1])}
        if visual.find('geometry/box') is not None:
            item['box'] = _numbers(visual.findtext('geometry/box/size'), [0]*3)
        elif visual.find('geometry/plane') is not None:
            item['plane'] = _numbers(visual.findtext('geometry/plane/size'), [0]*2)
            item['normal'] = _numbers(visual.findtext('geometry/plane/normal'), [0,0,1])
        texture = visual.findtext('material/pbr/metal/albedo_map')
        if texture:
            item['texture'] = Path(texture).name
        result['visuals'][visual.attrib['name']] = item
    return result


def observed_model(model):
    """Extract actual Scene protobuf properties rather than trusting its name."""
    def vector(value):
        return [value.x, value.y, value.z]
    def quaternion(value):
        return [value.x, value.y, value.z, value.w]
    def color(value):
        return [value.r, value.g, value.b, value.a]
    result = {'name': model.name, 'entity_id': model.id,
              'position': vector(model.pose.position),
              'orientation': quaternion(model.pose.orientation), 'visuals': {}}
    for link in model.link:
        for visual in link.visual:
            item = {'position': vector(visual.pose.position),
                    'orientation': quaternion(visual.pose.orientation),
                    'ambient': color(visual.material.ambient),
                    'diffuse': color(visual.material.diffuse)}
            if visual.geometry.HasField('box'):
                item['box'] = vector(visual.geometry.box.size)
            elif visual.geometry.HasField('plane'):
                size = visual.geometry.plane.size
                item['plane'] = [size.x, size.y]
                item['normal'] = vector(visual.geometry.plane.normal)
            if visual.material.HasField('pbr') and visual.material.pbr.albedo_map:
                item['texture'] = Path(visual.material.pbr.albedo_map).name
            result['visuals'][visual.name] = item
    return result


def differences(expected, observed, path='model'):
    """Tolerate protobuf float precision, but require all visuals and colors."""
    if isinstance(expected, dict):
        if not isinstance(observed, dict):
            return [path+': not an object']
        errors = []
        # Exact visual names catch leftover cargo and missing covers.
        if path.endswith('.visuals') and set(expected) != set(observed):
            errors.append(path+': visual names differ')
        for key, value in expected.items():
            errors += differences(value, observed.get(key), path+'.'+key)
        return errors
    if isinstance(expected, list):
        if not isinstance(observed, list) or len(expected) != len(observed):
            return [path+': vector shape differs']
        # q and -q describe the same rotation.
        if path.endswith('.orientation') and all(math.isclose(a, -b, abs_tol=1e-5) for a,b in zip(expected,observed)):
            return []
        return [path+': values differ'] if any(not math.isclose(a,b,abs_tol=1e-5,rel_tol=1e-6) for a,b in zip(expected,observed)) else []
    return [] if expected == observed else [path+': value differs']


class GazeboSceneRPC:
    """Keep one transport Node/reply endpoint for this application's lifetime."""
    def __init__(self, node=None, request_timeout_ms=2500, readback_attempts=3):
        # Lazy imports let offline unit tests load the scene module without ROS.
        from gz.transport13 import Node
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.scene_pb2 import Scene
        self.node = node if node is not None else Node()
        self.Boolean, self.Empty, self.Entity, self.EntityFactory, self.Scene = Boolean, Empty, Entity, EntityFactory, Scene
        self.timeout = request_timeout_ms
        self.readback_attempts = readback_attempts
        self.lock = threading.Lock()

    def _request(self, service, request, response_type):
        started = time.monotonic()
        try:
            result, response = self.node.request('/world/default/'+service, request,
                type(request), response_type, self.timeout)
            return bool(result), response, {'transport_result': bool(result),
                'elapsed_seconds': round(time.monotonic()-started,4)}
        except Exception as exc:
            return False, None, {'transport_result': False, 'error': type(exc).__name__+': '+str(exc),
                'elapsed_seconds': round(time.monotonic()-started,4)}

    def scene(self):
        with self.lock:
            return self._request('scene/info', self.Empty(), self.Scene)

    def mutate(self, operation, name, xml=None, guard=None):
        if operation not in ('remove','create') or name not in OWNED_NAMES:
            raise ValueError('Only the two project-owned cabinet models may be changed')
        if not callable(guard) or guard() is False:
            raise RuntimeError('Scene update rejected by safety guard')
        expected = expected_model(xml) if operation == 'create' else None
        if expected is not None and expected['name'] != name:
            raise ValueError('Saved SDF name differs from the authorized owned model')
        request = self.EntityFactory() if operation == 'create' else self.Entity()
        if operation == 'create':
            request.sdf, request.allow_renaming = xml, False
        else:
            request.name, request.type = name, self.Entity.MODEL
        with self.lock:
            # Recheck immediately before the only world-changing RPC.
            if guard() is False:
                raise RuntimeError('Scene update rejected by safety guard')
            ok, response, detail = self._request(operation, request, self.Boolean)
            detail.update(acknowledged=bool(ok and response is not None and response.data),
                response_boolean=bool(response.data) if response is not None else None,
                confirmed=False, confirmation_source='Gazebo_scene_info', readbacks=[])
            if expected is not None:
                detail['expected_model'] = expected
            # Readback is always safe and valuable even if a stop arrived after
            # dispatch. No later mutation may continue without the caller guard.
            for attempt in range(self.readback_attempts):
                if attempt:
                    time.sleep(.15)
                read_ok, scene, read = self._request('scene/info', self.Empty(), self.Scene)
                if read_ok:
                    models = [item for item in scene.model if item.name == name]
                    read.update(model_count=len(models), observed_model=observed_model(models[0]) if len(models)==1 else None)
                    if operation == 'remove':
                        read['matches_requested_state'] = len(models)==0
                    else:
                        read['differences'] = differences(expected, read['observed_model']) if len(models)==1 else ['owned model absent or duplicated']
                        read['matches_requested_state'] = not read['differences']
                    if read['matches_requested_state']:
                        detail['confirmed'] = True
                detail['readbacks'].append(read)
                if detail['confirmed']:
                    break
            detail['outcome'] = ('acknowledged_and_world_confirmed' if detail['acknowledged'] else 'world_confirmed_without_positive_ack') if detail['confirmed'] else 'requested_world_state_unconfirmed'
            return detail


_instance = None
_instance_lock = threading.Lock()


def persistent_rpc():
    global _instance
    with _instance_lock:
        if _instance is None:
            _instance = GazeboSceneRPC()
        return _instance
