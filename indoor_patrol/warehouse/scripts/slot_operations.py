"""Small persistent idempotency journal for the existing three box operations.

No business/vision rules, background worker, database or robot commands.
The existing cross-process editor lock covers each read/check/write/confirm.
"""
from contextlib import nullcontext
from copy import deepcopy
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
from uuid import UUID, uuid4

from slot_scene import (PREFIX,FIXTURE,SceneUnavailable,SceneResultUnknown,box_xml,APPEARANCE_COLORS,
                        edit_lock,expected_model,differences,fixture_xml,owned_scene)


def canonical_operation_id(value=None):
    return str(UUID(value)) if value else str(uuid4())


class SceneRequestError(RuntimeError):
    def __init__(self,message,operation_state='RESULT_UNKNOWN',detail=None,http_status=503):
        super().__init__(message);self.operation_state=operation_state;self.detail=detail or {};self.http_status=http_status


class SlotOperations:
    def __init__(self,editor,root):
        self.editor=editor;self.directory=Path(root)/'logs/slot_requests'
        self.config_hash=hashlib.sha256(json.dumps({'scene':editor.config,'appearance_materials':APPEARANCE_COLORS},sort_keys=True).encode()).hexdigest()

    def pending(self):
        result=[]
        for path in sorted(self.directory.glob('*.json')):
            try:
                record=json.loads(path.read_text(encoding='utf-8'))
                if record.get('write_may_have_been_sent') and not record.get('outcome_confirmed'):
                    result.append({'operation_id':record['operation_id'],'request':record['request'],
                                   'operation_state':record['operation_state']})
            except (ValueError,OSError,KeyError):
                result.append({'operation_id':path.stem,'operation_state':'RESULT_UNKNOWN','journal_error':True})
        return result

    def _save(self,path,record,state,**fields):
        record.update(fields);record['operation_state']=state
        record['history'].append({'at':datetime.now().astimezone().isoformat(),'state':state})
        temporary=path.with_suffix('.tmp')
        with temporary.open('w',encoding='utf-8') as output:
            output.write(json.dumps(record,ensure_ascii=False,indent=2)+'\n');output.flush();os.fsync(output.fileno())
        temporary.replace(path)

    def _desired(self,request,scene):
        if FIXTURE not in scene or differences(expected_model(fixture_xml(self.editor.config)),scene[FIXTURE]):
            raise ValueError('Fixed LOC fixture missing or changed; cannot reconcile a write')
        self.editor.state(scene)  # validates actual geometry, identities, occupancy.
        if request['operation']=='remove':return PREFIX+request['box'] not in scene
        variants=([request.get('appearance',self.editor.config['catalog'][request['box']]['color'])]
                  if request['operation']=='add' else APPEARANCE_COLORS)
        return any(not differences(expected_model(box_xml(request['box'],request['slot'],self.editor.config,
                   appearance=key)),scene.get(PREFIX+request['box'])) for key in variants)

    def execute(self,operation,box,target=None,operation_id=None,appearance=None):
        identity=canonical_operation_id(operation_id)
        if operation not in ('add','move','remove') or box not in self.editor.config['catalog']:
            raise ValueError('Unknown box operation')
        if operation!='remove' and target not in self.editor.positions:raise ValueError('Unknown target slot')
        if appearance is not None and (operation!='add' or appearance not in APPEARANCE_COLORS):
            raise ValueError('Appearance is supported only for add: blue/yellow')
        request={'operation':operation,'box':box,'slot':target if operation!='remove' else None}
        if appearance is not None:request['appearance']=appearance
        self.directory.mkdir(parents=True,exist_ok=True);path=self.directory/(identity+'.json')
        rpc=self.editor.transport
        scope=rpc.operation_scope(identity) if hasattr(rpc,'operation_scope') else nullcontext()
        with edit_lock(),scope:
            existing=path.exists()
            if existing:
                try:record=json.loads(path.read_text(encoding='utf-8'))
                except (ValueError,OSError) as exc:
                    raise SceneRequestError('Operation journal unreadable; no write sent',detail={'operation_id':identity}) from exc
                if record['request']!=request or record.get('config_sha256')!=self.config_hash:
                    raise SceneRequestError('Operation ID reused with a different request/configuration',
                                            'OPERATION_FAILED',{'operation_id':identity,'dispatch':'NOT_SENT'},409)
            else:
                record={'operation_id':identity,'request':request,'config_sha256':self.config_hash,
                    'created_at':datetime.now().astimezone().isoformat(),'history':[],
                    'write_may_have_been_sent':False,'attempts':0}
                self._save(path,record,'REQUEST_ACCEPTED')
            try:scene=rpc.scene()
            except SceneUnavailable as exc:
                state='RESULT_UNKNOWN' if record['write_may_have_been_sent'] else 'OPERATION_FAILED'
                self._save(path,record,state,error=str(exc),read_error=exc.detail)
                raise SceneRequestError(str(exc),state,{'operation_id':identity,'dispatch':'POSSIBLE' if record['write_may_have_been_sent'] else 'NOT_SENT'}) from exc
            if existing:
                try:desired=self._desired(request,scene)
                except ValueError as exc:
                    raise SceneRequestError('Actual scene invalid; no reconciliation/write allowed',detail={'operation_id':identity,'error':str(exc)}) from exc
                if desired:
                    proof={'confirmed':True,'operation_state':'OPERATION_CONFIRMED','operation_id':identity,
                        'replayed':True,'confirmation_source':'fresh_scene_reconciliation',
                        'write_dispatched_this_request':False,'confirmed_scene':owned_scene(scene)}
                    if record['operation_state']!='OPERATION_CONFIRMED':
                        self._save(path,record,'OPERATION_CONFIRMED',result=proof,error=None,outcome_confirmed=True)
                    return proof
                if record.get('outcome_confirmed'):
                    raise SceneRequestError('Operation previously confirmed, but scene has since changed; not re-executed',
                        detail={'operation_id':identity,'historically_confirmed':True,'dispatch':'NOT_SENT'})
                if record['write_may_have_been_sent']:
                    # An unchanged read is not proof that a queued write can
                    # never execute. Do NOT resend an ambiguous mutation.
                    self._save(path,record,'RESULT_UNKNOWN',error='Current postcondition differs; prior write may have been sent')
                    raise SceneRequestError('Previous write is unresolved or state changed; no duplicate write sent',detail={'operation_id':identity})
                if record['attempts']>=2:
                    raise SceneRequestError('Bounded attempts exhausted; inspect before a new request','OPERATION_FAILED',{'operation_id':identity})
            for other in self.pending():
                if other['operation_id']==identity:continue
                if other.get('journal_error'):
                    raise SceneRequestError('Another operation journal is unreadable; new writes blocked',detail={'blocking_operation_id':other['operation_id']})
                other_path=self.directory/(other['operation_id']+'.json')
                earlier=json.loads(other_path.read_text(encoding='utf-8'))
                try:done=earlier.get('config_sha256')==self.config_hash and self._desired(earlier['request'],scene)
                except ValueError:done=False
                if not done:
                    raise SceneRequestError('Resolve prior uncertain operation before a different write',detail={'blocking_operation_id':other['operation_id'],'dispatch':'NOT_SENT'})
                proof={'confirmed':True,'operation_state':'OPERATION_CONFIRMED','operation_id':other['operation_id'],
                       'confirmation_source':'fresh_scene_reconciliation','confirmed_scene':owned_scene(scene)}
                self._save(other_path,earlier,'OPERATION_CONFIRMED',result=proof,outcome_confirmed=True,error=None)
            record['attempts']+=1
            self._save(path,record,'OPERATION_PENDING',write_may_have_been_sent=True,before_scene=owned_scene(scene))
            try:
                kwargs={'appearance':appearance} if appearance is not None else {}
                result=self.editor._apply(operation,box,target,scene=scene,**kwargs)
            except SceneUnavailable as exc:
                # Transport only propagates read-unavailable BEFORE dispatch;
                # post-dispatch uncertainty is always SceneResultUnknown.
                self._save(path,record,'OPERATION_FAILED',write_may_have_been_sent=False,error=str(exc),read_error=exc.detail)
                raise SceneRequestError(str(exc),'OPERATION_FAILED',{'operation_id':identity,'dispatch':'NOT_SENT'}) from exc
            except ValueError as exc:
                self._save(path,record,'OPERATION_FAILED',write_may_have_been_sent=False,error=str(exc))
                raise SceneRequestError(str(exc),'OPERATION_FAILED',{'operation_id':identity,'dispatch':'NOT_SENT'},409) from exc
            except Exception as exc:
                detail=deepcopy(getattr(exc,'detail',{}))
                self._save(path,record,'RESULT_UNKNOWN',error=str(exc),transport_detail=detail)
                raise SceneRequestError('Mutation outcome unknown; inspect the same operation ID before retry',detail={'operation_id':identity,'transport':detail}) from exc
            if not result.get('confirmed') or not result.get('confirmed_scene'):
                self._save(path,record,'RESULT_UNKNOWN',error='Mutation returned without actual confirmed Scene')
                raise SceneRequestError('No actual confirmed Scene proof',detail={'operation_id':identity})
            result.update(operation_state='OPERATION_CONFIRMED',operation_id=identity,
                replayed=False,write_dispatched_this_request=True,before_scene=owned_scene(scene))
            try:self._save(path,record,'OPERATION_CONFIRMED',result=result,error=None,outcome_confirmed=True)
            except OSError as exc:
                raise SceneRequestError('Entity confirmed, but confirmation journal could not be saved',
                    'OPERATION_CONFIRMED',{'operation_id':identity,'result':result,'journal_error':str(exc)},507) from exc
            return result
