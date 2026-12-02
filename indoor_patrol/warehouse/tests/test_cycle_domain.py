"""Pure rule tests; these are not real Gazebo/camera acceptance claims."""
from copy import deepcopy
from collections import Counter
import json
import random
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from cycle_domain import CELLS, propose_work_orders, build_repair_tasks, reconcile_work_orders


def plan():
    return {'schema_version':1,'_plan_sha256':'approved-plan-hash','cabinets':{
        'A':{'qr':'CAB:A','cells':dict(zip(CELLS,['red','yellow','red','yellow','red','empty','yellow','empty']))},
        'B':{'qr':'CAB:B','cells':dict(zip(CELLS,['blue','green','blue','green','green','blue','empty','empty']))}}}


def records(changes=None,stamp=100,round_id='initial'):
    p=plan(); output=[]
    for cabinet in ('A','B'):
        cells={key:{'expected':value,'observed':(changes or {}).get((cabinet,key),value)}
               for key,value in p['cabinets'][cabinet]['cells'].items()}
        output.append({'cabinet_id':cabinet,'source':'real_robot_camera','sensor_stamp':stamp,
            'round_id':round_id,'raw_image':'step_'+cabinet+'/raw.png','timestamp':f'2026-10-30T00:{stamp:03}:00+08:00',
            'plan_sha256':'approved-plan-hash','model':{'proposed_choice':'continue'},
            'vision':{'decoded_qr':'CAB:'+cabinet,'status':'normal','label_count':1,
                      'complete':all(c['observed']!='unknown' for c in cells.values()),'cells':cells}})
    return output


class CycleDomainTests(unittest.TestCase):
    def test_normal_has_no_anomaly_or_task(self):
        data=records(); self.assertEqual(propose_work_orders(data,plan(),'C1'),[])
        self.assertEqual(build_repair_tasks([],data,plan()),[])

    def test_unknown_is_not_shortage_or_automatic_source(self):
        data=records({('A','r1c1'):'unknown'})
        orders=propose_work_orders(data,plan(),'C1')
        self.assertEqual([x['type'] for x in orders],['unknown'])
        tasks=build_repair_tasks(orders,data,plan())
        self.assertEqual([x['type'] for x in tasks],['manual_review'])
        self.assertNotIn('source',tasks[0]); self.assertNotIn('target',tasks[0])

    def test_confirmed_empty_shortage_generates_restock(self):
        data=records({('A','r1c1'):'empty'})
        orders=propose_work_orders(data,plan(),'C1')
        tasks=build_repair_tasks(orders,data,plan())
        self.assertEqual(orders[0]['type'],'missing')
        self.assertEqual(tasks[0]['type'],'restock')
        self.assertEqual(tasks[0]['target'],{'cabinet_id':'A','cell':'r1c1'})
        self.assertEqual(tasks[0]['color'],'red')

    def test_cross_cabinet_swap_relocates_without_extra_restock(self):
        data=records({('A','r1c1'):'green',('B','r1c2'):'red'})
        orders=propose_work_orders(data,plan(),'C1')
        tasks=build_repair_tasks(orders,data,plan())
        self.assertEqual([x['type'] for x in tasks],['relocate','relocate'])
        self.assertEqual({x['color'] for x in tasks},{'red','green'})
        self.assertEqual(len({x['batch_id'] for x in tasks}),1)
        self.assertEqual({tuple(x['source'].values()) for x in tasks},
                         {tuple(x['target'].values()) for x in tasks})
        self.assertTrue(all(len(x['preconditions'])==2 for x in tasks))

    def test_misplaced_goods_fill_known_empty_before_restock(self):
        data=records({('A','r2c2'):'green',('B','r1c2'):'empty'})
        tasks=build_repair_tasks(propose_work_orders(data,plan(),'C1'),data,plan())
        self.assertEqual([x['type'] for x in tasks],['relocate'])
        self.assertEqual(tasks[0]['target'],{'cabinet_id':'B','cell':'r1c2'})

    def test_extra_unmatched_goods_go_to_quarantine(self):
        data=records({('A','r2c2'):'green'})
        tasks=build_repair_tasks(propose_work_orders(data,plan(),'C1'),data,plan())
        self.assertEqual([x['type'] for x in tasks],['quarantine'])

    def test_confirmed_empty_does_not_trigger_restock_with_other_unknown_inventory(self):
        data=records({('A','r1c1'):'empty',('B','r1c1'):'unknown'})
        tasks=build_repair_tasks(propose_work_orders(data,plan(),'C1'),data,plan())
        self.assertNotIn('restock',[x['type'] for x in tasks])
        self.assertTrue(any(x.get('target')=={'cabinet_id':'A','cell':'r1c1'}
                            and x['type']=='manual_review' for x in tasks))

    def test_occupied_wrong_slot_can_be_quarantined_then_restocked(self):
        data=records({('A','r1c1'):'green'})
        tasks=build_repair_tasks(propose_work_orders(data,plan(),'C1'),data,plan())
        self.assertEqual([x['type'] for x in tasks],['quarantine','restock'])
        self.assertEqual(tasks[0]['source'],tasks[1]['target'])
        self.assertEqual(tasks[0]['batch_id'],tasks[1]['batch_id'])

    def test_no_truth_or_missing_camera_record_is_accepted(self):
        with self.assertRaises(ValueError):propose_work_orders([],plan(),'C1')
        data=records();data[0]['source']='simulator_fixture_truth_only'
        with self.assertRaises(ValueError):propose_work_orders(data,plan(),'C1')

    def test_wrong_identity_never_creates_inventory_repair(self):
        data=records({('A','r1c1'):'empty'});data[0]['vision']['decoded_qr']='CAB:B'
        orders=propose_work_orders(data,plan(),'C1')
        self.assertEqual([x['type'] for x in orders],['identity_mismatch'])
        self.assertEqual(build_repair_tasks(orders,data,plan())[0]['type'],'manual_review')

    def test_unobserved_cabinet_does_not_become_eight_shortages(self):
        data=records()[:1]; orders=propose_work_orders(data,plan(),'C1')
        self.assertEqual(len(orders),1);self.assertEqual(orders[0]['type'],'unobserved')
        self.assertIsNone(orders[0]['source_evidence'])

    def test_inconsistent_plan_is_not_repaired(self):
        data=records({('A','r1c1'):'empty'});data[0]['plan_sha256']='other'
        with self.assertRaises(ValueError):propose_work_orders(data,plan(),'C1')

    def test_saved_observation_expected_is_checked_against_plan(self):
        data=records();data[0]['vision']['cells']['r1c1']['expected']='blue'
        orders=propose_work_orders(data,plan(),'C1')
        self.assertEqual([x['type'] for x in orders],['plan_mismatch'])
        self.assertEqual(build_repair_tasks(orders,data,plan())[0]['type'],'manual_review')

    def test_action_success_and_model_continue_do_not_close_anomaly(self):
        data=records({('A','r1c1'):'empty'});orders=propose_work_orders(data,plan(),'C1')
        actions=[{'task_id':'done','work_order_ids':[orders[0]['id']],'success':True}]
        unchanged=reconcile_work_orders(orders,records({('A','r1c1'):'empty'},101,'recheck'),plan(),actions)
        self.assertNotEqual(unchanged[0]['status'],'closed')
        self.assertEqual(orders[0]['status'],'open')

    def test_new_complete_matching_camera_evidence_closes(self):
        orders=propose_work_orders(records({('A','r1c1'):'empty'}),plan(),'C1')
        actions=[{'task_id':'done','work_order_ids':[orders[0]['id']],'status':'succeeded'}]
        changed=reconcile_work_orders(orders,records(stamp=101,round_id='recheck'),plan(),actions)
        self.assertEqual(changed[0]['status'],'closed')
        self.assertEqual(changed[0]['closure_evidence']['round_id'],'recheck')
        self.assertEqual(changed[0]['related_action_ids'],['done'])

    def test_manual_occlusion_clear_can_close_without_auto_task(self):
        orders=propose_work_orders(records({('A','r1c1'):'unknown'}),plan(),'C1')
        changed=reconcile_work_orders(orders,records(stamp=101,round_id='manual-recheck'),plan(),[])
        self.assertEqual(changed[0]['status'],'closed')
        self.assertEqual(changed[0]['related_action_ids'],[])

    def test_old_frame_same_image_and_new_plan_are_rejected(self):
        orders=propose_work_orders(records({('A','r1c1'):'empty'}),plan(),'C1')
        for kind in ('old_stamp','same_image','new_plan','wrong_qr','other_unknown'):
            with self.subTest(kind=kind):
                data=records(stamp=101,round_id='recheck')
                if kind=='old_stamp':data[0]['sensor_stamp']=99
                if kind=='same_image':data[0]['round_id']='initial'
                if kind=='new_plan':data[0]['plan_sha256']='different'
                if kind=='wrong_qr':data[0]['vision']['decoded_qr']='CAB:B'
                if kind=='other_unknown':data[0]['vision']['cells']['r2c4']['observed']='unknown'
                changed=reconcile_work_orders(orders,data,plan(),[])
                self.assertNotEqual(changed[0]['status'],'closed')

    def test_task_generation_is_deterministic_and_does_not_mutate_inputs(self):
        data=records({('A','r1c1'):'green',('B','r1c2'):'red'})
        before=deepcopy(data);orders=propose_work_orders(data,plan(),'C1');old=deepcopy(orders)
        first=build_repair_tasks(orders,data,plan());second=build_repair_tasks(orders,data,plan())
        self.assertEqual(first,second);self.assertEqual(data,before);self.assertEqual(orders,old)

    def test_forged_or_stale_order_does_not_authorize_automatic_repair(self):
        data=records({('A','r1c1'):'empty'});orders=propose_work_orders(data,plan(),'C1')
        orders[0]['source_evidence']['raw_image']='other.png'
        tasks=build_repair_tasks(orders,data,plan())
        self.assertEqual([x['type'] for x in tasks],['manual_review'])

    def test_reopened_stable_order_uses_new_evidence_action_batch(self):
        first=records({('A','r1c1'):'empty'},100,'episode-one')
        second=records({('A','r1c1'):'empty'},102,'episode-two')
        old=propose_work_orders(first,plan(),'same-cycle')
        new=propose_work_orders(second,plan(),'same-cycle')
        self.assertEqual(old[0]['id'],new[0]['id'])
        tasks_old=build_repair_tasks(old,first,plan())
        tasks_new=build_repair_tasks(new,second,plan())
        self.assertNotEqual(tasks_old[0]['batch_id'],tasks_new[0]['batch_id'])
        self.assertNotEqual(tasks_old[0]['task_id'],tasks_new[0]['task_id'])

    def test_seeded_known_layouts_are_conserved_and_repaired_atomically(self):
        rng=random.Random(20261030)
        p=plan()
        desired={(cabinet,cell):value for cabinet,data in p['cabinets'].items()
                 for cell,value in data['cells'].items()}
        target_counts=Counter(desired.values())
        for trial in range(200):
            with self.subTest(trial=trial):
                before={key:rng.choice(('red','yellow','blue','green','empty')) for key in desired}
                data=records(before)
                orders=propose_work_orders(data,p,'seeded-'+str(trial))
                tasks=build_repair_tasks(orders,data,p)
                actual=dict(before)
                sources=[(t['source']['cabinet_id'],t['source']['cell']) for t in tasks if 'source' in t]
                targets=[(t['target']['cabinet_id'],t['target']['cell']) for t in tasks if 'target' in t]
                self.assertEqual(len(sources),len(set(sources)))
                self.assertEqual(len(targets),len(set(targets)))
                for task in tasks:
                    for requirement in task['preconditions']:
                        key=(requirement['cabinet_id'],requirement['cell'])
                        self.assertEqual(before[key],requirement['observed'])
                    if 'source' in task:
                        key=(task['source']['cabinet_id'],task['source']['cell'])
                        self.assertEqual(before[key],task['color'])
                        actual[key]='empty'
                for task in tasks:
                    if 'target' in task:
                        key=(task['target']['cabinet_id'],task['target']['cell'])
                        self.assertEqual(actual[key],'empty')
                        actual[key]=task['color']
                self.assertEqual(actual,desired)
                initial_counts=Counter(before.values())
                for color in ('red','yellow','blue','green'):
                    replenished=sum(t['type']=='restock' and t['color']==color for t in tasks)
                    staged=sum(t['type']=='quarantine' and t['color']==color for t in tasks)
                    self.assertEqual(replenished,max(target_counts[color]-initial_counts[color],0))
                    self.assertEqual(staged,max(initial_counts[color]-target_counts[color],0))


if __name__=='__main__':unittest.main()
