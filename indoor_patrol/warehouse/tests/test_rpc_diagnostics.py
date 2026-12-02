"""W2.24 offline transport diagnostics. No Gazebo calls or world changes."""
import sys,unittest,threading,time,subprocess,hashlib
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
from google.protobuf.wrappers_pb2 import BoolValue
from google.protobuf.empty_pb2 import Empty
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from slot_scene import Transport
class RequestDiagnostics(unittest.TestCase):
 def make(self):
  obj=Transport.__new__(Transport);obj.request_lock=threading.Lock();obj.trace_context=threading.local();obj.events=[];obj.trace_sink=None
  return obj
 def invoke(self,result):
  obj=self.make()
  with patch('slot_scene.subprocess.run',return_value=result) as run:
   value=obj.request('scene/info',Empty(),BoolValue)
  self.assertEqual(run.call_count,1);self.assertEqual(run.call_args.kwargs['timeout'],6)
  self.assertEqual(run.call_args.args[0][run.call_args.args[0].index('--timeout')+1],'2500')
  return value
 def test_zero_exit_service_timeout_is_not_transport_success(self):
  ok,response,d=self.invoke(NS(returncode=0,stdout='',stderr='Service call timed out\n'))
  self.assertFalse(ok);self.assertIsNone(response);self.assertEqual(d['failure_kind'],'RPC_TIMEOUT');self.assertEqual(d['exit_code'],0)
 def test_ambiguous_timeout_with_parseable_stdout_is_not_ACK(self):
  ok,response,d=self.invoke(NS(returncode=0,stdout='value: true',stderr='Service call timed out\n'))
  self.assertFalse(ok);self.assertIsNone(response);self.assertEqual(d['failure_kind'],'RPC_TIMEOUT')
 def test_valid_protobuf_has_client_and_parse_timing(self):
  ok,response,d=self.invoke(NS(returncode=0,stdout='value: true',stderr=''))
  self.assertTrue(ok);self.assertTrue(response.value);self.assertIsNone(d['failure_kind'])
  for k in ('lock_wait_s','process_elapsed_s','parse_elapsed_s'):self.assertGreaterEqual(d[k],0)
  self.assertEqual(d['rpc_timeout_ms'],2500);self.assertEqual(d['process_timeout_s'],6)
 def test_nonzero_exit_is_distinct(self):
  ok,_,d=self.invoke(NS(returncode=2,stdout='value: true',stderr='invalid option'))
  self.assertFalse(ok);self.assertEqual(d['failure_kind'],'CLI_EXIT_NONZERO')
 def test_empty_reply_is_not_success(self):
  ok,_,d=self.invoke(NS(returncode=0,stdout='  ',stderr=''))
  self.assertFalse(ok);self.assertEqual(d['failure_kind'],'EMPTY_REPLY')
 def test_invalid_protobuf_is_not_success(self):
  ok,response,d=self.invoke(NS(returncode=0,stdout='this is not protobuf',stderr=''))
  self.assertFalse(ok);self.assertIsNone(response);self.assertEqual(d['failure_kind'],'PROTOBUF_PARSE_FAILED')
 def test_outer_timeout_retains_partial_bytes_without_retry(self):
  obj=self.make();err=subprocess.TimeoutExpired('gz',6,output=b'partial reply',stderr=b'partial stderr')
  with patch('slot_scene.subprocess.run',side_effect=err) as run:ok,response,d=obj.request('create',Empty(),BoolValue)
  self.assertEqual(run.call_count,1);self.assertFalse(ok);self.assertIsNone(response)
  self.assertEqual(d['failure_kind'],'LOCAL_PROCESS_TIMEOUT');self.assertEqual(d['stdout'],'partial reply');self.assertEqual(d['stderr'],'partial stderr')
  self.assertEqual(d['stdout_sha256'],hashlib.sha256(b'partial reply').hexdigest())
 def test_missing_executable_remains_local_error_no_retry(self):
  obj=self.make()
  with patch('slot_scene.subprocess.run',side_effect=FileNotFoundError('offline missing CLI')) as run:ok,_,d=obj.request('remove',Empty(),BoolValue)
  self.assertFalse(ok);self.assertEqual(run.call_count,1);self.assertEqual(d['failure_kind'],'LOCAL_CALL_ERROR')
 def test_queue_wait_is_separate_from_call_elapsed(self):
  obj=self.make();obj.request_lock.acquire();result=[];entered=threading.Event()
  def worker():entered.set();result.append(obj.request('scene/info',Empty(),BoolValue))
  with patch('slot_scene.subprocess.run',return_value=NS(returncode=0,stdout='value: true',stderr='')):
   t=threading.Thread(target=worker);t.start();self.assertTrue(entered.wait(1));time.sleep(.05);obj.request_lock.release();t.join(2)
  self.assertFalse(t.is_alive());d=result[0][2];self.assertGreaterEqual(d['lock_wait_s'],.04);self.assertGreater(d['started_steady_s'],d['queued_steady_s'])
 def test_operation_ID_and_trace_sink_preserved(self):
  obj=self.make();seen=[];obj.trace_sink=seen.append
  with obj.operation_scope('OFFLINE-ID'),patch('slot_scene.subprocess.run',return_value=NS(returncode=0,stdout='value: true',stderr='')):ok,_,d=obj.request('scene/info',Empty(),BoolValue)
  self.assertTrue(ok);self.assertEqual(d['operation_id'],'OFFLINE-ID');self.assertEqual(seen,[d])
if __name__=='__main__':unittest.main(verbosity=2)