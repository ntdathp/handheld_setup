import sys,time,io,csv,unittest
from livox_flir_sync import protocol as h
class FakeESP:
 def __init__(self):
  self.start=time.monotonic_ns(); self.buf=bytearray(); self.active=False;self.commands=[];self.frame=0;self.heart=0
 def us(self): return (time.monotonic_ns()-self.start)//1000
 def add(self,p):self.buf.extend(h.encode(p))
 @property
 def in_waiting(self): self.pump();return min(len(self.buf),7)
 def pump(self):
  if self.active:
   now=self.us()
   if now-self.heart>3000000:self.active=False;self.add('F,2');return
   while self.target+self.frame*100000<=now:
    us=self.target+self.frame*100000;s=self.frame//10
    if self.frame%10==0:self.add(f'P,{self.session},{s},{s},{us}')
    self.add(f'T,{self.session},{self.frame},{s},{us}');self.frame+=1
 def read(self,n):
  self.pump()
  if not self.buf:time.sleep(.001);self.pump()
  out=bytes(self.buf[:n]);del self.buf[:n];return out
 def write(self,p):
  f=h.decode(p); self.commands.append(f)
  if f[0]=='X':self.active=False;self.add('X')
  elif f[0]=='Q':self.add(f'R,{f[1]},{self.us()},{self.us()}')
  elif f[0]=='A':
   assert len(f)==4
   self.session=int(f[1]);self.target=int(f[2]);self.epoch=int(f[3]);self.heart=self.us();self.frame=0
   assert 200000<=self.target-self.us()<=10000000
   self.active=True;self.add(','.join(f[:3]))
  elif f[0]=='K':
   assert int(f[1])==self.session
   self.heart=self.us()
  return len(p)
class Tests(unittest.TestCase):
 def test_crc(self):
  self.assertEqual(h.encode('123456789'),b'123456789*29B1\n')
  self.assertEqual(h.decode(h.encode('K,123')),['K','123'])
  with self.assertRaises(ValueError):h.decode(b'K,123*0000\n')
 def test_timer_deadline_fault_is_reported(self):
  with self.assertRaisesRegex(h.SyncError,'timer deadline missed'):
   h.check_fault(['F','7'])
 def test_core_affinity_fault_is_reported(self):
  with self.assertRaisesRegex(h.SyncError,'core affinity mismatch'):
   h.check_fault(['F','8'])
 def test_stop_acknowledgement_skips_a_pending_fault(self):
  fake=FakeESP();fake.add('F,7')
  h.stop_clock(h.Link(fake))
  self.assertEqual(fake.commands[-1],['X'])
  self.assertFalse(fake.active)
 def test_clock_probes_can_be_cancelled_before_sending_queries(self):
  fake=FakeESP()
  h.estimate_offset(h.Link(fake),should_stop=lambda:True)
  self.assertFalse(fake.commands)
 def test_map_and_loss(self):
  c=h.EventClock(1,1767225600)
  self.assertEqual(c.accept(['P','1','0','0','1000000'])[-1],1767225600000000000)
  self.assertEqual(c.accept(['T','1','0','0','1000000'])[-1],1767225600000000000)
  self.assertEqual(c.accept(['T','1','1','0','1100005'])[-1],1767225600100005000)
  with self.assertRaises(h.SyncError):c.accept(['T','1','3','0','1300000'])
 def test_session_and_anchor(self):
  with self.assertRaises(h.SyncError):h.EventClock(1,10).accept(['T','1','0','0','100'])
  with self.assertRaises(h.SyncError):h.EventClock(1,10).accept(['P','2','0','0','100'])
 def test_cancel_before_arm(self):
  fake=FakeESP();h.run(h.Link(fake),io.StringIO(),should_stop=lambda:True)
  self.assertFalse(any(c[0]=='A' for c in fake.commands))
 def test_full_protocol_fragmented(self):
  fake=FakeESP();link=h.Link(fake);output=io.StringIO()
  events=[];states=[]
  h.run(link,output,2.3,on_event=lambda row,received: events.append((row,received)),on_status=states.append)
  self.assertEqual(states[0]['state'],'armed')
  self.assertGreater(len(events),20)
  link.send('X');link.wait_for(lambda m:m==['X'])
  rows=list(csv.DictReader(io.StringIO(output.getvalue())))
  p=[r for r in rows if r['kind']=='P']; t=[r for r in rows if r['kind']=='T']
  self.assertEqual(len(p),3);self.assertGreaterEqual(len(t),23)
  self.assertEqual(int(p[1]['estimated_sensor_timestamp_ns'])-int(p[0]['estimated_sensor_timestamp_ns']),1000000000)
  self.assertGreaterEqual(sum(c[0]=='K' for c in fake.commands),4)
  self.assertFalse(fake.active)
if __name__=='__main__':unittest.main()

# Camera preparation must complete before ARM; failures must leave pulses stopped.
def test_camera_startup_failure_never_arms():
 fake=FakeESP()
 def fail(offset,rtt):
  assert not fake.active
  raise RuntimeError('camera unavailable')
 import pytest
 with pytest.raises(RuntimeError,match='camera unavailable'):
  h.run(h.Link(fake),io.StringIO(),before_arm=fail)
 assert not any(c[0]=='A' for c in fake.commands)
