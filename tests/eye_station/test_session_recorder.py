"""Full record keeps raw wire bytes, every event, unknown/stale distinction and drains on close."""
from pathlib import Path
import csv,json,sys,tempfile,threading
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'pid_tuner'))
from session_recorder import SessionRecorder
with tempfile.TemporaryDirectory(prefix='agv_session_')as d:
 rec=SessionRecorder(d)
 data=[bytes(range(256)),b'\x00\xff\r\nV 7 3.5\n',b'\x39\x35\xff']
 for chunk in data:rec.record('raw_rx',data=chunk,nchan=43,link_id=1)
 rec.record('command_requested',command='Q 7')
 rec.record('tx_wire',data=b'Q 7\n',command='Q 7',link_id=1)
 rec.record('catalog',parameters={'7':{'id':7,'name':'tested'},'8':{'id':8,'name':'unread'}})
 rec.record('snapshot',values={'tested':{'value':3.5,'age_ms':1200,'received':True},'unread':{'value':None,'age_ms':None,'received':False}})
 rec.record('telemetry',values=[1,float('nan'),float('inf')],mapping_valid=False)
 rec.record('telemetry',accepted=True,names=['eye_active','eye_station','eye_step','eye_grab_goal_x'],values=[1,1,3,-80.5])
 rec.record('telemetry',accepted=True,names=['base_rel_active'],values=[1])
 def write(n):
  for i in range(100):rec.record('rx_line',line='V %d %d'%(n,i))
 workers=[threading.Thread(target=write,args=(i,))for i in range(3)]
 for w in workers:w.start()
 for w in workers:w.join()
 rec.close();assert not rec.worker.is_alive()and not rec.error,rec.error
 rows=[json.loads(line)for line in (rec.directory/'events.jsonl').read_text(encoding='utf-8').splitlines()]
 assert [row['sequence']for row in rows]==list(range(1,len(rows)+1))
 assert sum(row['event']=='rx_line'for row in rows)==300
 assert rows[-1]['event']=='session_end'
 assert (rec.directory/'raw_rx.bin').read_bytes()==b''.join(data)
 assert (rec.directory/'raw_tx.bin').read_bytes()==b'Q 7\n'
 cursor=0
 for row in [a for a in rows if a['event']=='raw_rx']:
  assert row['offset']==cursor;cursor+=row['length']
 snapshot=json.loads((rec.directory/'latest_snapshot.json').read_text(encoding='utf-8'))
 assert snapshot['values']['unread']['value']is None and snapshot['values']['tested']['age_ms']==1200
 actions=list(csv.DictReader((rec.directory/'operations.csv').open(encoding='utf-8-sig')))
 assert {'command_requested','tx_wire'}<={a['event']for a in actions}
 assert rec.written==len(rows)
 frames=[r for r in csv.DictReader((rec.directory/'debug.csv').open(encoding='utf-8-sig')) if r['event']=='telemetry']
 assert frames[-2]['当前状态']=='抓取' and frames[-2]['eye_grab_goal_x']=='-80.5'
 assert frames[-1]['当前状态']=='相对移动' and not frames[-1]['eye_step']
print('PASS full session journal: all300 concurrent events, exact RX/TX bytes and offsets, unknown/stale metadata, nonfinite samples, clean drain; no serial opened')
