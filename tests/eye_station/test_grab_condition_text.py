from pathlib import Path
import ast,sys
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'pid_tuner'))
from grab_diagnostics import grab_condition_text as explain, arm_fault_row
for motor,axis in [(5,'升降'),(6,'伸缩'),(7,'云台')]:
 fault=dict(eye_step=251,eye_error=20,eye_block=60+motor,eye_block_actual=102.0,eye_block_limit=7)
 assert arm_fault_row(fault)==(motor,102,7,'反馈超过100ms')
 assert axis in explain(fault) and 'Case7' in explain(fault)
 assert '未收到反馈' in explain(dict(fault,eye_block=70+motor,eye_block_actual=-1))
 assert '零位' in explain(dict(fault,eye_block=80+motor))
 assert arm_fault_row(dict(fault,eye_step=0))==('',)*4
base=dict(eye_active=1,eye_step=1,eye_block=21,eye_block_actual=45.4,eye_block_limit=3)
assert '45.40mm' in explain(base) and '3.00mm' in explain(base)
for code,reason in enumerate(['高位退车补伸','已到后限','前后补偿未启用','超过伸缩上限','暂停下降'],45):
 assert reason in explain(dict(base,eye_block=code))
assert '禁止再向前' in explain(dict(base,eye_block=40))
assert '暂停下降' in explain(dict(base,eye_block=42))
assert '航向' in explain(dict(base,eye_block=22))
assert '贴边截断' in explain(dict(base,eye_block=14))
assert '过期' in explain(dict(base,eye_block=16))
assert '已停止' in explain(dict(base,eye_step=250))
assert '故障Case251' in explain(dict(base,eye_step=251))
assert '跟随已执行' in explain(dict(base,eye_step=3,eye_block=31))
assert '缺少明确卡点' in explain(dict(eye_active=1,eye_step=1))
# Diagnose the original subscription omission: every named live gate/output must fit USB's43 slots.
t=ast.parse((ROOT/'pid_tuner/action_tuner.py').read_text(encoding='utf-8-sig'));scope={}
for n in t.body:
 if isinstance(n,ast.Assign)and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('MECHANISM_LIVE','FAST'):
  exec(compile(ast.Module(body=[n],type_ignores=[]),'priorities','exec'),scope)
first=scope['FAST'][:43]
assert len(first)==43 and len(set(first))==43
assert {'eye_step','eye_wait','eye_error','eye_block','eye_block_actual','eye_block_limit','eye_obs_flags','eye_rx_reason','base_body_right','base_body_front','eye_ext_error'}<=set(first)
print('PASS exact-condition Chinese text and USB43-field live priorities; stopped states distinguished; old firmware fallback')

assert '观察高度' in explain(dict(base,eye_block=60))
for code in (61,62):
 assert '误差' in explain(dict(base,eye_block=code))
for code in (63,64):
 assert '已停用' in explain(dict(base,eye_block=code))

assert '贴边' in explain(dict(base,eye_station=2,eye_step=3,eye_block=98))
assert '入窗也计确认' in explain(dict(base,eye_station=2,eye_step=3,eye_block=98))

assert '定位航向' in explain(dict(base,eye_station=2,eye_step=4,eye_block=92,eye_block_actual=1,eye_block_limit=.5))

assert '首件视觉相对yaw' in explain(dict(base,eye_block=92,eye_place_yaw_mode=1))
