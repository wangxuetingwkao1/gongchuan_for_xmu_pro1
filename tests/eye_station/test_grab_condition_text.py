from pathlib import Path
import ast,sys
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'pid_tuner'))
from grab_diagnostics import grab_condition_text as explain
base=dict(eye_active=1,eye_step=1,eye_block=21,eye_block_actual=45.4,eye_block_limit=3)
assert '45.40mm' in explain(base) and '3.00mm' in explain(base)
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
