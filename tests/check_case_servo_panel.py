"""Real Qt: every Case maps to the actual parameter and writes only on explicit action."""
from pathlib import Path
import time
from PyQt5 import QtWidgets as W

test=Path(__file__).with_name('check_action_tuner.py')
namespace={'__file__':str(test)}
source=test.read_text(encoding='utf-8').split('# Full flow arms vision navigation once')[0]
exec(compile(source,str(test),'exec'),namespace)
ws,ui,board,sent,until,idle=(namespace[n] for n in ('ws','ui','board','sent','until','idle'))
from case_servo_panel import case_parameters,case_gimbal_wait,grab_close_status

before=len(sent)
for kind in (1,2,3,4):
    ws.follow.setChecked(False)
    ws.kind.setCurrentIndex(ws.kind.findData(kind))
    for row in range(ws.steps.rowCount()):
        ws.steps.selectRow(row)
        step=int(ws.steps.item(row,0).text())
        assert ws.case_servos.current==(kind,step)
        wait=case_gimbal_wait(kind,step)
        if wait:assert wait in ws.cards
        for entry in case_parameters(kind,step):
            if entry:
                assert entry[0] in ws.cards and all(c.online for c in ws.cards[entry[0]])
        for name,cards in ws.cards.items():
            assert len(cards)<=(3 if name=='dbg_err' else 2), (name,len(cards))
            for card in cards:card.update_age(time.monotonic())
assert not any(s.startswith(('W ','AG ','AC ','AT ','H')) for s in sent[before:])
assert case_parameters(3,3)[1][0]=='stack_pick_gim'
assert case_parameters(4,8)[1][0]=='back_place_gim'
assert case_parameters(1,11)[0][0]=='grab_claw_release'
ws.kind.setCurrentIndex(ws.kind.findData(1))
ws.steps.selectRow(next(i for i in range(ws.steps.rowCount()) if ws.steps.item(i,0).text()=='4'))
assert 'grab_close_wait_ms' not in ws.cards and 'claw_close_delay_ms' not in ws.cards and 'grab_claw_open' in ws.cards
card=ws.cards['grab_claw_open'][-1]
card.ed.setText('32');card.ed.textEdited.emit('32')
assert all(c.ed.text()=='32' for c in ws.cards['grab_claw_open'])
before=len(sent);card.do_write();until(idle)
assert board.values['grab_claw_open']==32 and ('grab_claw_open' in ws.confirmed)
assert not any(s.startswith(('AG ','AC ','AT ')) for s in sent[before:])
scale=ws.cards['claw_servo_scale'][-1];scale.ed.setText('1');scale.ed.textEdited.emit('1');scale.do_write();until(idle)
assert board.values['claw_servo_scale']==1

# The previous5x cap must not reject6x or a larger finite setting.
item=next(x for x in ui.table.values() if x['name']=='gimbal_servo_scale')
assert item['max']>7
for value in (7,6):
    ws.apply_values({'gimbal_servo_scale':value});until(idle)
    assert board.values['gimbal_servo_scale']==value

# All four action panels share the same adjustable gimbal dwell.
for name,value in [('gimbal_soft_wait_ms',1200),('claw_servo_scale',1)]:
    ws.apply_values({name:value});until(idle)
    assert board.values[name]==value and name in ws.confirmed
assert case_gimbal_wait(1,15) is None
for kind,steps in ((1,(9,)),(2,(4,8)),(3,(4,8)),(4,(9,15))):
    for step in steps:
        assert case_gimbal_wait(kind,step) == 'gimbal_soft_wait_ms'
    assert case_gimbal_wait(kind,1) is None

# Direct servo tests use the existing fresh-state interlock; no automatic case jump.
board.values.update(act_kind=1,act_step=4,hold_case=0,act_wait=0,mis_nav_running=0,base_rel_active=0,mis_allowed=1,mis_stop=0)
ws.case_servos.test_group.setChecked(True)
ws.case_servos.test_angles['C'].setValue(10)
buttons=[b for b in ws.case_servos.findChildren(W.QPushButton) if b.text()=='单测填写角度']
before=len(sent);buttons[1].click();until(idle);assert 'AC 10.000000' not in sent[before:]
board.values['hold_case']=4
before=len(sent);buttons[1].click();until(idle);assert sent[before:].count('AC 10.000000')==1
assert not any(s.startswith('W ') for s in sent[before:])
values=dict(act_kind=1,act_step=4,hold_case=0,dbg_err=20,**{'ext.Now_Angle':0,'ext.Out_Angle':30,'lift.Now_Angle':0,'lift.Out_Angle':0})
assert '伸缩误差' in grab_close_status(values,True)
values['ext.Now_Angle']=30;assert 'Case5' in grab_close_status(values,True)
values['hold_case']=4;assert '冻结' in grab_close_status(values,True)
values.update(act_step=6,hold_case=0,claw_tar=5,**{'claw_servo.Servo_angle':5})
assert '不是实物反馈' in grab_close_status(values,True)
assert '已过期' in grab_close_status(values,False)
ui.show();ws.pages.setCurrentIndex(0);ws.mechanics_tabs.setCurrentIndex(0)
namespace['app'].processEvents()
import tempfile
directory=Path(tempfile.mkdtemp(prefix='agv-case-servo-panel-'))
ws.case_servos.test_group.setChecked(False)
namespace['app'].processEvents()
ui.grab().save(str(directory/'case-servo-preview.png'))
print('PASS: all four FSM Case mappings; no automatic commands; synchronized drafts; ACK/readback; guarded single-servo tests; truthful close diagnostics')
print('PREVIEW:',directory/'case-servo-preview.png')
ui.close()
