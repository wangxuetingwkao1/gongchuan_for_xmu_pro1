"""Real Qt navigation subpages share one link and preserve action drafts."""
from pathlib import Path

test=Path(__file__).with_name('check_setup_panel.py')
ns={'__file__':str(test)}
prefix=test.read_text(encoding='utf-8').split('before=len(sent);panel.read_all();')[0]
exec(compile(prefix,str(test),'exec'),ns)
ui,panel,board,sent,app,until,idle=(ns[n] for n in ('ui','panel','board','sent','app','until','idle'))
import action_tuner

ws=action_tuner.configure_action_window(ui)
nav=ui.mission_workspace
original_link=ui.link
assert ui.tabs.currentWidget() is ui.action_scroll and ui.action_scroll.widget() is ws
assert {'跑点与全流程','路线改表','相对移动','离线仿真'} <= {ui.tabs.tabText(i) for i in range(ui.tabs.count())}
assert set(action_tuner.NAV_HEADING) <= set(ui.navigation_live_names)
panel.read_all();until(lambda:panel.complete_snapshot and idle())
card=ws.cards['eye_grab_kp_v'][0];card.ed.setText('1.25');card.dirty=True
ws.steps.selectRow(2)
chosen_step=ws.steps.item(ws.steps.currentRow(),0).text()

before=len(sent)
ui.tabs.setCurrentWidget(nav);app.processEvents()
assert ui.link is original_link
assert ui.action_navigation_profile
assert ui.fast_telemetry_names==ui.navigation_fast_names
assert len(ui.sel)<=43 and len(ui.slow_ids)<=44
assert {'nav_command_x','nav_command_y','nav_command_yaw','mis_nav_speed','nav_phase','mis_rx_x'} <= {ui.table[i]['name'] for i in ui.visible_parameters()}
assert not any(s.startswith(('W ','J','A','H')) for s in sent[before:]),'Changing page must not operate the car.'
assert ws.cards['eye_grab_kp_v'][0].ed.text()=='1.25'
assert ws.steps.item(ws.steps.currentRow(),0).text()==chosen_step

def writes(before):
 return [(ui.table[int(s.split()[1])]['name'],float(s.split()[2])) for s in sent[before:] if s.startswith('W ')]

ui.mission_values.update(act_kind=0,mis_nav_running=0,base_rel_active=0)
before=len(sent);nav.start_points();until(idle)
assert writes(before)[0]==('mis_reset',1)
assert ('mis_skip_vision',1) in writes(before) and writes(before)[-1]==('mis_next',1)
nav.speed_fields['mis_nav_speed'].setValue(400)
nav.speed_fields['mis_nav_turn_speed'].setValue(1.2)
nav.turn_first.setChecked(True)
before=len(sent);nav.apply_speed();until(idle)
assert writes(before)==[('mis_nav_speed',400),('mis_nav_turn_speed',1.2),('nav_yaw_P',2),
                        ('nav_turn_dead',1),('nav_turn_ff',.1),('nav_drive_mix',.5),('nav_turn_first',1)]
assert not nav.speed_dirty

ui.mission_values['mis_nav_running']=1
before=len(sent);nav.apply_speed();until(idle);assert not writes(before)
ui.mission_values['mis_nav_running']=0
before=len(sent);ui.tabs.setCurrentWidget(ui.action_scroll);app.processEvents()
assert ui.link is original_link and not ui.action_navigation_profile
assert ui.fast_telemetry_names==action_tuner.FAST
assert ws.cards['eye_grab_kp_v'][0].ed.text()=='1.25'
assert ws.steps.item(ws.steps.currentRow(),0).text()==chosen_step
assert not any(s.startswith(('W ','J','A','H')) for s in sent[before:])
nav.close_trace();ui.link=None;ui.close();app.processEvents()
print('PASS: embedded full navigation; one serial link; bounded per-page telemetry; no actions on switch; action drafts kept; start/speed writes and readback guarded')
