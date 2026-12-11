"""真实Qt面板对接真实C控制仿真：切区、采点、回读与防串表。"""
import os,time,sys,tempfile
from pathlib import Path
os.environ['QT_QPA_PLATFORM']='offscreen'
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root/'pid_tuner'))
from PyQt5 import QtCore,QtGui,QtWidgets as W
import dbg_panel,action_tuner
from simulation.runtime import Engine
from simulation_panel import SimLink,SimSerial

app=W.QApplication([])
font_id=QtGui.QFontDatabase.addApplicationFont('C:/Windows/Fonts/msyh.ttc')
families=QtGui.QFontDatabase.applicationFontFamilies(font_id)
app.setFont(QtGui.QFont(families[0] if families else 'Microsoft YaHei',10))
engine=Engine();host=dbg_panel.Main();host.table=engine.metadata
host.ser=SimSerial();host.simulation_mode=True
link=SimLink(host,engine,None);link.timer.stop();host.link=link
workspace=action_tuner.configure_action_window(host);host.fill_params()
panel=host.setup_panel;nav=host.mission_workspace
def until(predicate):
 end=time.monotonic()+10
 while time.monotonic()<end and not predicate():app.processEvents();time.sleep(.001)
 assert predicate(),host.logbox.toPlainText()[-3000:]
def idle():return not panel.operation_busy and not panel.pending and not panel.queue
def area():return int(engine.get('nav_start_area'))
engine.set('nav_area_request',1);engine.set('nav_area_cmd',1);engine.tick(.005)
panel.read_all();until(lambda:panel.complete_snapshot and idle())
assert area()==1 and panel.config['start_area']==1
original=panel.config['points'][0]['target'][:]
selector=workspace.area_selector
selector.choice.setCurrentIndex(1);selector.switch();until(lambda:idle() and panel.complete_snapshot and panel.config['start_area']==2)
assert area()==2 and len(panel.config['points'])==11
assert all(p['ready']==1 for p in panel.config['points'])
for i in (2,6):
    raw, transition, process = panel.config['points'][i-1:i+2]
    assert abs(transition['target'][0]-(raw['target'][0]+process['target'][0])/2)<.002
    assert transition['target'][1:]==[raw['target'][1],process['target'][2]]
    assert transition['order']==1 and process['order']==0
assert all(b['ready']==0 for b in panel.config['rectangles'])
assert engine.get('mis_nav_running')==0

# Actual command/reply path edits only the active profile and immediately reads it back.
panel.table.selectRow(0);panel.kind.setCurrentIndex(0)
panel.x.setValue(-501);panel.y.setValue(202);panel.yaw.setValue(91);panel.order.setCurrentIndex(1)
panel.point_command(2);until(idle)
assert panel.config['points'][0]['target']==[-501,202,91]
assert panel.config['points'][0]['ready']==1
selector.choice.setCurrentIndex(0);selector.switch();until(lambda:idle() and panel.complete_snapshot and panel.config['start_area']==1)
assert area()==1 and panel.config['points'][0]['target']==original
selector.choice.setCurrentIndex(1);selector.switch();until(lambda:idle() and panel.complete_snapshot and panel.config['start_area']==2)
assert panel.config['points'][0]['target']==[-501,202,91]

# Local drafts cannot be discarded by an accidental area switch.
panel.route_editor.points.item(0,1).setText('-666')
selector.choice.setCurrentIndex(0);selector.switch();app.processEvents()
assert area()==2 and panel.route_editor.points.item(0,1).text()=='-666'
panel.read_all();until(lambda:idle() and panel.complete_snapshot)

# Even when the GUI view is stale, production firmware rejects a switch in a live mission.
engine.set('mis_debug_station',1);engine.set('mis_debug_enter',1);engine.tick(.005)
assert int(engine.get('mis_phase'))==1
host.mission_values.update(mis_phase=0,mis_nav_running=0,act_kind=0,base_rel_active=0,mis_stop=0)
selector.choice.setCurrentIndex(0);selector.switch();until(idle)
assert area()==2 and int(engine.get('nav_area_result'))==2
engine.set('mis_stop',1);engine.tick(.005);host.mission_values.update(mis_stop=1,mis_phase=4)
selector.switch();until(lambda:idle() and panel.complete_snapshot and panel.config['start_area']==1)
assert area()==1

# Both workspaces share the active board and return to point 11.
selector.choice.setCurrentIndex(1);selector.switch();until(lambda:idle() and panel.complete_snapshot and panel.config['start_area']==2)
host.tabs.setCurrentWidget(nav);app.processEvents()
assert host.link is link and host.action_navigation_profile
nav.area_selector.tick();assert '启停区2' in nav.area_selector.status.text() and '点11' in nav.area_selector.status.text()
host.resize(1550,1000);host.show();app.processEvents()
out=Path(tempfile.mkdtemp(prefix='agv-start-areas-'))/'navigation.png';host.grab().save(str(out))
print('PREVIEW:',out)
nav.close_trace();link.run_flag=False;link.timer.stop();host.link=None;host.ser=None;host.close();engine.close();app.processEvents()
print('PASS: real Qt + real C: two independent profiles; N5 identity; editing/readback; RAM restoration; draft guard; busy refusal; one serial connection')
