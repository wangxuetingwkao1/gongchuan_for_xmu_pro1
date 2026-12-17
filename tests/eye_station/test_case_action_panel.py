"""Real Qt controls with a fake transaction transport; never opens serial."""
from pathlib import Path
import sys,time
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets as W
import dbg_panel,action_tuner
app=W.QApplication.instance() or W.QApplication([])
host=dbg_panel.Main();workspace=action_tuner.configure_action_window(host);app.processEvents()
class Transport:
    def __init__(self):self.cache={'eye_test_active':0,'eye_test_version':2};self.writes=[]
    def begin_operation(self):return True
    def end_operation(self):pass
    def queries(self,names):return [('Q',n) for n in names]
    def commands(self,pairs):return [('W',n,v) for n,v in pairs]
    def transact(self,commands,done=None):
        for c in commands:
            if c[0]=='Q':host.value_times[c[1]]=time.monotonic()
            else:self.writes.append((c[1],c[2]));self.cache[c[1]]=c[2]
        if done:done()
    def fail(self,text):raise AssertionError(text)
fake=Transport();workspace.panel=fake;widget=workspace.case_servos.case_test
workspace.follow.setChecked(False);workspace.kind.setCurrentIndex(workspace.kind.findData(1));workspace.steps.selectRow(0);app.processEvents()
assert fake.writes==[]
widget.slot.setCurrentIndex(1);widget.ring.setCurrentIndex(2);widget.run.click()
assert fake.writes[-5:]==[('eye_test_station',1),('eye_test_case',0),('eye_test_slot',2),('eye_test_ring',3),('eye_test_cmd',1)]
before=list(fake.writes);widget.skip.click();assert fake.writes==before and not widget.run.isEnabled()
workspace.kind.setCurrentIndex(workspace.kind.findData(4));app.processEvents()
assert widget.current==(3,7) and widget.run.isEnabled() and '只观察' in widget.detail.text()
widget.run.click()
assert fake.writes[-5:]==[('eye_test_station',3),('eye_test_case',7),('eye_test_slot',2),('eye_test_ring',3),('eye_test_cmd',1)]
widget.skip.click()
assert widget.current==(3,0) and widget.run.isEnabled() and '±20°' in widget.detail.text()
assert {'eye_back_side_deg','eye_back_turn_min_ext_mm'}<=set(workspace.case_servos.shown_names)
widget.skip.click()
assert widget.current==(3,1) and not widget.run.isEnabled()
widget.skip.click()
assert widget.current==(3,2) and widget.run.isEnabled()
assert {'eye_back_side_deg','eye_back_min_ext_mm','eye_back_center_min_ext_mm','eye_back_turn_min_ext_mm'}<=set(workspace.case_servos.shown_names)
assert '84.27' in widget.detail.text()
for station,detail in ((3,'8669'),(2,'请先执行P3')):
    widget.tick(dict(eye_test_state=5,eye_test_error=10,eye_test_station=station,eye_test_case=2),time.monotonic())
    assert detail in widget.state.text()
workspace.kind.setCurrentIndex(workspace.kind.findData(3));workspace.steps.selectRow(3);app.processEvents();assert widget.record.isHidden()
workspace.send_visual_response(0x43);assert fake.writes[-1]==('test_send_resp',3)
workspace.send_visual_response(0x39);assert fake.writes[-1]==('test_send_resp',1)
workspace.start_visual_flow();assert fake.writes[-1]==('test_send_resp',4)
workspace.kind.setCurrentIndex(workspace.kind.findData(2));workspace.eye_station_box.setCurrentIndex(workspace.eye_station_box.findData(4));workspace.start_batch()
assert ('eye_station',4) in fake.writes[-5:]
# Feature availability must not depend on the removed numeric parameter upper limit.
from vision_command_panel import VisionCommandPanel
host.table = {spec['id']: dict(spec, max=0) for spec in action_tuner.local_catalog().values()}
commands = []
host.setup_panel.write_one = lambda name, value: commands.append((name, value))
vision = VisionCommandPanel(host);vision.refresh()
assert vision.buttons[0x45].isEnabled() and vision.buttons[0x24].isEnabled()
assert not vision.buttons[0x25].isEnabled()
vision.buttons[0x43].click();assert commands[-1] == ('test_send_resp', 3)
assert '0x29' in vision.status.text()
assert host.ser is None
host.close();app.processEvents()
print('PASS Qt action checks: view/skip no writes, exact case/slot/ring commands, no teaching, actual39/43/45 mappings, temp selection preserved; no serial')
