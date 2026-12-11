import os
os.environ['QT_QPA_PLATFORM']='offscreen'
from pathlib import Path
import importlib.util,re,sys,csv,tempfile
from PyQt5 import QtWidgets, QtGui, QtCore
D=Path(__file__).resolve().parents[1]
T=Path(tempfile.mkdtemp(prefix='agv-mission-panel-'))
spec=importlib.util.spec_from_file_location('mission_panel',D/'pid_tuner/dbg_panel.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
app=QtWidgets.QApplication([])
app.setStyle('Fusion')
font_id=QtGui.QFontDatabase.addApplicationFont(r'C:\Windows\Fonts\msyh.ttc')
families=QtGui.QFontDatabase.applicationFontFamilies(font_id)
if families:app.setFont(QtGui.QFont(families[0],10))
ui=module.Main()
sent=[]
class Link:
    def set_nchan(self,n):self.n=n
    def send(self,s):sent.append(s)
ui.link=Link()
# Match the names/types delivered by the firmware's dynamically appended table.
src=(D/'USER/dbg_link.c').read_text(encoding='utf-8')
for m in re.finditer(r'(U8RW|U8RO|F32RW|F32RO|U32RO)\(\s*(\d+)\s*,[^\n]*',src):
    macro=m.group(1)
    args=next(csv.reader([m.group(0)[m.group(0).index('(')+1:].rsplit(')',1)[0]],skipinitialspace=True))
    number,name=int(args[0]),args[1]
    rw=macro.endswith('RW')
    number_value=lambda x:float(x.rstrip('fFuU'))
    ui.table[number]=dict(id=number,name=name,type=('f32' if macro.startswith('F32') else 'u8'),
        unit=args[5] if rw else args[3],min=number_value(args[3]) if rw else 0,
        max=number_value(args[4]) if rw else 0,rw=rw,scope='S',desc=ui.local.get(name,''))
for number,name in enumerate(['loc_x','loc_y','loc_yaw','gyro_yaw','grab_test','p_st','st_st','back_st','ext.Now_Angle','lift.Now_Angle','ring_cnt','obj_cnt','tray_tar','tray_servo.Servo_angle'],100):
    ui.table[number]=dict(id=number,name=name,type='f32',unit='',min=0,max=0,rw=False,scope='S',desc='')
ui.fill_params()
assert len(ui.sel)==43
assert ui.local['mis_rx_zone']=='最近收到的区域号'
assert float(ui.code['grab_ext_mm'])==90
for number,it in ui.table.items():
    for widget in ui.tab.get(number,[]):widget.set_value(ui.code.get(it['name'],0))
for name in ['mis_rx_zone','mis_rx_code','mis_station','mis_wait','mis_nav_point','act_kind','act_step','act_slot']:
    number=next(i for i,v in ui.table.items() if v['name']==name)
    assert number in ui.sel,name
values={'mis_rx_zone':3,'mis_rx_code':0x33,'mis_rx_slot':2,'mis_station':3,'mis_nav_point':5,'act_kind':4,'act_step':2,'mis_wait':6}
frame=[values.get(ui.id2name[i],0) for i in ui.sel]
ui.on_frames(frame)
assert '0x33' in ui.lbl_mission.text() and '抓回 第2步' in ui.lbl_mission.text()
next(b for b in ui.wg_mission.findChildren(QtWidgets.QPushButton) if b.text()=='下一跑点').click()
assert any(str(s).strip()=='W 2000 1' for s in sent),sent
r=next(str(s).strip() for s in sent if str(s).startswith('R '))
assert len(r.encode('ascii'))+1<256,len(r)
ui.tabs.setCurrentWidget(ui.wg_mission)
ui.show();app.processEvents()
loop=QtCore.QEventLoop();QtCore.QTimer.singleShot(300,loop.quit);loop.exec_()
output=T/'panel-preview.png'
assert ui.grab().save(str(output))
ui.link=None;ui.close();app.processEvents()
print('PASS: real Qt panel opens,current appended IDs and ranges populate,43 live channels fit receive buffer, live summary and next-point command work.')
print('Preview:',output)
