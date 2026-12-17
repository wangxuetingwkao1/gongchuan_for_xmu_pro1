"""Exercise the real Qt widgets, wire acknowledgements and source persistence offline."""
import os
os.environ['QT_QPA_PLATFORM']='offscreen'
from pathlib import Path
import sys,re,csv,tempfile,copy,time,importlib.util
from PyQt5 import QtWidgets,QtCore,QtGui

D=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(D/'pid_tuner'))
import dbg_panel
from agv_setup_panel import blank_config,validate_config,write_source
from route_frame import POINTS, ROUTE_SNAPSHOT_VERSION, TRANSITION_ROWS, point_yaw
app=QtWidgets.QApplication([])
app.setStyle('Fusion')
font_id=QtGui.QFontDatabase.addApplicationFont(r'C:\Windows\Fonts\msyh.ttc')
fonts=QtGui.QFontDatabase.applicationFontFamilies(font_id)
if fonts:app.setFont(QtGui.QFont(fonts[0],10))
ui=dbg_panel.Main();sent=[]
src=(D/'USER/dbg_link.c').read_text(encoding='utf-8')
for index,m in enumerate(re.finditer(r'(U8RW|U8RO|F32RW|F32RO|U32RO)\s*\(\s*(\w+)\s*,[^\n]*',src)):
 if m[2]=='i':continue
 macro=m[1];args=next(csv.reader([m[0][m[0].index('(')+1:].rsplit(')',1)[0]],skipinitialspace=True));i=int(args[0]) if args[0].isdigit() else 5000+index;rw=macro.endswith('RW')
 ui.table[i]=dict(id=i,name=args[1],type='f32' if macro.startswith('F32') else 'u8',unit=args[5] if rw else args[3],
    min=float(args[3].rstrip('fFuU')) if rw else 0,max=float(args[4].rstrip('fFuU')) if rw else 0,rw=rw,
    scope=(args[6] if rw else args[4]).strip("'"),desc=args[7] if rw else args[5])
for i,n in enumerate(['loc_x','loc_y','loc_yaw','gyro_yaw','grab_test','p_st','st_st','back_st','obj_cnt','ring_cnt','tray_tar','tray_servo.Servo_angle','ext.Now_Angle','lift.Now_Angle'],100):
 ui.table[i]=dict(id=i,name=n,type='f32',unit='',min=0,max=0,rw=False,scope='S',desc='')

class Board:
 def __init__(self):
  self.config=blank_config();self.byname={v['name']:i for i,v in ui.table.items()};self.values={v['name']:0 for v in ui.table.values()}
  self.values.update(loc_x=123.4, loc_y=567.8);self.values.update(self.config['settings']);self.values['field_warn_only']=1;self.values['field_guard_enabled']=0;self.values['nav_yaw_P']=2;self.values['base_rel_axes_version']=6;self.values['route_snapshot_version']=ROUTE_SNAPSHOT_VERSION
 def set_nchan(self,n):self.n=n
 def emit(self,line):QtCore.QTimer.singleShot(0,lambda:ui.on_line(line))
 def send(self,line):
  sent.append(line);part=line.split()
  if part[0]=='W':
   name=ui.table[int(part[1])]['name'];value=float(part[2]);self.values[name]=value
   self.emit('OK W')
   if name in ('nav_edit_cmd','field_edit_cmd'):QtCore.QTimer.singleShot(2,lambda n=name,v=value:self.edit(n,int(v)))
   if name=='mis_reset':QtCore.QTimer.singleShot(2,lambda:self.values.update(mis_reset=0))
  elif part[0]=='N':
   self.emit(f'BEGIN N {ROUTE_SNAPSHOT_VERSION} 42 {len(POINTS)} 5 1')
   for i,p in enumerate(self.config['points']):
    self.emit('NP %d %s %d %d'%(i+1,' '.join(str(x) for x in p['target'][:2]+[point_yaw(self.config['points'], i)]+p['begin']+p['end']),p['order'],p['ready']))
   for i,b in enumerate(self.config['rectangles']):
    self.emit('NF %d %s %d'%(i+1,' '.join(str(x) for x in b['bounds']),b['ready']))
   keys=['field_body_length_mm','field_body_width_mm','field_margin_mm','field_edge_margin_mm','field_lookahead_s','field_reverse_x','field_reverse_y','field_edge_tolerance_mm']
   self.emit('NS '+' '.join(str(self.values[k]) for k in keys)+' 0 0 0 0 0 0 1')
   self.emit('OK N 42')
  elif part[0]=='Q' and len(part)==2:
   n=ui.table[int(part[1])]['name'];self.emit('V %s %.9f'%(part[1],self.values[n]))
 def edit(self,name,op):
  v=self.values;prefix=name[:-4];v[prefix+'_cmd']=0
  if prefix=='nav_edit':
   point=int(v['nav_edit_point']);p=self.config['points'][point-1];kind=int(v['nav_edit_kind']);key=['target','begin','end'][kind]
   if op==1:
    v.update(nav_edit_x=p[key][0],nav_edit_y=p[key][1],nav_edit_yaw=point_yaw(self.config['points'], point-1),nav_edit_order=p['order'],nav_edit_ready=p['ready'])
   elif op in (2,3):
    x,y=(v['loc_x'],v['loc_y']) if op==3 else (v['nav_edit_x'],v['nav_edit_y'])
    yaw=point_yaw(self.config['points'], point-1) if point-1 in TRANSITION_ROWS else v['nav_edit_yaw']
    p[key]=[x,y]+([yaw] if kind==0 else []);p['order']=int(v['nav_edit_order']);p['ready']=int(v['nav_edit_ready'])|(1<<kind)
    v.update(nav_edit_x=x,nav_edit_y=y,nav_edit_yaw=yaw,nav_edit_ready=p['ready'])
   elif op==5:p['ready']=int(v['nav_edit_ready'])
  else:
   b=self.config['rectangles'][int(v['field_edit_index'])-1]
   if op==1:
    v.update(zip(['field_edit_x_min','field_edit_x_max','field_edit_y_min','field_edit_y_max'],b['bounds']));v['field_edit_ready']=b['ready']
   elif op==2:b['bounds']=[v[n] for n in ['field_edit_x_min','field_edit_x_max','field_edit_y_min','field_edit_y_max']];b['ready']=int(v['field_edit_ready'])
   elif op==3:b['ready']=0;v['field_edit_ready']=0
  v[prefix+'_seq']+=1;v[prefix+'_result']=1

board=Board();ui.link=board;ui.fill_params();panel=ui.setup_panel
def until(predicate,timeout=15):
 end=time.monotonic()+timeout
 while not predicate() and time.monotonic()<end:
  app.processEvents();time.sleep(.001)
 assert predicate(),ui.logbox.toPlainText()[-2500:]
def idle():return not panel.operation_busy and not panel.pending and not panel.queue
before=len(sent);panel.read_all();until(lambda:panel.complete_snapshot and idle())
assert sent[before:].count('N')==1 and not any(x.startswith('W ') for x in sent[before:]),sent[before:]
assert len(sent[before:])<=2,sent[before:]  # background Q may resume after snapshot completion
assert panel.config==blank_config()
panel.table.selectRow(5);panel.kind.setCurrentIndex(0);panel.point_command(3)
until(lambda:idle() and panel.config['points'][5]['ready']==1)
assert panel.config['points'][5]['target'][:2]==[123.4,567.8]
assert panel.config['points'][2]['ready']==0
panel.apply_all();until(lambda:idle() and all(p['ready']==(1 if i==5 else 0) for i,p in enumerate(board.config['points'])))
assert board.config['points']==panel.config['points']
assert board.values['field_axes_confirmed']==0 and board.values['mis_stop']==0  # Configuration does not reset/stop an idle task.
assert board.values['field_guard_enabled']==0  # Editing routes must not enable map checks.
assert all(b['ready']==0 for b in board.config['rectangles'])
for kind in range(1,5):
 board.values['mis_debug_visual_start']=0
 button=panel.findChild(QtWidgets.QPushButton,'batch_start_%d'%kind)
 assert button is not None
 button.click()
 until(lambda:idle() and board.values.get('mis_debug_visual_start')==1)
 assert board.values['mis_debug_action']==kind and board.values['dbg_skip_align']==0
assert not any('做1件' in b.text() for b in panel.findChildren(QtWidgets.QPushButton))
assert len([b for b in panel.findChildren(QtWidgets.QPushButton) if b.objectName().startswith('batch_start_')])==4
for kind in range(1,5):
 board.values['mis_debug_visual_start']=0
 button=ui.wg_entry.findChild(QtWidgets.QPushButton,'batch_start_%d'%kind)
 assert button is not None
 button.click();until(lambda:idle() and board.values.get('mis_debug_visual_start')==1)
 assert board.values['mis_debug_action']==kind
for name in ['auto_grab','back_loop','place_loop_test','stack_auto','grab_test','p_st','mis_debug_slot']:
 assert re.search(r'U8RO\s*\([^\n]*"'+name+r'"',src),name
ui.mission_values.update(act_step=0,mis_station=0,mis_phase=2,mis_allowed=4,mis_count=2)
panel.tick();assert '抓回 完成2/3' in panel.status.text()
panel.write_one('test_send_resp',3);until(idle);assert board.values['test_send_resp']==3
# Source write persists only route/map/settings, with backup and no 0->measured conversion.
out=Path(tempfile.mkdtemp(prefix='agv-source-write-'));target=out/'agv_navigation.c'
target.write_bytes((D/'USER/agv_navigation.c').read_bytes());backup=write_source(panel.config,target)
assert backup.exists();text=target.read_text(encoding='utf-8')
assert re.search(r'material_2\s*=\s*\{123\.4f, 567\.8f, 0\.0f\}',text)
assert 'field_axes_confirmed = 1U' in text
bad=copy.deepcopy(panel.config);bad['points'][0]['target'][0]=float('nan')
try:validate_config(bad);raise AssertionError('NaN accepted')
except ValueError:pass
# From standby, Next Point chooses the current station and arms only its first point.
ui.mission_values.update(mis_phase=0,act_kind=0,mis_nav_running=0,base_rel_active=0)
panel.station.setCurrentIndex(0);panel.next_point();until(idle)
assert board.values['mis_debug_station']==1 and board.values['mis_debug_enter']==1 and board.values['mis_next']==1
panel.skip_vision.setChecked(False);until(idle)
before=len(sent);ui.mission_values['mis_phase']=2;panel.next_point();assert len(sent)==before
panel.skip_vision.setChecked(True);until(idle)
panel.next_point();until(idle);assert board.values['mis_skip_vision']==1 and board.values['mis_next']==1
ui.mission_values['mis_phase']=0
# Actual incremental writer iterates list[Param], and emits one W per changed ID.
param=ui.tab[ui.setup_panel.ident('grab_sp_P')][0];param.ed.setText('12.5');param.dirty=True
original=QtWidgets.QMessageBox.question;QtWidgets.QMessageBox.question=lambda *a,**k:QtWidgets.QMessageBox.Yes
before=len(sent);ui.write_all();QtWidgets.QMessageBox.question=original
assert sum(s.startswith('W %d '%param.item['id']) for s in sent[before:])==1
until(idle)
assert len(ui.sel)==43 and len(('R '+','.join(str(i) for i in ui.sel)).encode())+1<256
assert ui.tuning_panel.tabs.count()==4
for name in ['place_sp_P','back_sp_P','place_xy_P','back_xy_P','place_xy_I','back_yaw_D']:
 ident=board.byname[name]
 assert any(isinstance(w,dbg_panel.TuningParam) for w in ui.tab[ident]),name
card=next(w for w in ui.tab[board.byname['place_xy_I']] if isinstance(w,dbg_panel.TuningParam))
card.set_value(0);card.ed.setText('0.5');card.ed.textEdited.emit('0.5');card.set_value(0.2)
assert card.ed.text()=='0.5' and card.current_value==0.2
before=len(sent);card.do_write();until(idle)
assert sum(s.startswith('W %d '%card.item['id']) for s in sent[before:])==1
assert not any(s.startswith('W %d '%board.byname['back_xy_I']) for s in sent[before:])
before=len(sent);card.ed.setText('nan');card.do_write();assert len(sent)==before
card.ed.setText('0.5')
# Relative motion panel: writes are acknowledged in order, command last; no reset/navigation or visual reply.
# The axes-version guard and several status fields are declared in eye_debug_table.inc.
from agv_setup_panel import RELATIVE_DIAGNOSTICS
from action_tuner import local_catalog
catalog = local_catalog()
for name in RELATIVE_DIAGNOSTICS:
 if name not in board.byname:
  entry = catalog[name]
  ui.table[entry['id']] = entry
  board.byname[name] = entry['id']
  board.values.setdefault(name, 0)
panel.relative_inputs['base_rel_speed'].setValue(500)
panel.relative_inputs['base_rel_dx'].setValue(100)
panel.relative_inputs['base_rel_dy'].setValue(-25)
panel.relative_inputs['base_rel_dyaw'].setValue(15)
before=len(sent);panel.start_relative();until(idle)
assert board.values['base_rel_dx']==100 and board.values['base_rel_dy']==-25 and board.values['base_rel_dyaw']==15
writes=[ui.table[int(s.split()[1])]['name'] for s in sent[before:] if s.startswith('W ')]
assert writes[-1]=='base_rel_cmd' and not set(writes)&{'mis_reset','mis_next','test_send_resp'}
assert board.values['base_rel_cmd']==1 and board.values['base_rel_speed']==500
panel.cache['field_guard_enabled']=1
assert not hasattr(panel, 'relative_unmapped')
panel.relative_inputs['base_rel_dx'].setValue(201)
before=len(sent);panel.start_relative();until(idle)
assert board.values['base_rel_dx']==201 and board.values['base_rel_cmd']==1
assert not any(s.startswith(('W 2223 ', 'W 2403 ', 'W 2386 ')) for s in sent[before:])
# Connection loss cancels an outstanding snapshot immediately and clears operation state.
old_link=ui.link;panel.operation_busy=True;panel.config_operation=True;panel.pending='Q 2216';panel.queue.append('Q 2215')
ui.link=None;panel.tick();assert idle() and not panel.complete_snapshot
ui.link=old_link;panel.read_all();until(lambda:panel.complete_snapshot and idle())
estimated=blank_config();estimated.update(source='onsite_seeded_estimate',estimate_notes=['user requested estimate'])
assert validate_config(estimated)['source']=='onsite_seeded_estimate'

ui.resize(1500,940);ui.tabs.setCurrentWidget(panel);ui.show();app.processEvents()
loop=QtCore.QEventLoop();QtCore.QTimer.singleShot(300,loop.quit);loop.exec_()
panel.status.setText('离线界面验证：测试数据不是现场坐标。\n'+panel.status.text())
picture=out/'setup-panel.png';assert ui.grab().save(str(picture))
panel.findChildren(QtWidgets.QTabWidget)[0].setCurrentIndex(1);app.processEvents()
assert ui.grab().save(str(out/'relative-panel.png'))
panel.findChildren(QtWidgets.QTabWidget)[0].setCurrentIndex(2);app.processEvents()
assert ui.grab().save(str(out/'calibration-panel.png'))
ui.tabs.setCurrentWidget(ui.wg_servo);ui.servo_tabs.setCurrentIndex(0);ui.tuning_panel.select_action(1);app.processEvents()
assert ui.grab().save(str(out/'place-tuning-panel.png'))
ui.tuning_panel.select_action(3);app.processEvents()
assert ui.grab().save(str(out/'back-tuning-panel.png'))
ui.link=None;ui.close();app.processEvents()
print('PASS: real Qt measured snapshot/capture/apply/ready flags, reset-start handshake, manual response, source backup, NaN rejection, incremental parameter write,43-channel subscription')
print('Preview:',picture)
