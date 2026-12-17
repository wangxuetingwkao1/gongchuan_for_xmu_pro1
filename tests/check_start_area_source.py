"""Source writes retain the other area's coordinates and select the saved boot area."""
from pathlib import Path
import copy,sys,tempfile,shutil,re,subprocess
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root/'pid_tuner'))
from agv_setup_panel import blank_config,validate_config,write_source
from route_frame import LEGACY_POINTS
temp=Path(tempfile.mkdtemp(prefix='agv-area-source-'))
nav=temp/'agv_navigation.c';profiles=temp/'agv_route_profiles.c'
shutil.copy2(root/'USER/agv_navigation.c',nav);shutil.copy2(root/'USER/agv_route_profiles.c',profiles)
before=nav.read_bytes()
c=blank_config();c['start_area']=2;c['points'][0].update(target=[-1234,567,91],ready=1,order=1)
c['rectangles'][0]=dict(bounds=[-3000,0,0,3000],ready=1);c['profile_flags']=[1,1,0]
c['points'][2].update(target=[-87,432,0],ready=1)
c['points'][3]['target'][2]=176
backup=write_source(c,nav);assert backup.is_file() and nav.read_bytes()==before
text=profiles.read_text(encoding='utf-8');assert 'nav_start_area_boot = 2U' in text
block=re.search(r'volatile AgvRouteProfile nav_start_area2\s*=\s*\{.*?\};',text,re.S)[0]
# Compile the generated aggregate using the real profile header, then inspect independent fields.
(temp/'agv_navigation.h').write_text('''#include <stdint.h>
#define AGV_NAV_POINT_COUNT 11
#define NAV_XY 0
#define NAV_YX 1
typedef struct {float x,y,yaw;} Action_Pose;
typedef struct {uint8_t order,ready;} AgvNav_Setting;
typedef struct {float x_min,x_max,y_min,y_max;uint8_t ready;} AgvField_Rect;
''')
shutil.copy2(root/'USER/agv_route_profiles.h',temp/'agv_route_profiles.h')
(temp/'verify.c').write_text('#include <assert.h>\n#include "agv_route_profiles.h"\n'+block+'''
int main(void){assert(nav_start_area2.points[0].target.x==-1234);
assert(nav_start_area2.points[0].route.order==1&&nav_start_area2.points[0].route.ready==1);
assert(nav_start_area2.points[10].route.ready==0&&nav_start_area2.rectangles[0].x_min==-3000);
assert(nav_start_area2.points[2].target.y==432&&nav_start_area2.points[2].target.yaw==176&&nav_start_area2.flags[0]==1&&nav_start_area2.flags[1]==0&&nav_start_area2.flags[2]==0);}
''')
build=subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(temp/'verify.c'),'-o',str(temp/'verify.exe')],capture_output=True,text=True)
assert build.returncode==0,build.stderr;subprocess.run([str(temp/'verify.exe')],check=True)
area2=block
c1=blank_config();c1['points'][0].update(target=[-777,888,0],ready=1)
write_source(c1,nav);assert '-777.0f' in nav.read_text(encoding='utf-8')
text=profiles.read_text(encoding='utf-8');assert 'nav_start_area_boot = 1U' in text
assert re.search(r'volatile AgvRouteProfile nav_start_area2\s*=\s*\{.*?\};',text,re.S)[0]==area2
legacy=blank_config();legacy.pop('start_area');legacy['schema']=1
by_name={p['name']:p for p in legacy['points']}
by_name['material_1'].update(target=[-100,432,0],ready=1)
by_name['process_1'].update(target=[-900,765,175],ready=1,order=1)
legacy['points']=[by_name.get(n,dict(name=n,target=[0,0,0],ready=0,order=0)) for n in LEGACY_POINTS]
legacy['departures']=[dict(name='raw_exit_2',target=[-600,450,90],ready=1,order=0)]
imported=validate_config(legacy)
assert imported['start_area']==1 and imported['schema']==2 and len(imported['points'])==11
assert imported['points'][2]['target']==[-500,432,175] and imported['points'][2]['ready']==1
assert imported['points'][3]['order']==0
assert imported['points'][6]['target']==[-600,450,180] and imported['points'][6]['order']==1
bad=copy.deepcopy(c);bad['start_area']=3
try:write_source(bad,nav);raise AssertionError('invalid area accepted')
except ValueError:pass
print('PASS: independent area1/area2 source writes; boot selector; generated C initializer compiles; legacy JSON defaults to area1; invalid identity rejected')
