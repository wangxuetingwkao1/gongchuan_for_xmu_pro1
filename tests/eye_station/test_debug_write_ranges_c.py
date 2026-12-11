"""实际Put_Val：过时元数据上下限不阻挡浮点调参，保留有限数与只读语义。"""
from pathlib import Path
import tempfile,subprocess
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'USER/dbg_link.c').read_text(encoding='utf-8')
a=s.index('static uint8_t Put_Val(');b=s.index('\n}',a)+2
code="""
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#define DBG_T_F32 0
#define DBG_T_U8 1
typedef struct {void *ptr;uint8_t rw,type;float min,max;} DbgItem;
float ext_dir,lift_dir,arm_yaw_dir,ext_k,lift_k;
"""+s[a:b]+"""
int main(void){
 float value=0;DbgItem item={&value,1,DBG_T_F32,0,100};
 assert(Put_Val(&item,175)&&value==175);
 assert(Put_Val(&item,-1234.5f)&&value==-1234.5f);
 assert(Put_Val(&item,90000)&&value==90000);
 item.rw=0;assert(!Put_Val(&item,30)&&value==90000);
 item.rw=1;assert(!Put_Val(&item,NAN));
 puts("PASS actual Put_Val: values below/above old metadata accepted; readonly/nonfinite rejected");
}
"""
with tempfile.TemporaryDirectory(prefix='agv_debug_ranges_') as directory:
 path=Path(directory);(path/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror',str(path/'test.c'),'-o',str(path/'test.exe')],check=True)
 subprocess.run([str(path/'test.exe')],check=True)
