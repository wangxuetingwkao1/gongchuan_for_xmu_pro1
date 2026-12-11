"""Compile the production command dispatcher, including its no-argument branch."""
from pathlib import Path
import re,shutil,subprocess,tempfile
D=Path(__file__).resolve().parents[1]
T=Path(tempfile.mkdtemp(prefix='agv-debug-dispatch-'))
source=(D/'USER/dbg_link.c').read_text(encoding='utf-8')
def function(name):
    m=re.search(r'^static [^\n]*\b'+name+r'\([^\n]*\)\s*\{',source,re.M)
    assert m,name
    start=m.start();end=m.end();depth=1
    while depth:
        depth+=(source[end]=='{')-(source[end]=='}');end+=1
    return source[start:end]
stub=r'''
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
typedef uint8_t Vision_Comm_Response;
typedef struct {float Integral;} PID;
typedef struct {float Out_Angle;} Motor;
typedef struct {uint16_t id;int type;const char *unit;float min,max;int rw;char scope;const char *name,*desc;} DbgItem;
#define DBG_T_F32 0
#define DBG_T_U8 1
#define DBG_TAB_LEN 2
#define DBG_TX_MAX 44
#define DBG_FAST_MAX 44
#define DBG_TX_BULK 1
uint16_t s_slow_sel[44],s_slow_n,s_slow_index;uint8_t route_snapshot_active;
int DbgTx_CanPush(int k){(void)k;return 1;}void Tx_Begin(int k){(void)k;}void Tx_End(void){}
void DbgTx_CancelBulk(void){}void DbgTx_CancelLive(void){}void DbgTx_Irq(void){}
#define DBG_RX_BUF 256
#define DBG_RX_LINES 8
#define USART_SR_RXNE 1U
#define USART_SR_ORE 2U
#define USART_SR_FE 4U
#define USART_SR_NE 8U
#define USART_SR_PE 16U
typedef struct {uint32_t SR,DR;} USART_TypeDef;
USART_TypeDef uart;
struct {USART_TypeDef *USARTx;} s_usart={&uart};
volatile uint8_t s_rx[256],s_rx_idx,s_rx_head,s_rx_tail,s_rx_discard,s_rx_stop;
uint8_t s_rx_last;
uint32_t dbg_ping_count;
volatile char s_rx_lines[8][256];
uint32_t dbg_rx_bytes,dbg_rx_lines,dbg_rx_drops,dbg_rx_errors;
static uint16_t s_table_row;
static uint8_t s_table_active;
#define DBG_TARGET_MIN -50000
#define DBG_TARGET_MAX 50000
DbgItem g_dbg_tab[2]={{7,0,"",0,100,1,'G',"test","test"},{8,0,"",0,100,1,'G',"next","next"}};
PID ext_ang_pid,ext_spd_pid,lift_ang_pid,lift_spd_pid;
Motor ext_motor,lift_motor;
uint32_t s_cmd_ok,s_cmd_err;
uint16_t s_sel[44],s_def[]={7},s_sel_n,dbg_step_period_ms;
uint8_t dbg_step_on,dbg_step_phase;float dbg_step_amp;
char output[4096];int observe_on,trace_on,motion_calls,busy;
uint8_t AgvMission_OwnsActuators(void){return busy;}
float parameter=8.3f;
void Send(const char*s){strcat(output,s);}
void SendLine(const char*a,const char*b){Send(a);Send(b);Send("\n");}
void FmtF(char*b,float v){sprintf(b,"%.3f",v);}
void Hold_All(void){motion_calls++;}
int snapshot_requests;void Route_Snapshot_Start(void){snapshot_requests++;}
void AgvObserve_Enable(uint8_t v){observe_on=v;}
void VisionTrace_Enable(uint8_t v){trace_on=v;}
void Vision_Comm_Send_Response(Vision_Comm_Response v){(void)v;motion_calls++;}
const DbgItem* Find_Id(uint16_t id){return id==7?g_dbg_tab:0;}
float Get_Val(const DbgItem*it){(void)it;return parameter;}
uint8_t Put_Val(const DbgItem*it,float v){(void)it;parameter=v;return 1;}
void Dbg_Start_Ramp(int a,float b,float c){(void)a;(void)b;(void)c;motion_calls++;}
float MotorNode_Get_Angle(Motor*m){return m->Out_Angle;}
void Jog_Rel(char c,float v){(void)c;(void)v;motion_calls++;}
void Jog_Abs(char c,float v){(void)c;(void)v;motion_calls++;}
'''
main=r'''
int checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"line%d: %s output=%s\n",__LINE__,#x,output);exit(1);}}while(0)
void command(const char*s){char buf[128];strcpy(buf,s);output[0]=0;Apply(buf);}
int main(void){
 command("D 1");CHECK(!strcmp(output,"OK D\n")&&observe_on==1&&trace_on==1&&motion_calls==0);
 command("D 0");CHECK(!strcmp(output,"OK D\n")&&observe_on==0&&trace_on==0&&motion_calls==0);
 command("D");CHECK(!strcmp(output,"ERR D\n"));
 command("D 2");CHECK(!strcmp(output,"ERR D\n")&&observe_on==0);
 command("D 1 2");CHECK(!strcmp(output,"ERR D\n")&&observe_on==0);
 command("D bad");CHECK(!strcmp(output,"ERR D\n"));
 command("d 1");CHECK(!strcmp(output,"OK D\n")&&trace_on==1);
 command("P");CHECK(!strcmp(output,"ACK\n"));
 command("Q 7");CHECK(!strcmp(output,"V 7 8.300\n"));
 command("Q");CHECK(s_table_active&&!strcmp(output,"BEGIN Q 2\n"));
 command("P");CHECK(!strcmp(output,"ACK\n"));
 output[0]=0;Table_Send_Tick();CHECK(strstr(output,"#7,test,")&&!strstr(output,"OK Q")&&s_table_active);
 command("Q");CHECK(s_table_row==0&&!strcmp(output,"BEGIN Q 2\n"));
 output[0]=0;Table_Send_Tick();CHECK(strstr(output,"#7,test,")&&s_table_active);
 output[0]=0;Table_Send_Tick();CHECK(strstr(output,"#8,next,")&&strstr(output,"OK Q\n")&&!s_table_active);
 command("W 7 12.5");CHECK(!strcmp(output,"OK W\n")&&parameter==12.5f);
 command("JD 5");CHECK(motion_calls==1&&observe_on==1&&trace_on==1);
 command("H");CHECK(!strcmp(output,"OK H\n")&&motion_calls==2);
 busy=1;
 const char *blocked[]={"AL 123","JL 50","T 100","U 100","S 1 20 1000"};
 for(int i=0;i<5;i++){command(blocked[i]);CHECK(!strcmp(output,"ERR BUSY\n")&&motion_calls==2);}
 command("W 7 10");CHECK(!strcmp(output,"OK W\n")&&parameter==10);
 command("P");CHECK(!strcmp(output,"ACK\n")&&dbg_ping_count==3);
 busy=0;
 char line[256];const char *burst="P\nQ\r\nQ 7\n";
 for(const char *p=burst;*p;p++)Rx_Byte(*p);
 CHECK(dbg_rx_lines==3&&dbg_rx_drops==0);
 CHECK(Rx_Pop(line)&&!strcmp(line,"P"));CHECK(Rx_Pop(line)&&!strcmp(line,"Q"));
 CHECK(Rx_Pop(line)&&!strcmp(line,"Q 7"));CHECK(!Rx_Pop(line));
 for(int i=0;i<8;i++){Rx_Byte('P');Rx_Byte('\n');}CHECK(dbg_rx_drops==1);
 for(int i=0;i<7;i++)CHECK(Rx_Pop(line)&&!strcmp(line,"P"));CHECK(!Rx_Pop(line));
 for(int i=0;i<300;i++)Rx_Byte('A');Rx_Byte('H');Rx_Byte('\n');Rx_Byte('P');Rx_Byte('\n');
 CHECK(Rx_Pop(line)&&!strcmp(line,"P"));CHECK(!Rx_Pop(line));
 uart.SR=USART_SR_ORE;uart.DR='A';Irq();CHECK(dbg_rx_errors==1);
 Rx_Byte('H');Rx_Byte('\n');CHECK(!Rx_Pop(line)); /* Discard damaged line until delimiter. */
 uart.SR=USART_SR_RXNE;uart.DR='P';Irq();uart.DR='\n';Irq();CHECK(Rx_Pop(line)&&!strcmp(line,"P"));
 for(int i=0;i<7;i++){Rx_Byte('P');Rx_Byte('\n');}
 Rx_Byte('H');Rx_Byte('\n');CHECK(s_rx_stop&&Rx_Pop(line)&&!strcmp(line,"H"));CHECK(!Rx_Pop(line));
 printf("PASS: %d production dispatcher checks: D1/D0/bare/invalid, P/Q/W, jog and stop\n",checks);
}
'''
assert 'servo_hold_yaw' not in source[source.index('void DbgLink_Update(void)'):]
test=T/'test.c';test.write_text(stub+'\n'+function('Send_Uint')+'\n'+function('ParseF')+'\n'+function('Table_Send_Row')+'\n'+function('Table_Send_Tick')+'\n'+function('Apply')+'\n'+function('Rx_Byte')+'\n'+function('Rx_Pop')+'\n'+function('Irq')+'\n'+main,encoding='utf-8')
exe=T/'test.exe'
result=subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-misleading-indentation',str(test),'-o',str(exe)],capture_output=True,text=True,encoding='utf-8',errors='replace')
print(result.stdout,result.stderr)
if result.returncode:raise SystemExit(result.returncode)
run=subprocess.run([str(exe)],capture_output=True,text=True);print(run.stdout,run.stderr)
raise SystemExit(run.returncode)
