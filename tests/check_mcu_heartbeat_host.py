"""Compile the production heartbeat/boot journal with a RAM Flash model; no hardware IO."""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
temp = Path(tempfile.mkdtemp(prefix='agv-heartbeat-host-'))
source = (root / 'USER/mcu_heartbeat.c').read_text(encoding='utf-8')
source = source.replace('return *(const volatile uint32_t *)address;', 'return TestFlash_Read(address);')
(temp / 'mcu_heartbeat.c').write_text(source, encoding='utf-8')
shutil.copy2(root / 'USER/mcu_heartbeat.h', temp)
(temp / 'vision_comm.h').write_text('''#include <stdint.h>
uint8_t Vision_Comm_Send_Command(uint8_t, const uint8_t[6]);
''')
(temp / 'rcs.h').write_text('''#include <stdint.h>
uint32_t RTOS_Get_RealTime_Us(void);
uint32_t TestFlash_Read(uint32_t);
''')
(temp / 'stm32f4xx_flash.h').write_text('''#include <stdint.h>
#define FLASH_Sector_6 6
#define FLASH_Sector_7 7
#define VoltageRange_3 3
#define FLASH_COMPLETE 0
#define FLASH_FLAG_EOP 1
#define FLASH_FLAG_OPERR 2
#define FLASH_FLAG_WRPERR 4
#define FLASH_FLAG_PGAERR 8
#define FLASH_FLAG_PGPERR 16
#define FLASH_FLAG_PGSERR 32
void FLASH_Unlock(void);void FLASH_Lock(void);void FLASH_ClearFlag(uint32_t);
int FLASH_ProgramWord(uint32_t,uint32_t);int FLASH_EraseSector(uint32_t,uint32_t);
''')
(temp / 'test.c').write_text(r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mcu_heartbeat.c"
static uint32_t flash[0x40000/4], now_us=1000000U;
static int unlocked,fail_write=-1,write_count,erase_fail,erase_count,queue_ok=1,checks;
static uint8_t last_frame[10];
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
uint32_t TestFlash_Read(uint32_t a){if(a<0x08040000 || a>=0x08080000 || a%4)abort();return flash[(a-0x08040000)/4];}
uint32_t RTOS_Get_RealTime_Us(void){return now_us;}
void FLASH_Unlock(void){unlocked=1;}
void FLASH_Lock(void){unlocked=0;}
void FLASH_ClearFlag(uint32_t x){(void)x;}
int FLASH_ProgramWord(uint32_t a,uint32_t v){
 if(!unlocked){abort();}
 if(fail_write>=0 && write_count++==fail_write)return 1;
 uint32_t *p=flash+(a-0x08040000)/4;if((*p&v)!=v)return 1;*p&=v;return 0;
}
int FLASH_EraseSector(uint32_t s,uint32_t v){
 (void)v;if(!unlocked || (s!=6 && s!=7))abort();erase_count++;
 if(erase_fail){return 1;}
 memset(flash+(s-6)*0x20000/4,0xff,0x20000);return 0;
}
uint8_t Vision_Comm_Send_Command(uint8_t code,const uint8_t payload[6]){
 if(!queue_ok){return 0;}
 last_frame[0]=0x39;last_frame[1]=code;memcpy(last_frame+2,payload,6);
 uint8_t x=code;for(int i=0;i<6;i++)x^=payload[i];last_frame[8]=x;last_frame[9]=0xff;return 1;
}
static void fresh_flash(void){memset(flash,0xff,sizeof(flash));fail_write=-1;write_count=erase_fail=erase_count=0;}
static void record(int bank,int i,uint32_t serial){
 uint32_t *p=flash+bank*0x20000/4+i*3;p[0]=serial;p[1]=~serial;p[2]=BOOT_RECORD_MAGIC;
}
int main(void){
 fresh_flash();McuHeartbeat_Init();CHECK(mcu_boot_id==1&&!mcu_boot_error&&!unlocked);
 McuHeartbeat_Init();CHECK(mcu_boot_id==2);McuHeartbeat_Init();CHECK(mcu_boot_id==3);
 CHECK(!erase_count); /* Normal boot appends; it does not erase every time. */
 for(int cut=0;cut<3;cut++){
  fresh_flash();McuHeartbeat_Init();fail_write=cut;write_count=0;McuHeartbeat_Init();CHECK(mcu_boot_error&&mcu_boot_id==0);
  fail_write=-1;McuHeartbeat_Init();CHECK(mcu_boot_id==2&&!mcu_boot_error&&!unlocked);
 }
 fresh_flash();record(0,0,65534);McuHeartbeat_Init();CHECK(mcu_boot_id==65535);
 McuHeartbeat_Init();CHECK(mcu_boot_id==1);McuHeartbeat_Init();CHECK(mcu_boot_id==2);
 int n=BOOT_BANK_BYTES/BOOT_RECORD_BYTES;
 fresh_flash();for(int i=0;i<n;i++)record(0,i,(uint32_t)i+1);
 McuHeartbeat_Init();CHECK(mcu_boot_id==(uint32_t)n+1 && erase_count==1);
 CHECK(TestFlash_Read(0x08040000)==1); /* Original bank survives new-bank commit. */
 fresh_flash();for(int i=0;i<n;i++){record(0,i,(uint32_t)i+1);record(1,i,(uint32_t)n+i+1);}
 erase_fail=1;McuHeartbeat_Init();CHECK(mcu_boot_error&&TestFlash_Read(0x08060000)==(uint32_t)n+1);
 erase_fail=0;McuHeartbeat_Init();CHECK(mcu_boot_id==(uint32_t)(2*n+1) && !mcu_boot_error);
 CHECK(TestFlash_Read(0x08040000)==(uint32_t)2*n+1);

 fresh_flash();McuHeartbeat_Init();McuHeartbeat_Update(MCU_INIT);
 CHECK(mcu_heartbeat_sequence==1&&mcu_heartbeat_tx_count==1&&last_frame[3]==MCU_INIT);
 McuHeartbeat_Update(MCU_READY);CHECK(mcu_heartbeat_sequence==1);
 now_us+=499999;McuHeartbeat_Update(MCU_READY);CHECK(mcu_heartbeat_sequence==1);
 now_us++;McuHeartbeat_Update(MCU_READY);CHECK(mcu_heartbeat_sequence==2&&last_frame[3]==MCU_READY);
 now_us+=500000;McuHeartbeat_Update(MCU_BUSY);CHECK(mcu_heartbeat_sequence==3&&last_frame[3]==MCU_BUSY);
 mcu_boot_id=0x1234;mcu_heartbeat_sequence=1;now_us+=500000;McuHeartbeat_Update(MCU_READY);
 uint8_t golden[10]={0x39,0x25,1,1,0x34,0x12,1,0,2,0xff};CHECK(!memcmp(last_frame,golden,10));
 mcu_heartbeat_sequence=65535;now_us+=500000;McuHeartbeat_Update(MCU_FAULT);
 CHECK(mcu_heartbeat_sequence==0&&last_frame[6]==0xff&&last_frame[7]==0xff);
 queue_ok=0;now_us+=500000;McuHeartbeat_Update(MCU_BUSY);CHECK(mcu_heartbeat_sequence==0);
 queue_ok=1;McuHeartbeat_Update(MCU_BUSY);CHECK(mcu_heartbeat_sequence==1&&last_frame[6]==0&&last_frame[7]==0);
 uint32_t previous_seq=mcu_heartbeat_sequence,previous_boot=mcu_boot_id;
 CHECK(McuHeartbeat_SendNow(MCU_BUSY));CHECK(mcu_heartbeat_sequence==(previous_seq+1)%65536&&mcu_boot_id==previous_boot);
 mcu_boot_id=0;CHECK(!McuHeartbeat_SendNow(MCU_READY));mcu_boot_id=previous_boot;
 now_us+=500000;McuHeartbeat_Update(99);CHECK(last_frame[3]==MCU_FAULT);
 heartbeat_last_us=0xffff0000;heartbeat_sent=1;now_us=heartbeat_last_us+500000U;
 uint32_t before=mcu_heartbeat_tx_count;McuHeartbeat_Update(MCU_BUSY);CHECK(mcu_heartbeat_tx_count==before+1);
 printf("PASS: %d heartbeat/journal checks (power cuts, bank rotation, golden frame, queue failure, wraps)\n",checks);
 return 0;
}
''', encoding='utf-8')
exe = temp / 'heartbeat.exe'
subprocess.run([shutil.which('gcc') or 'gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                str(temp / 'test.c'), '-o', str(exe)], check=True)
subprocess.run([str(exe)], check=True)
