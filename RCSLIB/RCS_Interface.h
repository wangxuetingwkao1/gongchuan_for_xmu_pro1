#ifndef _RCS_INTERFACE_H_
#define _RCS_INTERFACE_H_

#include "rcs.h"

#define OLED_ADDRESS    0x78

/*
OLED display interface
 */
#ifdef OLED_6PIN

#define OLED_GPIO                       GPIOA

#define OLED_DC_PIN                     GPIO_Pin_3
#define OLED_RST_PIN                    GPIO_Pin_4
#define OLED_SDA_PIN                    GPIO_Pin_5
#define OLED_SCL_PIN                    GPIO_Pin_6

#define OLED_DC_L                       GPIO_ResetBits(OLED_GPIO, OLED_DC_PIN)
#define OLED_DC_H                       GPIO_SetBits(OLED_GPIO, OLED_DC_PIN)
#define OLED_RST_L                      GPIO_ResetBits(OLED_GPIO, OLED_RST_PIN)
#define OLED_RST_H                      GPIO_SetBits(OLED_GPIO, OLED_RST_PIN)
#define OLED_SDA_L                      GPIO_ResetBits(OLED_GPIO, OLED_SDA_PIN)
#define OLED_SDA_H                      GPIO_SetBits(OLED_GPIO, OLED_SDA_PIN)
#define OLED_SCL_L                      GPIO_ResetBits(OLED_GPIO, OLED_SCL_PIN)
#define OLED_SCL_H                      GPIO_SetBits(OLED_GPIO, OLED_SCL_PIN)

#endif

#ifdef OLED_7PIN

#define OLED_GPIO                       GPIOG

#define OLED_CS_PIN                     GPIO_Pin_3
#define OLED_CS_Clr()                   GPIO_ResetBits(OLED_GPIO, OLED_CS_PIN)
#define OLED_CS_Set()                   GPIO_SetBits(OLED_GPIO, OLED_CS_PIN)

#define OLED_DC_PIN                     GPIO_Pin_4
#define OLED_DC_Clr()                   GPIO_ResetBits(OLED_GPIO, OLED_DC_PIN)
#define OLED_DC_Set()                   GPIO_SetBits(OLED_GPIO, OLED_DC_PIN)

#define OLED_RST_PIN                    GPIO_Pin_5
#define OLED_RST_Clr()                  GPIO_ResetBits(OLED_GPIO, OLED_RST_PIN)
#define OLED_RST_Set()                  GPIO_SetBits(OLED_GPIO, OLED_RST_PIN)

#define OLED_SDIN_PIN                   GPIO_Pin_6
#define OLED_SDIN_Clr()                 GPIO_ResetBits(OLED_GPIO, OLED_SDIN_PIN)
#define OLED_SDIN_Set()                 GPIO_SetBits(OLED_GPIO, OLED_SDIN_PIN)

#define OLED_SCLK_PIN                   GPIO_Pin_7
#define OLED_SCLK_Clr()                 GPIO_ResetBits(OLED_GPIO, OLED_SCLK_PIN)
#define OLED_SCLK_Set()                 GPIO_SetBits(OLED_GPIO, OLED_SCLK_PIN)

#define OLED_CMD                        0
#define OLED_DATA                       1

#endif

#ifdef OLED_4PIN

/*
 * OLED(I2C) connector P22:
 * pin1 -> V_I2C
 * pin2 -> DGND
 * pin3 -> PA8 (SCL)
 * pin4 -> PC9 (SDA)
 */
#define OLED_SCL_GPIO                   GPIOA
#define OLED_SCL_PIN                    GPIO_Pin_8
#define OLED_SDA_GPIO                   GPIOC
#define OLED_SDA_PIN                    GPIO_Pin_9

#endif

int RouteChoose(void);
void Routechoose_Init(void);
void OLED_LED_Init(void);
void OLED_LED_Show(void);
void OLED_Show_Route(void);

void OLED_Init(void);
void OLED_SetPos(unsigned char x, unsigned char y);
void OLED_Fill(unsigned char fill_Data);
void OLED_CLS(void);
void OLED_ON(void);
void OLED_OFF(void);
void OLED_DrowPoint(unsigned char x, unsigned char y, uint8_t drow);
void OLED_ShowStr(unsigned char x, unsigned char y, char ch[], unsigned char TextSize);
void WriteDat(u8 data);

#endif
