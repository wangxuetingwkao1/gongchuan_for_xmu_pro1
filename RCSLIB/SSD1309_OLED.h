#ifndef _SSD1309_OLED_H_
#define _SSD1309_OLED_H_

#include "rcs.h"

/*
 * 2.42 �� 4Pin I2C OLED ����
 * ����оƬ: SSD1309
 * ���� MCU: STM32F407VET6
 * ���߶���:
 *   SCL -> PA8
 *   SDA -> PC9
 */

/* OLED I2C ��ַ����Ļ���� */
#define SSD1309_OLED_I2C_ADDR          0x78
#define SSD1309_OLED_WIDTH             128U
#define SSD1309_OLED_HEIGHT            64U
#define SSD1309_OLED_PAGE_COUNT        8U

/* ���� I2C ���Ŷ��� */
#define SSD1309_OLED_SCL_GPIO          GPIOA
#define SSD1309_OLED_SCL_PIN           GPIO_Pin_8
#define SSD1309_OLED_SDA_GPIO          GPIOC
#define SSD1309_OLED_SDA_PIN           GPIO_Pin_9

/* ֧�ֵ��ֿ��� */
#define SSD1309_OLED_FONT_6X8          1U
#define SSD1309_OLED_FONT_8X16         2U

/* ��ʼ�� OLED ����ɻ������� */
void SSD1309_OLED_Init(void);
/* ����ʾ��� */
void SSD1309_OLED_DisplayOn(void);
/* �ر���ʾ��� */
void SSD1309_OLED_DisplayOff(void);
/* ���� */
void SSD1309_OLED_Clear(void);
/* ȫ�����ָ������ */
void SSD1309_OLED_Fill(uint8_t fill_data);
/* ���Դ�����ˢ�µ���Ļ */
void SSD1309_OLED_Refresh(void);
/* ���Ƶ������ص� */
void SSD1309_OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t is_on);
/* ��ָ��ҳ��ʾ�����ַ� */
void SSD1309_OLED_ShowChar(uint8_t x, uint8_t page, char ch, uint8_t font_size);
/* ��ָ��ҳ��ʾ�ַ��� */
void SSD1309_OLED_ShowString(uint8_t x, uint8_t page, const char *str, uint8_t font_size);
/* ֻ����Դ滺��(��ˢ�µ���Ļ) */
void SSD1309_OLED_ClearBuffer(uint8_t fill_data);
/* ֻд�Դ滺��(��ˢ�µ���Ļ) */
void SSD1309_OLED_ShowStringBuffer(uint8_t x, uint8_t page, const char *str, uint8_t font_size);
/* ������ļ���ʾ���Խӿ� */
void SSD1309_OLED_Final(void);
#endif
