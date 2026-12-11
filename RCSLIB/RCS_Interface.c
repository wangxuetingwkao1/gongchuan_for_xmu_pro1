//@filename: RCS_Interface.c
//@date: 2021-9-6
//@brief: 4Pin OLED software I2C driver for the current F407 board

#include "RCS_Interface.h"
#include "codetab.h"

#define ROUTE1_GPIO                     GPIOC
#define ROUTE1_PIN                      GPIO_Pin_0
#define ROUTE2_GPIO                     GPIOC
#define ROUTE2_PIN                      GPIO_Pin_1
#define ROUTE3_GPIO                     GPIOC
#define ROUTE3_PIN                      GPIO_Pin_2
#define ROUTE4_GPIO                     GPIOC
#define ROUTE4_PIN                      GPIO_Pin_3

#define OLED_WIDTH                      128
#define OLED_PAGE_COUNT                 8

static GPIO_TypeDef *SCL_GPIO;
static GPIO_TypeDef *SDA_GPIO;
static uint16_t SCL_Pin;
static uint16_t SDA_Pin;
static uint8_t OLED_GRAM[144][8];

#define SDA_IN()                        do { SDA_GPIO->MODER &= ~(3U << (GetRCS_PINnum(SDA_Pin) * 2U)); } while (0)
#define SDA_OUT()                       do { SDA_GPIO->MODER &= ~(3U << (GetRCS_PINnum(SDA_Pin) * 2U)); SDA_GPIO->MODER |= (1U << (GetRCS_PINnum(SDA_Pin) * 2U)); } while (0)
#define IIC_SCL                         BIT_ADDR(GetRCS_GPIO_ODR_Addr(SCL_GPIO), (GetRCS_PINnum(SCL_Pin)))
#define IIC_SDA                         BIT_ADDR(GetRCS_GPIO_ODR_Addr(SDA_GPIO), (GetRCS_PINnum(SDA_Pin)))
#define READ_SDA                        BIT_ADDR(GetRCS_GPIO_IDR_Addr(SDA_GPIO), (GetRCS_PINnum(SDA_Pin)))

static void OLED_IIC_GPIO_Init_Pin(GPIO_TypeDef *gpiox, uint16_t pin);
static void OLED_IIC_Delay(void);
static void IIC_Start(void);
static void IIC_Stop(void);
static void IIC_Send_Byte(u8 txd);
static u8 IIC_Wait_Ack(void);
static void WriteCmd(u8 command);
static void OLED_Clear_Gram(uint8_t fill_data);

int RouteChoose(void)
{
    int route_num = 0;

    if (!RCS_GPIO_Read(ROUTE1_GPIO, ROUTE1_PIN)) route_num += 1;
    if (!RCS_GPIO_Read(ROUTE2_GPIO, ROUTE2_PIN)) route_num += 2;
    if (!RCS_GPIO_Read(ROUTE3_GPIO, ROUTE3_PIN)) route_num += 4;
    if (!RCS_GPIO_Read(ROUTE4_GPIO, ROUTE4_PIN)) route_num += 8;

    return route_num;
}

void Routechoose_Init(void)
{
    RCS_GPIO_Input_Init(ROUTE1_GPIO, ROUTE1_PIN);
    RCS_GPIO_Input_Init(ROUTE2_GPIO, ROUTE2_PIN);
    RCS_GPIO_Input_Init(ROUTE3_GPIO, ROUTE3_PIN);
    RCS_GPIO_Input_Init(ROUTE4_GPIO, ROUTE4_PIN);
}

void OLED_LED_Init(void)
{
    /* PB15/PB14 may be used by other peripherals on this board. */
}

void OLED_LED_Show(void)
{
    /* Reserved as a no-op to avoid pin conflicts. */
}

void OLED_Show_Route(void)
{
    int route_num;
    char str_num[5];

    route_num = RouteChoose();
    Int2Str(route_num, str_num);
    OLED_ShowStr(0, 0, str_num, 2);
}

static void OLED_IIC_GPIO_Init_Pin(GPIO_TypeDef *gpiox, uint16_t pin)
{
    GPIO_InitTypeDef gpio_init_structure;

    GPIO_StructInit(&gpio_init_structure);
    gpio_init_structure.GPIO_Pin = pin;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_OUT;
    gpio_init_structure.GPIO_OType = GPIO_OType_OD;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(gpiox, &gpio_init_structure);
}

static void OLED_IIC_Delay(void)
{
    delay_us(2);
}

static void IIC_Start(void)
{
    SDA_OUT();
    IIC_SDA = 1;
    IIC_SCL = 1;
    OLED_IIC_Delay();
    IIC_SDA = 0;
    OLED_IIC_Delay();
    IIC_SCL = 0;
}

static void IIC_Stop(void)
{
    SDA_OUT();
    IIC_SCL = 0;
    IIC_SDA = 0;
    OLED_IIC_Delay();
    IIC_SCL = 1;
    OLED_IIC_Delay();
    IIC_SDA = 1;
    OLED_IIC_Delay();
}

static u8 IIC_Wait_Ack(void)
{
    u8 err_time = 0;

    SDA_IN();
    IIC_SDA = 1;
    OLED_IIC_Delay();
    IIC_SCL = 1;
    OLED_IIC_Delay();

    while (READ_SDA)
    {
        err_time++;
        if (err_time > 250)
        {
            IIC_Stop();
            return 1;
        }
    }

    IIC_SCL = 0;
    return 0;
}

static void IIC_Send_Byte(u8 txd)
{
    u8 t;

    SDA_OUT();
    IIC_SCL = 0;
    for (t = 0; t < 8; t++)
    {
        IIC_SDA = ((txd & 0x80) != 0U);
        txd <<= 1;
        OLED_IIC_Delay();
        IIC_SCL = 1;
        OLED_IIC_Delay();
        IIC_SCL = 0;
        OLED_IIC_Delay();
    }
}

static void WriteCmd(u8 command)
{
    IIC_Start();
    IIC_Send_Byte(OLED_ADDRESS);
    IIC_Wait_Ack();
    IIC_Send_Byte(0x00);
    IIC_Wait_Ack();
    IIC_Send_Byte(command);
    IIC_Wait_Ack();
    IIC_Stop();
}

void WriteDat(u8 data)
{
    IIC_Start();
    IIC_Send_Byte(OLED_ADDRESS);
    IIC_Wait_Ack();
    IIC_Send_Byte(0x40);
    IIC_Wait_Ack();
    IIC_Send_Byte(data);
    IIC_Wait_Ack();
    IIC_Stop();
}

static void OLED_Clear_Gram(uint8_t fill_data)
{
    uint8_t x;
    uint8_t page;

    for (x = 0; x < OLED_WIDTH; x++)
    {
        for (page = 0; page < OLED_PAGE_COUNT; page++)
        {
            OLED_GRAM[x][page] = fill_data;
        }
    }
}

void OLED_Init(void)
{
    SCL_GPIO = OLED_SCL_GPIO;
    SCL_Pin = OLED_SCL_PIN;
    SDA_GPIO = OLED_SDA_GPIO;
    SDA_Pin = OLED_SDA_PIN;

    RCC_AHB1PeriphClockCmd(GetRCS_RCC_AHB1Periph_GPIO(OLED_SCL_GPIO) | GetRCS_RCC_AHB1Periph_GPIO(OLED_SDA_GPIO), ENABLE);

    /* SCL/SDA may live on different GPIO ports on this board. */
    OLED_IIC_GPIO_Init_Pin(OLED_SCL_GPIO, OLED_SCL_PIN);
    OLED_IIC_GPIO_Init_Pin(OLED_SDA_GPIO, OLED_SDA_PIN);

    IIC_SCL = 1;
    IIC_SDA = 1;

    delay_ms(100);

    WriteCmd(0xAE);
    WriteCmd(0x20);
    WriteCmd(0x10);
    WriteCmd(0xB0);
    WriteCmd(0xC8);
    WriteCmd(0x00);
    WriteCmd(0x10);
    WriteCmd(0x40);
    WriteCmd(0x81);
    WriteCmd(0xFF);
    WriteCmd(0xA1);
    WriteCmd(0xA6);
    WriteCmd(0xA8);
    WriteCmd(0x3F);
    WriteCmd(0xA4);
    WriteCmd(0xD3);
    WriteCmd(0x00);
    WriteCmd(0xD5);
    WriteCmd(0xF0);
    WriteCmd(0xD9);
    WriteCmd(0x22);
    WriteCmd(0xDA);
    WriteCmd(0x12);
    WriteCmd(0xDB);
    WriteCmd(0x20);
    WriteCmd(0x8D);
    WriteCmd(0x14);
    WriteCmd(0xAF);

    OLED_Clear_Gram(0x00);
    OLED_CLS();
}

void OLED_ON(void)
{
    WriteCmd(0x8D);
    WriteCmd(0x14);
    WriteCmd(0xAF);
}

void OLED_SetPos(unsigned char x, unsigned char y)
{
    WriteCmd(0xB0 + y);
    WriteCmd(((x & 0xF0) >> 4) | 0x10);
    WriteCmd((x & 0x0F) | 0x01);
}

void OLED_Fill(unsigned char fill_Data)
{
    unsigned char page;
    unsigned char column;

    OLED_Clear_Gram(fill_Data);

    for (page = 0; page < OLED_PAGE_COUNT; page++)
    {
        WriteCmd(0xB0 + page);
        WriteCmd(0x00);
        WriteCmd(0x10);
        for (column = 0; column < OLED_WIDTH; column++)
        {
            WriteDat(fill_Data);
        }
    }
}

void OLED_CLS(void)
{
    OLED_Fill(0x00);
}

void OLED_OFF(void)
{
    WriteCmd(0x8D);
    WriteCmd(0x10);
    WriteCmd(0xAE);
}

void OLED_DrowPoint(unsigned char x, unsigned char y, uint8_t drow)
{
    uint8_t page;
    uint8_t bit_index;
    uint8_t bit_mask;

    if (x >= OLED_WIDTH || y >= 64U)
    {
        return;
    }

    page = y / 8U;
    bit_index = y % 8U;
    bit_mask = (uint8_t)(0x01U << bit_index);

    if (drow)
    {
        OLED_GRAM[x][page] &= (uint8_t)(~bit_mask);
    }
    else
    {
        OLED_GRAM[x][page] |= bit_mask;
    }

    OLED_SetPos(x, page);
    WriteDat(OLED_GRAM[x][page]);
}

void OLED_ShowStr(unsigned char x, unsigned char y, char ch[], unsigned char TextSize)
{
    unsigned char c;
    unsigned char i;
    unsigned char j = 0;

    if (TextSize == 1)
    {
        while (ch[j] != '\0')
        {
            c = (unsigned char)(ch[j] - 32);
            if (x > 126)
            {
                x = 0;
                y++;
            }
            OLED_SetPos(x, y);
            for (i = 0; i < 6; i++)
            {
                WriteDat(F6x8[c][i]);
            }
            x += 6;
            j++;
        }
    }
    else if (TextSize == 2)
    {
        while (ch[j] != '\0')
        {
            c = (unsigned char)(ch[j] - 32);
            if (x > 120)
            {
                x = 0;
                y++;
            }
            OLED_SetPos(x, y);
            for (i = 0; i < 8; i++)
            {
                WriteDat(F8X16[c * 16 + i]);
            }
            OLED_SetPos(x, y + 1);
            for (i = 0; i < 8; i++)
            {
                WriteDat(F8X16[c * 16 + i + 8]);
            }
            x += 8;
            j++;
        }
    }
}
