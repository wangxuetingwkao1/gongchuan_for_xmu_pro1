#include "SSD1309_OLED.h"
#include "RCS_ASCII.h"

/* 命令/数据控制位 */
#define SSD1309_OLED_CMD               0U
#define SSD1309_OLED_DATA              1U
/* 兼容部分模块改地址焊接后的 0x7A 地址 */
#define SSD1309_OLED_ALT_I2C_ADDR      0x7AU

/* 软件 I2C 拉高/拉低宏 */
#define SSD1309_OLED_SCL_LOW()         GPIO_ResetBits(SSD1309_OLED_SCL_GPIO, SSD1309_OLED_SCL_PIN)
#define SSD1309_OLED_SCL_HIGH()        GPIO_SetBits(SSD1309_OLED_SCL_GPIO, SSD1309_OLED_SCL_PIN)
#define SSD1309_OLED_SDA_LOW()         GPIO_ResetBits(SSD1309_OLED_SDA_GPIO, SSD1309_OLED_SDA_PIN)
#define SSD1309_OLED_SDA_HIGH()        GPIO_SetBits(SSD1309_OLED_SDA_GPIO, SSD1309_OLED_SDA_PIN)

/* 屏幕显存缓存: 128 列 x 8 页 */
static uint8_t ssd1309_oled_gram[SSD1309_OLED_WIDTH][SSD1309_OLED_PAGE_COUNT];

static void SSD1309_OLED_GPIO_Init(void);
static void SSD1309_OLED_IIC_Delay(void);
static void SSD1309_OLED_IIC_Start(void);
static void SSD1309_OLED_IIC_Stop(void);
static void SSD1309_OLED_IIC_WaitAck(void);
static void SSD1309_OLED_IIC_SendByte(uint8_t data);
static void SSD1309_OLED_WriteByte(uint8_t data, uint8_t mode);
static void SSD1309_OLED_WriteByteToAddr(uint8_t address, uint8_t data, uint8_t mode);
static void SSD1309_OLED_WriteCommand(uint8_t command);
static void SSD1309_OLED_ClearGram(uint8_t fill_data);
static void SSD1309_OLED_PutCharToGram(uint8_t x, uint8_t page, char ch, uint8_t font_size);

static void SSD1309_OLED_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio_init;

    /* PA8 和 PC9 分别作为 SCL/SDA 的软件 I2C 开漏输出 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOC, ENABLE);

    GPIO_StructInit(&gpio_init);
    gpio_init.GPIO_Mode = GPIO_Mode_OUT;
    gpio_init.GPIO_OType = GPIO_OType_OD;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init.GPIO_PuPd = GPIO_PuPd_UP;

    gpio_init.GPIO_Pin = SSD1309_OLED_SCL_PIN;
    GPIO_Init(SSD1309_OLED_SCL_GPIO, &gpio_init);

    gpio_init.GPIO_Pin = SSD1309_OLED_SDA_PIN;
    GPIO_Init(SSD1309_OLED_SDA_GPIO, &gpio_init);

    SSD1309_OLED_SCL_HIGH();
    SSD1309_OLED_SDA_HIGH();
}

static void SSD1309_OLED_IIC_Delay(void)
{
    volatile uint16_t delay_cnt;

    /* 通过简单空转形成 I2C 时序延时 */
    for (delay_cnt = 0; delay_cnt < 80U; delay_cnt++)
    {
        __NOP();
    }
}

static void SSD1309_OLED_IIC_Start(void)
{
    /* I2C 起始条件: SDA 先拉低，再拉低 SCL */
    SSD1309_OLED_SDA_HIGH();
    SSD1309_OLED_SCL_HIGH();
    SSD1309_OLED_IIC_Delay();
    SSD1309_OLED_SDA_LOW();
    SSD1309_OLED_IIC_Delay();
    SSD1309_OLED_SCL_LOW();
    SSD1309_OLED_IIC_Delay();
}

static void SSD1309_OLED_IIC_Stop(void)
{
    /* I2C 停止条件: SCL 拉高后释放 SDA */
    SSD1309_OLED_SDA_LOW();
    SSD1309_OLED_SCL_HIGH();
    SSD1309_OLED_IIC_Delay();
    SSD1309_OLED_SDA_HIGH();
    SSD1309_OLED_IIC_Delay();
}

static void SSD1309_OLED_IIC_WaitAck(void)
{
    /* 按厂家例程处理 ACK，这里只补一个时钟周期，不读回 SDA 电平 */
    SSD1309_OLED_SDA_HIGH();
    SSD1309_OLED_IIC_Delay();
    SSD1309_OLED_SCL_HIGH();
    SSD1309_OLED_IIC_Delay();
    SSD1309_OLED_SCL_LOW();
    SSD1309_OLED_IIC_Delay();
}

static void SSD1309_OLED_IIC_SendByte(uint8_t data)
{
    uint8_t bit_idx;

    /* 按高位在前的顺序发送 8 位数据 */
    for (bit_idx = 0U; bit_idx < 8U; bit_idx++)
    {
        if ((data & 0x80U) != 0U)
        {
            SSD1309_OLED_SDA_HIGH();
        }
        else
        {
            SSD1309_OLED_SDA_LOW();
        }

        SSD1309_OLED_IIC_Delay();
        SSD1309_OLED_SCL_HIGH();
        SSD1309_OLED_IIC_Delay();
        SSD1309_OLED_SCL_LOW();
        SSD1309_OLED_IIC_Delay();
        data <<= 1;
    }
}

static void SSD1309_OLED_WriteByteToAddr(uint8_t address, uint8_t data, uint8_t mode)
{
    /* 一次完整写传输: 设备地址 + 控制字节 + 数据/命令 */
    SSD1309_OLED_IIC_Start();
    SSD1309_OLED_IIC_SendByte(address);
    SSD1309_OLED_IIC_WaitAck();
    SSD1309_OLED_IIC_SendByte((mode == SSD1309_OLED_DATA) ? 0x40U : 0x00U);
    SSD1309_OLED_IIC_WaitAck();
    SSD1309_OLED_IIC_SendByte(data);
    SSD1309_OLED_IIC_WaitAck();
    SSD1309_OLED_IIC_Stop();
}

static void SSD1309_OLED_WriteByte(uint8_t data, uint8_t mode)
{
    /* 同时兼容 0x78 和 0x7A 两种常见模块地址 */
    SSD1309_OLED_WriteByteToAddr(SSD1309_OLED_I2C_ADDR, data, mode);
    SSD1309_OLED_WriteByteToAddr(SSD1309_OLED_ALT_I2C_ADDR, data, mode);
}

static void SSD1309_OLED_WriteCommand(uint8_t command)
{
    SSD1309_OLED_WriteByte(command, SSD1309_OLED_CMD);
}

static void SSD1309_OLED_ClearGram(uint8_t fill_data)
{
    uint8_t x;
    uint8_t page;

    /* 先改内存中的显存缓存，再统一刷新到屏幕 */
    for (x = 0U; x < SSD1309_OLED_WIDTH; x++)
    {
        for (page = 0U; page < SSD1309_OLED_PAGE_COUNT; page++)
        {
            ssd1309_oled_gram[x][page] = fill_data;
        }
    }
}

static void SSD1309_OLED_PutCharToGram(uint8_t x, uint8_t page, char ch, uint8_t font_size)
{
    uint8_t index;
    uint8_t i;

    /* 只支持常用 ASCII 可显示字符，其余字符按空格处理 */
    if ((ch < ' ') || (ch > '~'))
    {
        ch = ' ';
    }

    index = (uint8_t)(ch - ' ');

    if (font_size == SSD1309_OLED_FONT_6X8)
    {
        /* 6x8 字符只占 1 页 */
        if (page >= SSD1309_OLED_PAGE_COUNT)
        {
            return;
        }

        for (i = 0U; i < 6U; i++)
        {
            if ((x + i) >= SSD1309_OLED_WIDTH)
            {
                break;
            }
            ssd1309_oled_gram[x + i][page] = F6x8[index][i];
        }
    }
    else if (font_size == SSD1309_OLED_FONT_8X16)
    {
        /* 8x16 字符跨 2 页显示 */
        if ((page + 1U) >= SSD1309_OLED_PAGE_COUNT)
        {
            return;
        }

        for (i = 0U; i < 8U; i++)
        {
            if ((x + i) >= SSD1309_OLED_WIDTH)
            {
                break;
            }
            ssd1309_oled_gram[x + i][page] = F8X16[index * 16U + i];
            ssd1309_oled_gram[x + i][page + 1U] = F8X16[index * 16U + i + 8U];
        }
    }
}

void SSD1309_OLED_Init(void)
{
    SSD1309_OLED_GPIO_Init();

    delay_ms(100);

    /* SSD1309 初始化序列，按厂家给的 I2C 例程移植 */
    SSD1309_OLED_WriteCommand(0xFD);
    SSD1309_OLED_WriteCommand(0x12);
    SSD1309_OLED_WriteCommand(0xAE);
    SSD1309_OLED_WriteCommand(0xD5);
    SSD1309_OLED_WriteCommand(0xA0);
    SSD1309_OLED_WriteCommand(0xA8);
    SSD1309_OLED_WriteCommand(0x3F);
    SSD1309_OLED_WriteCommand(0xD3);
    SSD1309_OLED_WriteCommand(0x00);
    SSD1309_OLED_WriteCommand(0x40);
    SSD1309_OLED_WriteCommand(0xA1);
    SSD1309_OLED_WriteCommand(0xC8);
    SSD1309_OLED_WriteCommand(0xDA);
    SSD1309_OLED_WriteCommand(0x12);
    SSD1309_OLED_WriteCommand(0x81);
    SSD1309_OLED_WriteCommand(0x7F);
    SSD1309_OLED_WriteCommand(0xD9);
    SSD1309_OLED_WriteCommand(0x82);
    SSD1309_OLED_WriteCommand(0xDB);
    SSD1309_OLED_WriteCommand(0x34);
    SSD1309_OLED_WriteCommand(0xA4);
    SSD1309_OLED_WriteCommand(0xA6);

    SSD1309_OLED_ClearGram(0x00U);
    SSD1309_OLED_Refresh();

    /* 最后开显示 */
    SSD1309_OLED_WriteCommand(0xAF);
}

void SSD1309_OLED_DisplayOn(void)
{
    SSD1309_OLED_WriteCommand(0x8D);
    SSD1309_OLED_WriteCommand(0x14);
    SSD1309_OLED_WriteCommand(0xAF);
}

void SSD1309_OLED_DisplayOff(void)
{
    SSD1309_OLED_WriteCommand(0x8D);
    SSD1309_OLED_WriteCommand(0x10);
    SSD1309_OLED_WriteCommand(0xAE);
}

void SSD1309_OLED_Refresh(void)
{
    uint8_t page;
    uint8_t column;

    /* 逐页刷新整屏数据 */
    for (page = 0U; page < SSD1309_OLED_PAGE_COUNT; page++)
    {
        SSD1309_OLED_WriteCommand((uint8_t)(0xB0U + page));
        SSD1309_OLED_WriteCommand(0x00);
        SSD1309_OLED_WriteCommand(0x10);

        /* 先尝试常见的 0x78 地址 */
        SSD1309_OLED_IIC_Start();
        SSD1309_OLED_IIC_SendByte(SSD1309_OLED_I2C_ADDR);
        SSD1309_OLED_IIC_WaitAck();
        SSD1309_OLED_IIC_SendByte(0x40);
        SSD1309_OLED_IIC_WaitAck();
        for (column = 0U; column < SSD1309_OLED_WIDTH; column++)
        {
            SSD1309_OLED_IIC_SendByte(ssd1309_oled_gram[column][page]);
            SSD1309_OLED_IIC_WaitAck();
        }
        SSD1309_OLED_IIC_Stop();

        /* 再补发一次到 0x7A，兼容不同模块焊接配置 */
        SSD1309_OLED_IIC_Start();
        SSD1309_OLED_IIC_SendByte(SSD1309_OLED_ALT_I2C_ADDR);
        SSD1309_OLED_IIC_WaitAck();
        SSD1309_OLED_IIC_SendByte(0x40);
        SSD1309_OLED_IIC_WaitAck();
        for (column = 0U; column < SSD1309_OLED_WIDTH; column++)
        {
            SSD1309_OLED_IIC_SendByte(ssd1309_oled_gram[column][page]);
            SSD1309_OLED_IIC_WaitAck();
        }
        SSD1309_OLED_IIC_Stop();
    }
}

void SSD1309_OLED_Fill(uint8_t fill_data)
{
    SSD1309_OLED_ClearGram(fill_data);
    SSD1309_OLED_Refresh();
}

void SSD1309_OLED_Clear(void)
{
    SSD1309_OLED_Fill(0x00U);
}

void SSD1309_OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t is_on)
{
    uint8_t page;
    uint8_t bit_mask;

    /* SSD1309 一页对应垂直方向 8 个像素点 */
    if ((x >= SSD1309_OLED_WIDTH) || (y >= SSD1309_OLED_HEIGHT))
    {
        return;
    }

    page = (uint8_t)(y / 8U);
    bit_mask = (uint8_t)(1U << (y % 8U));

    if (is_on != 0U)
    {
        ssd1309_oled_gram[x][page] |= bit_mask;
    }
    else
    {
        ssd1309_oled_gram[x][page] &= (uint8_t)(~bit_mask);
    }
}

void SSD1309_OLED_ShowChar(uint8_t x, uint8_t page, char ch, uint8_t font_size)
{
    SSD1309_OLED_PutCharToGram(x, page, ch, font_size);
}

void SSD1309_OLED_ShowString(uint8_t x, uint8_t page, const char *str, uint8_t font_size)
{
    uint8_t step_x;
    uint8_t step_page;

    /* 根据字库大小计算横向步进和跨页数量 */
    if (str == 0)
    {
        return;
    }

    if (font_size == SSD1309_OLED_FONT_8X16)
    {
        step_x = 8U;
        step_page = 2U;
    }
    else
    {
        step_x = 6U;
        step_page = 1U;
        font_size = SSD1309_OLED_FONT_6X8;
    }

    while (*str != '\0')
    {
        /* 到达行尾后自动换到下一页继续显示 */
        if ((x + step_x) > SSD1309_OLED_WIDTH)
        {
            x = 0U;
            page = (uint8_t)(page + step_page);
        }

        if ((page >= SSD1309_OLED_PAGE_COUNT) ||
            ((font_size == SSD1309_OLED_FONT_8X16) && ((page + 1U) >= SSD1309_OLED_PAGE_COUNT)))
        {
            break;
        }

        SSD1309_OLED_PutCharToGram(x, page, *str, font_size);
        x = (uint8_t)(x + step_x);
        str++;
    }

    SSD1309_OLED_Refresh();
}

void SSD1309_OLED_ClearBuffer(uint8_t fill_data)
{
    SSD1309_OLED_ClearGram(fill_data);
}

void SSD1309_OLED_ShowStringBuffer(uint8_t x, uint8_t page, const char *str, uint8_t font_size)
{
    uint8_t step_x;
    uint8_t step_page;

    if (str == 0)
    {
        return;
    }

    if (font_size == SSD1309_OLED_FONT_8X16)
    {
        step_x = 8U;
        step_page = 2U;
    }
    else
    {
        step_x = 6U;
        step_page = 1U;
        font_size = SSD1309_OLED_FONT_6X8;
    }

    while (*str != '\0')
    {
        if ((x + step_x) > SSD1309_OLED_WIDTH)
        {
            x = 0U;
            page = (uint8_t)(page + step_page);
        }

        if ((page >= SSD1309_OLED_PAGE_COUNT) ||
            ((font_size == SSD1309_OLED_FONT_8X16) && ((page + 1U) >= SSD1309_OLED_PAGE_COUNT)))
        {
            break;
        }

        SSD1309_OLED_PutCharToGram(x, page, *str, font_size);
        x = (uint8_t)(x + step_x);
        str++;
    }
}
void SSD1309_OLED_Final(void)
{
    /* 简单上电测试页面，可按需替换成正式显示内容 */
    SSD1309_OLED_Clear();
    SSD1309_OLED_ShowString(0, 0, "123+321+213+231", SSD1309_OLED_FONT_8X16);
}
	
