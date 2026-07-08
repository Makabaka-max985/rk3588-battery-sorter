#include "oled.h"
#include "oledfont.h"
#include <string.h>
#include <stdio.h>

// 延时函数（微秒级）
void I2C_delay(void) {
    for(uint8_t i = 0; i < 10; i++);
}

// I2C起始信号
void I2C_Start(void) {
    OLED_SDA_Set();
    OLED_SCL_Set();
    I2C_delay();
    OLED_SDA_Clr();
    I2C_delay();
    OLED_SCL_Clr();
    I2C_delay();
}

// I2C停止信号
void I2C_Stop(void) {
    OLED_SDA_Clr();
    OLED_SCL_Set();
    I2C_delay();
    OLED_SDA_Set();
    I2C_delay();
}

// I2C等待应答
void I2C_WaitAck(void) {
    OLED_SDA_Set();
    I2C_delay();
    OLED_SCL_Set();
    I2C_delay();
    OLED_SCL_Clr();
    I2C_delay();
}

// I2C发送一个字节
void I2C_SendByte(u8 dat) {
    for(u8 i = 0; i < 8; i++) {
        if(dat & 0x80) {
            OLED_SDA_Set();
        } else {
            OLED_SDA_Clr();
        }
        I2C_delay();
        OLED_SCL_Set();
        I2C_delay();
        OLED_SCL_Clr();
        I2C_delay();
        dat <<= 1;
    }
}

// 向OLED写入一个字节
void OLED_WR_Byte(u8 dat, u8 cmd) {
    I2C_Start();
    I2C_SendByte(OLED_I2C_ADDRESS);
    I2C_WaitAck();

    if(cmd) {
        I2C_SendByte(0x40);  // 写数据
    } else {
        I2C_SendByte(0x00);  // 写命令
    }
    I2C_WaitAck();

    I2C_SendByte(dat);
    I2C_WaitAck();
    I2C_Stop();
}

// 设置坐标
void OLED_Set_Pos(u8 x, u8 y) {
    OLED_WR_Byte(0xb0 + y, OLED_CMD);
    OLED_WR_Byte(((x & 0xf0) >> 4) | 0x10, OLED_CMD);
    OLED_WR_Byte((x & 0x0f), OLED_CMD);
}

// 开启OLED显示
void OLED_Display_On(void) {
    OLED_WR_Byte(0X8D, OLED_CMD);
    OLED_WR_Byte(0X14, OLED_CMD);
    OLED_WR_Byte(0XAF, OLED_CMD);
}

// 关闭OLED显示
void OLED_Display_Off(void) {
    OLED_WR_Byte(0X8D, OLED_CMD);
    OLED_WR_Byte(0X10, OLED_CMD);
    OLED_WR_Byte(0XAE, OLED_CMD);
}

// 清屏
void OLED_Clear(void) {
    u8 i, n;
    for(i = 0; i < 8; i++) {
        OLED_WR_Byte(0xb0 + i, OLED_CMD);
        OLED_WR_Byte(0x00, OLED_CMD);
        OLED_WR_Byte(0x10, OLED_CMD);
        for(n = 0; n < 128; n++) {
            OLED_WR_Byte(0, OLED_DATA);
        }
    }
}

// 显示一个字符
void OLED_ShowChar(u8 x, u8 y, u8 chr) {
    unsigned char c = 0, i = 0;
    c = chr - ' ';
    if(x > Max_Column - 1) {
        x = 0;
        y = y + 2;
    }
    if(SIZE == 16) {
        OLED_Set_Pos(x, y);
        for(i = 0; i < 8; i++) {
            OLED_WR_Byte(F8X16[c * 16 + i], OLED_DATA);
        }
        OLED_Set_Pos(x, y + 1);
        for(i = 0; i < 8; i++) {
            OLED_WR_Byte(F8X16[c * 16 + i + 8], OLED_DATA);
        }
    } else {
        OLED_Set_Pos(x, y + 1);
        for(i = 0; i < 6; i++) {
            OLED_WR_Byte(F6x8[c][i], OLED_DATA);
        }
    }
}

// 显示字符串
void OLED_ShowString(u8 x, u8 y, u8 *chr) {
    unsigned char j = 0;
    while(chr[j] != '\0') {
        OLED_ShowChar(x, y, chr[j]);
        x += 8;
        if(x > 120) {
            x = 0;
            y += 2;
        }
        j++;
    }
}

// 初始化OLED
void OLED_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 使能GPIOB时钟，OLED使用SCL PB6、SDA PB7
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // 配置SCL和SDA为开漏输出
    GPIO_InitStruct.Pin = OLED_SCL_PIN | OLED_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;  // 开漏输出
    GPIO_InitStruct.Pull = GPIO_PULLUP;          // 上拉
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(OLED_SCL_PORT, &GPIO_InitStruct);

    // 初始化引脚状态
    OLED_SCL_Set();
    OLED_SDA_Set();

    HAL_Delay(100);

    // OLED初始化序列
    OLED_WR_Byte(0xAE, OLED_CMD); // 关闭显示
    OLED_WR_Byte(0x00, OLED_CMD); // 设置低列地址
    OLED_WR_Byte(0x10, OLED_CMD); // 设置高列地址
    OLED_WR_Byte(0x40, OLED_CMD); // 设置起始行地址
    OLED_WR_Byte(0x81, OLED_CMD); // 对比度设置
    OLED_WR_Byte(0xCF, OLED_CMD); // 对比度值
    OLED_WR_Byte(0xA1, OLED_CMD); // 段重映射
    OLED_WR_Byte(0xC8, OLED_CMD); // COM扫描方向
    OLED_WR_Byte(0xA6, OLED_CMD); // 正常显示
    OLED_WR_Byte(0xA8, OLED_CMD); // 设置多路复用比
    OLED_WR_Byte(0x3F, OLED_CMD); // 1/64 duty
    OLED_WR_Byte(0xD3, OLED_CMD); // 显示偏移
    OLED_WR_Byte(0x00, OLED_CMD); // 无偏移
    OLED_WR_Byte(0xD5, OLED_CMD); // 时钟分频
    OLED_WR_Byte(0x80, OLED_CMD); // 分频比
    OLED_WR_Byte(0xD9, OLED_CMD); // 预充电周期
    OLED_WR_Byte(0xF1, OLED_CMD);
    OLED_WR_Byte(0xDA, OLED_CMD); // COM引脚配置
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD); // VCOMH电压
    OLED_WR_Byte(0x40, OLED_CMD);
    OLED_WR_Byte(0x20, OLED_CMD); // 内存地址模式
    OLED_WR_Byte(0x02, OLED_CMD); // 页地址模式
    OLED_WR_Byte(0x8D, OLED_CMD); // 电荷泵
    OLED_WR_Byte(0x14, OLED_CMD); // 使能
    OLED_WR_Byte(0xA4, OLED_CMD); // 全局显示开启
    OLED_WR_Byte(0xA6, OLED_CMD); // 正常显示
    OLED_WR_Byte(0xAF, OLED_CMD); // 开启显示

    OLED_Clear();
    OLED_Set_Pos(0, 0);
}

/* 在指定行显示"标签 + 浮点值"，row为行号(0~3)，对应页地址row*2 */
void oled_show_float_with_label(u8 row, const char *label, float val)
{
    char buf[24];
    snprintf(buf, sizeof(buf), "%s%.1f", label, (double)val);
    OLED_ShowString(0, row * 2, (u8 *)buf);
}
