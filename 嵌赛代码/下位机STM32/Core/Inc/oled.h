#ifndef __OLED_H
#define __OLED_H
#include "main.h"

typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned long u32;

#define OLED_MODE 0
#define SIZE 16
#define Max_Column  128
#define Max_Row     64
#define Brightness  0xFF
#define X_WIDTH     128
#define Y_WIDTH     64

//-----------------OLED端口定义 (I2C接口)----------------

// I2C引脚定义：SCL PB6，SDA PB7
#define OLED_SCL_PIN    GPIO_PIN_6
#define OLED_SCL_PORT   GPIOB
#define OLED_SDA_PIN    GPIO_PIN_7
#define OLED_SDA_PORT   GPIOB

// I2C操作宏
#define OLED_SCL_Clr()  HAL_GPIO_WritePin(OLED_SCL_PORT, OLED_SCL_PIN, GPIO_PIN_RESET)
#define OLED_SCL_Set()  HAL_GPIO_WritePin(OLED_SCL_PORT, OLED_SCL_PIN, GPIO_PIN_SET)

#define OLED_SDA_Clr()  HAL_GPIO_WritePin(OLED_SDA_PORT, OLED_SDA_PIN, GPIO_PIN_RESET)
#define OLED_SDA_Set()  HAL_GPIO_WritePin(OLED_SDA_PORT, OLED_SDA_PIN, GPIO_PIN_SET)

#define OLED_SDA_Read() HAL_GPIO_ReadPin(OLED_SDA_PORT, OLED_SDA_PIN)

// I2C地址 (SSD1306默认地址)
#define OLED_I2C_ADDRESS   0x78  // 0x3C << 1

#define OLED_CMD  0  // 写命令
#define OLED_DATA 1  // 写数据

// I2C基础函数
void I2C_Start(void);
void I2C_Stop(void);
void I2C_WaitAck(void);
void I2C_SendByte(u8 dat);

// OLED控制函数
void OLED_WR_Byte(u8 dat, u8 cmd);
void OLED_Display_On(void);
void OLED_Display_Off(void);
void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(u8 x, u8 y, u8 chr);
void OLED_ShowString(u8 x, u8 y, u8 *chr);
void OLED_Set_Pos(u8 x, u8 y);
void oled_show_float_with_label(u8 row, const char *label, float val);

#endif
