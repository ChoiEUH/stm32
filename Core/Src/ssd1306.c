#include "ssd1306.h"
#include <string.h>
#include <stdlib.h>

SSD1306_t SSD1306;

static uint8_t SSD1306_Buffer[SSD1306_WIDTH * SSD1306_HEIGHT / 8];

static uint8_t SSD1306_WriteCommand(uint8_t Command){
	uint8_t data[2];
	data[0] = 0x00;
	data[1] = Command;

	if(HAL_I2C_Master_Transmit(&hi2c1, SSD1306_ADDR, data, 2, 0xFFFF) != HAL_OK){
		return 0;
	}
	return 1;
}

static uint8_t SSD1306_WriteData(uint8_t* Buffer, size_t size){
 uint8_t temp[129];

 if(size >128){
	 return 0;
 }

 temp[0] = 0x40;

 memcpy(&temp[1], Buffer, size);

 if(HAL_I2C_Master_Transmit(&hi2c1,SSD1306_ADDR,temp,size + 1, 0xFFFF)!=HAL_OK){
	 return 0;
 }
 return 1;
}

uint8_t SSD1306_Init(void){
	HAL_Delay(100);

	if(!SSD1306_WriteCommand(0xAE)) return 0;
	if(!SSD1306_WriteCommand(0x20)) return 0;
	if(!SSD1306_WriteCommand(0x00)) return 0;

	if (!SSD1306_WriteCommand(0xB0)) return 0;

	if (!SSD1306_WriteCommand(0xC8)) return 0;
	if (!SSD1306_WriteCommand(0x00)) return 0;
	if (!SSD1306_WriteCommand(0x10)) return 0;

	    if (!SSD1306_WriteCommand(0x40)) return 0;

	    if (!SSD1306_WriteCommand(0x81)) return 0;
	    if (!SSD1306_WriteCommand(0x7F)) return 0;

	    if (!SSD1306_WriteCommand(0xA1)) return 0;
	    if (!SSD1306_WriteCommand(0xA6)) return 0;

	    if (!SSD1306_WriteCommand(0xA8)) return 0;
	    if (!SSD1306_WriteCommand(0x3F)) return 0;

	    if (!SSD1306_WriteCommand(0xA4)) return 0;
	    if (!SSD1306_WriteCommand(0xD3)) return 0;
	    if (!SSD1306_WriteCommand(0x00)) return 0;

	    if (!SSD1306_WriteCommand(0xD5)) return 0;
	    if (!SSD1306_WriteCommand(0x80)) return 0;

	    if (!SSD1306_WriteCommand(0xD9)) return 0;
	    if (!SSD1306_WriteCommand(0xF1)) return 0;

	    if (!SSD1306_WriteCommand(0xDA)) return 0;
	    if (!SSD1306_WriteCommand(0x12)) return 0;

	    if (!SSD1306_WriteCommand(0xDB)) return 0;
	    if (!SSD1306_WriteCommand(0x40)) return 0;

	    if (!SSD1306_WriteCommand(0x8D)) return 0;
	    if (!SSD1306_WriteCommand(0x14)) return 0;

	    if (!SSD1306_WriteCommand(0xAF)) return 0;

	    SSD1306_Fill(SSD1306_COLOR_BLACK);
	    SSD1306_UpdateScreen();

	    SSD1306.CurrentX = 0;
	    SSD1306.CurrentY = 0;
	    SSD1306.Initialized = 1;

	    return 1;
	}

void SSD1306_UpdateScreen(void){
	for(uint8_t page = 0; page < 8; page++){
		SSD1306_WriteCommand(0xB0 + page);
		SSD1306_WriteCommand(0x00);
		SSD1306_WriteCommand(0x10);

		SSD1306_WriteData(&SSD1306_Buffer[SSD1306_WIDTH * page], SSD1306_WIDTH);
	}
}

void SSD1306_Fill(SSD1306_COLOR_t color)
{
    memset(SSD1306_Buffer, (color == SSD1306_COLOR_BLACK) ? 0x00 : 0xFF, sizeof(SSD1306_Buffer));
}

void SSD1306_DrawPixel(uint8_t x, uint8_t y, SSD1306_COLOR_t color)
{
    if (x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT)
        return;

    if (color == SSD1306_COLOR_WHITE)
    {
        SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] |= (1 << (y % 8));
    }
    else
    {
        SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] &= ~(1 << (y % 8));
    }
}

void SSD1306_SetCursor(uint8_t x, uint8_t y)
{
    SSD1306.CurrentX = x;
    SSD1306.CurrentY = y;
}


static const uint8_t Font5x7[][5] =
{
    {0x00,0x00,0x00,0x00,0x00}, // space
    {0x00,0x00,0x5F,0x00,0x00}, // !
    {0x00,0x07,0x00,0x07,0x00}, // "
    {0x14,0x7F,0x14,0x7F,0x14}, // #
    {0x24,0x2A,0x7F,0x2A,0x12}, // $
    {0x23,0x13,0x08,0x64,0x62}, // %
    {0x36,0x49,0x55,0x22,0x50}, // &
    {0x00,0x05,0x03,0x00,0x00}, // '
    {0x00,0x1C,0x22,0x41,0x00}, // (
    {0x00,0x41,0x22,0x1C,0x00}, // )
    {0x14,0x08,0x3E,0x08,0x14}, // *
    {0x08,0x08,0x3E,0x08,0x08}, // +
    {0x00,0x50,0x30,0x00,0x00}, // ,
    {0x08,0x08,0x08,0x08,0x08}, // -
    {0x00,0x60,0x60,0x00,0x00}, // .
    {0x20,0x10,0x08,0x04,0x02}, // /
    {0x3E,0x51,0x49,0x45,0x3E}, // 0
    {0x00,0x42,0x7F,0x40,0x00}, // 1
    {0x42,0x61,0x51,0x49,0x46}, // 2
    {0x21,0x41,0x45,0x4B,0x31}, // 3
    {0x18,0x14,0x12,0x7F,0x10}, // 4
    {0x27,0x45,0x45,0x45,0x39}, // 5
    {0x3C,0x4A,0x49,0x49,0x30}, // 6
    {0x01,0x71,0x09,0x05,0x03}, // 7
    {0x36,0x49,0x49,0x49,0x36}, // 8
    {0x06,0x49,0x49,0x29,0x1E}, // 9
    {0x00,0x36,0x36,0x00,0x00}, // :
    {0x00,0x56,0x36,0x00,0x00}, // ;
    {0x08,0x14,0x22,0x41,0x00}, // <
    {0x14,0x14,0x14,0x14,0x14}, // =
    {0x00,0x41,0x22,0x14,0x08}, // >
    {0x02,0x01,0x51,0x09,0x06}, // ?
    {0x32,0x49,0x79,0x41,0x3E}, // @
    {0x7E,0x11,0x11,0x11,0x7E}, // A
    {0x7F,0x49,0x49,0x49,0x36}, // B
    {0x3E,0x41,0x41,0x41,0x22}, // C
    {0x7F,0x41,0x41,0x22,0x1C}, // D
    {0x7F,0x49,0x49,0x49,0x41}, // E
    {0x7F,0x09,0x09,0x09,0x01}, // F
    {0x3E,0x41,0x49,0x49,0x7A}, // G
    {0x7F,0x08,0x08,0x08,0x7F}, // H
    {0x00,0x41,0x7F,0x41,0x00}, // I
    {0x20,0x40,0x41,0x3F,0x01}, // J
    {0x7F,0x08,0x14,0x22,0x41}, // K
    {0x7F,0x40,0x40,0x40,0x40}, // L
    {0x7F,0x02,0x0C,0x02,0x7F}, // M
    {0x7F,0x04,0x08,0x10,0x7F}, // N
    {0x3E,0x41,0x41,0x41,0x3E}, // O
    {0x7F,0x09,0x09,0x09,0x06}, // P
    {0x3E,0x41,0x51,0x21,0x5E}, // Q
    {0x7F,0x09,0x19,0x29,0x46}, // R
    {0x46,0x49,0x49,0x49,0x31}, // S
    {0x01,0x01,0x7F,0x01,0x01}, // T
    {0x3F,0x40,0x40,0x40,0x3F}, // U
    {0x1F,0x20,0x40,0x20,0x1F}, // V
    {0x3F,0x40,0x38,0x40,0x3F}, // W
    {0x63,0x14,0x08,0x14,0x63}, // X
    {0x07,0x08,0x70,0x08,0x07}, // Y
    {0x61,0x51,0x49,0x45,0x43}  // Z
};

char SSD1306_WriteChar(char ch)
{
    if (ch < 32 || ch > 90)
        return 0;

    if (SSD1306.CurrentX + 6 >= SSD1306_WIDTH ||
        SSD1306.CurrentY + 8 >= SSD1306_HEIGHT)
    {
        return 0;
    }

    const uint8_t* ptr = Font5x7[ch - 32];

    for (uint8_t i = 0; i < 5; i++)
    {
        uint8_t line = ptr[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (line & 0x01)
                SSD1306_DrawPixel(SSD1306.CurrentX + i, SSD1306.CurrentY + j, SSD1306_COLOR_WHITE);
            else
                SSD1306_DrawPixel(SSD1306.CurrentX + i, SSD1306.CurrentY + j, SSD1306_COLOR_BLACK);

            line >>= 1;
        }
    }


    for (uint8_t j = 0; j < 8; j++)
    {
        SSD1306_DrawPixel(SSD1306.CurrentX + 5, SSD1306.CurrentY + j, SSD1306_COLOR_BLACK);
    }

    SSD1306.CurrentX += 6;
    return ch;
}

char SSD1306_WriteString(char* str)
{
    while (*str)
    {
        if (SSD1306_WriteChar(*str) != *str)
            return *str;
        str++;
    }
    return *str;
}

void SSD1306_DrawLine(int x0, int y0, int x1, int y1, SSD1306_COLOR_t color)
{
    int dx = abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (1)
    {
        SSD1306_DrawPixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;

        int e2 = 2 * err;
        if (e2 >= dy)
        {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx)
        {
            err += dx;
            y0 += sy;
        }
    }
}



/*
 * ssd1306.c
 *
 *  Created on: Mar 28, 2026
 *      Author: CHOI
 */


