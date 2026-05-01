/*
 * ssd1306.h
 *
 *  Created on: Mar 21, 2026
 *      Author: CHOI
 */

#ifndef INC_SSD1306_H_
#define INC_SSD1306_H_

#include "main.h"
#include <stdint.h>

#define SSD1306_WIDTH 128
#define SSD1306_HEIGHT 64

#define SSD1306_ADDR (0x3C << 1)


extern I2C_HandleTypeDef hi2c1;

typedef enum{
	SSD1306_COLOR_BLACK = 0x00,
	SSD1306_COLOR_WHITE = 0x01
}SSD1306_COLOR_t;

typedef struct{
	uint16_t CurrentX;
	uint16_t CurrentY;
	uint8_t Initialized;
}SSD1306_t;

uint8_t SSD1306_Init(void);
void SSD1306_UpdateScreen(void);
void SSD1306_Fill(SSD1306_COLOR_t color);
void SSD1306_DrawPixel(uint8_t x, uint8_t y, SSD1306_COLOR_t color);
void SSD1306_SetCursor(uint8_t x, uint8_t y);
char SSD1306_WriteChar(char ch);
char SSD1306_WriteString(char* str);
void SSD1306_DrawLine(int x0, int y0, int x1, int y1, SSD1306_COLOR_t color);


#endif /* INC_SSD1306_H_ */
