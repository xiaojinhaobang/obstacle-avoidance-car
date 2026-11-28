/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
版本：V2.0（精简版）
修改时间：2024-07-23
All rights reserved
***********************************************/

#ifndef __SHOW_H
#define __SHOW_H

#include "stm32f10x.h"
#include "./OLED/bsp_oled.h"

#define CHANNEL_NUMBER 3

void Show(void);
void Car_Select_Show(void);
u16 myabs(int Input);
void DataScope(void);
void Robot_Select(void);

#endif