/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.c
  * @brief   This file provides code for the configuration
  *          of the I2C instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "i2c.h"

/* USER CODE BEGIN 0 */
#include "route.h"

/* USER CODE END 0 */

I2C_HandleTypeDef hi2c1;

/* I2C1 init function */
void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

void HAL_I2C_MspInit(I2C_HandleTypeDef* i2cHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspInit 0 */

  /* USER CODE END I2C1_MspInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* I2C1 clock enable */
    __HAL_RCC_I2C1_CLK_ENABLE();
  /* USER CODE BEGIN I2C1_MspInit 1 */

  /* USER CODE END I2C1_MspInit 1 */
  }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef* i2cHandle)
{

  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspDeInit 0 */

  /* USER CODE END I2C1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_I2C1_CLK_DISABLE();

    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7);

  /* USER CODE BEGIN I2C1_MspDeInit 1 */

  /* USER CODE END I2C1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
volatile uint32_t task_display_errors;

/* Three columns, five bits per column, top pixel in bit zero. */
static const uint8_t *display_glyph(char ch)
{
    static const uint8_t digits[10][3]={
        {31,17,31},{18,31,16},{29,21,23},{21,21,31},{7,4,31},
        {23,21,29},{31,21,29},{1,1,31},{31,21,31},{23,21,31}
    };
    static const uint8_t plus[]={4,14,4}, dash[]={4,4,4}, blank[]={0,0,0};
    static const uint8_t grasp[]={31,17,29}, place[]={31,5,7}, check[]={8,16,8};
    if(ch>='0' && ch<='9') return digits[ch-'0'];
    if(ch=='+') return plus;
    if(ch=='-') return dash;
    if(ch=='G') return grasp;
    if(ch=='P') return place;
    if(ch=='v') return check;
    return blank;
}

static uint8_t oled_write(uint8_t *data,uint16_t size)
{
    return HAL_I2C_Master_Transmit(&hi2c1,TASK_DISPLAY_ADDRESS<<1,data,size,15U)==HAL_OK;
}

static uint8_t oled_start(void)
{
    uint8_t init[]={0x00,0xAE,0xD5,0x80,0xA8,63,0xD3,0,0x40,
#if TASK_DISPLAY_SH1106
        0xAD,0x8B,
#else
        0x8D,0x14,0x20,0x02,
#endif
        0xA1,0xC8,0xDA,0x12,0x81,0xCF,0xD9,0xF1,0xDB,0x40,0xA4,0xA6};
    return oled_write(init,sizeof(init));
}

static uint8_t oled_draw(const char *cells)
{
    uint8_t page,col,row;
    uint8_t line[129],cursor[]={0,0, TASK_DISPLAY_SH1106 ? 2 : 0,0x10};
    uint8_t on[]={0,0xAF};
    line[0]=0x40;
    for(page=0;page<8;page++) {
        cursor[1]=(uint8_t)(0xB0+page);
        if(!oled_write(cursor,sizeof(cursor))) return 0U;
        for(col=0;col<128;col++) {
            const uint8_t x=col%16;
            const uint8_t *glyph=display_glyph(cells[page/4*8+col/16]);
            uint8_t pixels=0;
            if(x>=2 && x<14) {
                for(row=0;row<8;row++) {
                    uint8_t y=(page%4)*8+row;
                    if(y>=1 && y<=30 && (glyph[(x-2)/4]&(1U<<((y-1)/6))))
                        pixels|=(uint8_t)(1U<<row);
                }
            }
            line[col+1]=pixels;
        }
        if(!oled_write(line,sizeof(line))) return 0U;
    }
    return oled_write(on,sizeof(on));
}

void TaskDisplay_Update(void)
{
    static char previous[16];
    static uint8_t ready,show_stats;
    static uint32_t changed_at,retry_at,last_route;
    uint32_t now=HAL_GetTick(),key;
    uint8_t i,changed=0;
    char cells[16];
    if(!ready && task_display_errors && (uint32_t)(now-retry_at)<1000U) return;
    for(i=0;i<16;i++) cells[i]=' ';
    key=__get_PRIMASK();
    __disable_irq();
    if(!route_status.task_code[0]) {
        last_route=0;
        cells[2]=cells[3]=cells[4]=cells[5]='-';
    } else {
        if(last_route!=route_status.route_id) {
            last_route=route_status.route_id;
            changed_at=now;
            show_stats=0;
        }
        if((uint32_t)(now-changed_at)>=(show_stats ? 2000U : 4000U)) {
            changed_at=now;
            show_stats=!show_stats;
        }
        if(show_stats) {
            uint8_t verified=route_status.counts_confirmed;
            uint8_t picks=verified ? route_status.confirmed_picks : route_status.picks;
            uint8_t places=verified ? route_status.confirmed_places : route_status.places;
            cells[1]='G'; cells[9]='P';
            cells[4]='0'+picks/10; cells[5]='0'+picks%10;
            cells[12]='0'+places/10; cells[13]='0'+places%10;
            if(verified) cells[7]=cells[15]='v';
        } else {
            for(i=0;i<15;i++) cells[i]=route_status.task_code[i];
        }
    }
    __set_PRIMASK(key);
    for(i=0;i<16;i++) if(cells[i]!=previous[i]) changed=1U;
    if(ready && !changed) return;
    if((!ready && !oled_start()) || !oled_draw(cells)) {
        task_display_errors++;
        ready=0;
        retry_at=now;
        return;
    }
    ready=1;
    for(i=0;i<16;i++) previous[i]=cells[i];
}

/* USER CODE END 1 */

