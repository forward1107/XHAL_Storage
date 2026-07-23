/// \file    board_pins.h
/// \brief   移植层 — 板级引脚集中配置
/// \note    换板子只改这个文件。命名：IO_功能_引脚号

#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "xhal_port.h"

/* ---- LED 指示灯 ---- */
#define IO_LED_PWR      ((IoPin_t){GPIOE_BASE, GPIO_PIN_0})
#define IO_LED_RUN_PE1  ((IoPin_t){GPIOE_BASE, GPIO_PIN_1})
#define IO_LED_STA_PE3  ((IoPin_t){GPIOE_BASE, GPIO_PIN_3})
#define IO_LED_USR1_PE4 ((IoPin_t){GPIOE_BASE, GPIO_PIN_4})
#define IO_LED_USR2_PD14((IoPin_t){GPIOD_BASE, GPIO_PIN_14})
#define IO_LED_USR3_PD15((IoPin_t){GPIOD_BASE, GPIO_PIN_15})

/* ---- 输出 ---- */
#define IO_LASER_PC3    ((IoPin_t){GPIOC_BASE, GPIO_PIN_3})

/* ---- 按键 ---- */
#define IO_KEY_SW1_PB1  ((IoPin_t){GPIOB_BASE, GPIO_PIN_1})
#define IO_KEY_SW2_PB2  ((IoPin_t){GPIOB_BASE, GPIO_PIN_2})
#define IO_KEY_SW3_PE7  ((IoPin_t){GPIOE_BASE, GPIO_PIN_7})
#define IO_KEY_SW4_PE8  ((IoPin_t){GPIOE_BASE, GPIO_PIN_8})
#define IO_KEY_SW5_PE9  ((IoPin_t){GPIOE_BASE, GPIO_PIN_9})

/* ---- K230 视觉 ---- */
#define IO_K230_CS_PA4    ((IoPin_t){GPIOA_BASE, GPIO_PIN_4})
#define IO_K230_GPIO1_PA10 ((IoPin_t){GPIOA_BASE, GPIO_PIN_10})
#define IO_K230_EXT_PA11  ((IoPin_t){GPIOA_BASE, GPIO_PIN_11})
#define IO_K230_GPIO2_PC12 ((IoPin_t){GPIOC_BASE, GPIO_PIN_12})

/* ---- NRF24L01 ---- */
#define IO_NRF_CE_PE10   ((IoPin_t){GPIOE_BASE, GPIO_PIN_10})
#define IO_NRF_CSN_PF2   ((IoPin_t){GPIOF_BASE, GPIO_PIN_2})

/* ---- Flash ---- */
#define IO_W25Q_CS_PB12  ((IoPin_t){GPIOB_BASE, GPIO_PIN_12})

/* ---- I2C 总线引脚 ---- */
#define IO_I2C1_SCL      ((IoPin_t){GPIOA_BASE, GPIO_PIN_15})
#define IO_I2C1_SDA      ((IoPin_t){GPIOB_BASE, GPIO_PIN_7})
#define IO_I2C2_SDA      ((IoPin_t){GPIOA_BASE, GPIO_PIN_8})
#define IO_I2C2_SCL      ((IoPin_t){GPIOC_BASE, GPIO_PIN_4})
#define IO_I2C3_SCL      ((IoPin_t){GPIOC_BASE, GPIO_PIN_8})
#define IO_I2C3_SDA      ((IoPin_t){GPIOC_BASE, GPIO_PIN_9})

/* ---- 步进电机绝对位置PWM（预留）---- */
#define IO_ST_PWM1_PD5   ((IoPin_t){GPIOD_BASE, GPIO_PIN_5})
#define IO_ST_PWM2_PD6   ((IoPin_t){GPIOD_BASE, GPIO_PIN_6})

/* ===================================================================
 * 语义封装（可选，非必须用）
 * ===================================================================*/

static inline void led_run_toggle(void) { io_toggle(IO_LED_RUN_PE1); }
static inline void laser_on(void)       { io_set(IO_LASER_PC3); }
static inline void laser_off(void)      { io_clr(IO_LASER_PC3); }
static inline void nrf_select(void)     { io_clr(IO_NRF_CSN_PF2); }
static inline void nrf_deselect(void)   { io_set(IO_NRF_CSN_PF2); }

#endif /* BOARD_PINS_H */
