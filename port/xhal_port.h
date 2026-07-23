/// \file    xhal_port.h
/// \brief   移植层 — 平台检测、IoPin_t、基础 IO 操作
/// \note    换 MCU 只改这个文件（和 board_pins.h）

#ifndef XHAL_PORT_H
#define XHAL_PORT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===================================================================
 * 平台检测
 * ===================================================================*/

#if   defined(STM32G474xx) || defined(STM32G4)
    #define XHAL_PLATFORM_STM32G4  1
    #include "stm32g4xx_hal.h"
#elif defined(STM32F1)    || defined(STM32F103)
    #define XHAL_PLATFORM_STM32F1  1
    #include "stm32f1xx_hal.h"
#elif defined(__MSPM0G3507__)
    #define XHAL_PLATFORM_MSPM0   1
    #include "ti_msp_dl_config.h"
#else
    #warning "XHAL: 未知平台，请手动定义 XHAL_PLATFORM_xxx"
#endif

/* ===================================================================
 * IoPin_t — 最小化 HAL 核心类型
 * ===================================================================*/

typedef struct {
    uint32_t port;
    uint16_t pin;
} IoPin_t;

/* ===================================================================
 * GPIO 操作（static inline，编译零开销）
 * ===================================================================*/

static inline void io_set(IoPin_t p) {
#if defined(XHAL_PLATFORM_STM32G4) || defined(XHAL_PLATFORM_STM32F1)
    ((GPIO_TypeDef*)p.port)->BSRR = p.pin;
#elif defined(XHAL_PLATFORM_MSPM0)
    DL_GPIO_setPins(p.port, p.pin);
#endif
}

static inline void io_clr(IoPin_t p) {
#if defined(XHAL_PLATFORM_STM32G4) || defined(XHAL_PLATFORM_STM32F1)
    ((GPIO_TypeDef*)p.port)->BRR = p.pin;
#elif defined(XHAL_PLATFORM_MSPM0)
    DL_GPIO_clearPins(p.port, p.pin);
#endif
}

static inline void io_toggle(IoPin_t p) {
#if defined(XHAL_PLATFORM_STM32G4) || defined(XHAL_PLATFORM_STM32F1)
    ((GPIO_TypeDef*)p.port)->ODR ^= p.pin;
#elif defined(XHAL_PLATFORM_MSPM0)
    DL_GPIO_togglePins(p.port, p.pin);
#endif
}

static inline bool io_read(IoPin_t p) {
#if defined(XHAL_PLATFORM_STM32G4) || defined(XHAL_PLATFORM_STM32F1)
    return (((GPIO_TypeDef*)p.port)->IDR & p.pin) != 0;
#elif defined(XHAL_PLATFORM_MSPM0)
    return DL_GPIO_readPins(p.port, p.pin) > 0;
#else
    return false;
#endif
}

/* ===================================================================
 * UART 操作
 * ===================================================================*/

static inline void uart_putchar(uint32_t base, char c) {
#if defined(XHAL_PLATFORM_STM32G4) || defined(XHAL_PLATFORM_STM32F1)
    while (!(((USART_TypeDef*)base)->ISR & USART_ISR_TXE));
    ((USART_TypeDef*)base)->TDR = c;
#elif defined(XHAL_PLATFORM_MSPM0)
    while (DL_UART_isBusy(base));
    DL_UART_Main_transmitData(base, c);
#endif
}

static inline void uart_puts(uint32_t base, const char *s) {
    while (*s) uart_putchar(base, *s++);
}

/* ===================================================================
 * 编码器/PWM 操作
 * ===================================================================*/

static inline uint32_t tim_get_counter(uint32_t base) {
#if defined(XHAL_PLATFORM_STM32G4) || defined(XHAL_PLATFORM_STM32F1)
    return ((TIM_TypeDef*)base)->CNT;
#elif defined(XHAL_PLATFORM_MSPM0)
    return DL_TimerG_getCounter(base);
#else
    return 0;
#endif
}

static inline void tim_set_ccr(uint32_t base, uint32_t ccr_offset, uint32_t val) {
    *(volatile uint32_t*)(base + ccr_offset) = val;
}

#ifdef __cplusplus
}
#endif

#endif /* XHAL_PORT_H */
