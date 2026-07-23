/**
 * \file    main_template.c
 * \brief   示例层 — 完整使用示例：LED 闪烁 + 串口打印 + 按键读取 + PID
 *
 *          展示 XHAL-storage 各层如何协同工作：
 *            port/xhal_port.h  → IoPin_t / io_toggle
 *            drv/delay.h       → delay_ms
 *            dev/key.h         → Key_Init / Key_GetPressedKey
 *            algo/xhal_pid.h   → XHAL_PID_Update
 *
 *          编译前提：CubeMX 已生成 MX_GPIO_Init()、对应时钟、USART1。
 */

#include "xhal_port.h"
#include "board_pins.h"
#include "drv/delay.h"
#include "dev/key.h"
#include "algo/xhal_pid.h"

/* ---- 串口句柄（CubeMX 生成）---- */
extern UART_HandleTypeDef huart1;

/* ---- 按键配置（配置注入式 → dev/key.h）---- */
static const KeyHardwareConfig_t s_keys[] = {
    { .port = (void*)GPIOB_BASE, .pin = GPIO_PIN_1, .active_level = 0,
      .debounce_ms = 20, .long_press_ms = 1000 },
    { .port = (void*)GPIOB_BASE, .pin = GPIO_PIN_2, .active_level = 0,
      .debounce_ms = 20, .long_press_ms = 1000 },
};

/* ---- PID 示例（算法层 → algo/xhal_pid.h）---- */
static XHAL_PID_Coeff_t  s_pid_cfg  = {.Kp=0.5, .Ki=0.01, .Kd=0.1,
                                        .out_max=1000, .out_min=-1000,
                                        .integral_limit=200};
static XHAL_PID_State_t  s_pid_state;

/* ===================================================================
 * main
 * ===================================================================*/

int main(void)
{
    /* CubeMX 初始化（GPIO、时钟、UART 等）*/
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_UART_Init();

    /* XHAL 初始化 */
    delay_init();
    Key_Init(s_keys, 2);

    /* PID 初始化 */
    XHAL_PID_Init(&s_pid_state);

    uart_puts((uint32_t)USART1_BASE, "XHAL-storage demo start\r\n");

    int32_t target_pos = 1000, current_pos = 0;

    while (1)
    {
        /* ---- 按键扫描 ---- */
        uint8_t key = Key_GetPressedKey();
        if (key) {
            uart_putchar((uint32_t)USART1_BASE, 'K');
        }

        /* ---- PID 控制（示例）---- */
        current_pos = tim_get_counter((uint32_t)TIM2_BASE);
        float u = XHAL_PID_Update(&s_pid_cfg, &s_pid_state,
                                   (float)target_pos, (float)current_pos);

        /* ---- LED 状态（500ms 翻转）---- */
        static uint32_t tick;
        if (++tick >= 500) {
            tick = 0;
            led_run_toggle();                                  /* port/ 层语义封装 */
        }

        delay_ms(1);
    }
}
