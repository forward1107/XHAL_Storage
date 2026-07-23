/**
 * @file    xhal_emm42_port_stm32.c
 * @brief   xhal_emm42 平台移植示例（STM32 HAL）
 * @note    用户需根据实际 MCU 实现 Emm42_SendBuf 和 Emm42_RecvByte
 *          这两个函数在 xhal_emm42.h 中声明，由用户提供。
 *
 *          接线（以 USART1 为例）:
 *            MCU_PA9(TX)  → 电机驱动板 R/A/H
 *            MCU_PA10(RX) → 电机驱动板 T/B/L
 *            GND → GND
 */

#include "xhal_emm42.h"

/* ===================================================================
 * 用户需根据实际平台实现的 2 个函数
 * ===================================================================*/

// ===== 示例：STM32 HAL 实现 =====
//
// #include "usart.h"   // CubeMX 生成的串口头文件
// extern UART_HandleTypeDef huart1;
//
// void Emm42_SendBuf(uint8_t *buf, uint8_t len)
// {
//     HAL_UART_Transmit(&huart1, buf, len, 100);
// }
//
// uint8_t Emm42_RecvByte(void)
// {
//     uint8_t d;
//     HAL_UART_Receive(&huart1, &d, 1, 10);
//     return d;
// }


// ===== 示例：TI MSPM0 DL 实现 =====
//
// void Emm42_SendBuf(uint8_t *buf, uint8_t len)
// {
//     for (uint8_t i = 0; i < len; i++) {
//         while (DL_UART_isBusy(UART_0_INST));
//         DL_UART_Main_transmitData(UART_0_INST, buf[i]);
//     }
// }
//
// uint8_t Emm42_RecvByte(void)
// {
//     while (!DL_UART_isBusy(UART_0_INST)); // 等待有数据
//     return DL_UART_Main_receiveData(UART_0_INST);
// }


// ===== 示例：OpenMV (MicroPython) =====
// 对应的 Python 实现请参考 vision/openmv/xhal_emm42.py


/* ===================================================================
 * 使用示例
 * ===================================================================*/

// void demo_emm42(void)
// {
//     uint8_t addr = 0x01;  // 电机地址（默认 0x01）
//
//     // 1. 使能电机
//     Emm42_Enable(addr, 1);
//
//     // 2. 速度模式：逆时针 500RPM，加速度 5
//     Emm42_SetSpeed(addr, EMM42_CCW, 500, 5);
//
//     // 3. 位置模式：顺时针走 3200 个脉冲（16细分下转 1 圈）
//     Emm42_MoveRel(addr, EMM42_CW, 500, 5, 3200);
//
//     // 4. 读取实时位置
//     int32_t pos;
//     uint8_t st = Emm42_ReadPosition(addr, &pos);
//     if (st == EMM42_OK) {
//         // pos 即为当前位置（脉冲数）
//     }
//
//     // 5. 读取状态
//     uint8_t flag;
//     Emm42_ReadStatusFlag(addr, &flag);
//     if (flag & 0x01) { /* 电机已使能 */ }
//     if (flag & 0x02) { /* 到位 */ }
//
//     // 6. 停止
//     Emm42_Stop(addr);
//
//     // 7. 失能
//     Emm42_Enable(addr, 0);
// }
