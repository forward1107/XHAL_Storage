/**
 * @file    xhal_emm42.h
 * @brief   外设层 — 张大头 Emm42 步进电机串口控制驱动
 * @note    适用于 Emm42_V5.0 / X42 / Y42 系列
 *          通过 UART 发送命令帧控制电机，替代脉冲+方向方式
 *
 *          引脚接线:
 *            电机驱动板 ←→ MCU (USARTx)
 *            R/A/H    ←→ TX   (MCU 发送)
 *            T/B/L    ←→ RX   (MCU 接收)
 *            GND      ←→ GND
 *
 *          使用前需确认:
 *            1. 驱动器菜单 Checksum = 0x6B (默认)
 *            2. 驱动器菜单 UartBaud = 115200 (默认)
 *            3. 勾选 16 进制收发
 */

#ifndef XHAL_EMM42_H
#define XHAL_EMM42_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===================================================================
 * 校验模式（需与驱动器菜单 Checksum 一致，默认 0x6B）
 * ===================================================================*/

#define EMM42_CHECKSUM_0x6B   0   /* 固定 0x6B（默认）*/
#define EMM42_CHECKSUM_XOR    1   /* 前面全部字节异或    */
#define EMM42_CHECKSUM_CRC8   2   /* CRC-8               */

#ifndef EMM42_CHECKSUM_MODE
#define EMM42_CHECKSUM_MODE   EMM42_CHECKSUM_0x6B
#endif

/* ===================================================================
 * 发送帧缓冲最大长度
 * ===================================================================*/
#define EMM42_TX_BUF_SIZE  16

/* ===================================================================
 * 状态码常量
 * ===================================================================*/
#define EMM42_OK        0x02   /* 命令成功 */
#define EMM42_FAIL      0xE2   /* 条件不满足 */
#define EMM42_ERR       0xEE   /* 错误命令 */

/* ===================================================================
 * 方向常量
 * ===================================================================*/
#define EMM42_CW        0x00   /* 顺时针 */
#define EMM42_CCW       0x01   /* 逆时针 */

/* ===================================================================
 * UART 发送/接收接口（需用户根据平台实现）
 *
 * 用法示例（STM32 HAL）:
 *   // 在 xhal_emm42_port.c 中实现:
 *   void Emm42_SendBuf(uint8_t *buf, uint8_t len) {
 *       HAL_UART_Transmit(&huart1, buf, len, 100);
 *   }
 *   uint8_t Emm42_RecvByte(void) {
 *       uint8_t d;
 *       HAL_UART_Receive(&huart1, &d, 1, 10);
 *       return d;
 *   }
 * ===================================================================*/

void Emm42_SendBuf(uint8_t *buf, uint8_t len);
uint8_t Emm42_RecvByte(void);

/* ===================================================================
 * 内部：帧组装与校验
 * ===================================================================*/

static inline uint8_t Emm42_CalcChecksum(uint8_t *buf, uint8_t len)
{
    /* 计算前面 len 个字节的校验值 */
    uint8_t ck = 0;
    for (uint8_t i = 0; i < len; i++) {
#if EMM42_CHECKSUM_MODE == EMM42_CHECKSUM_XOR
        ck ^= buf[i];
#else
        ck += buf[i];  /* 用于 0x6B 或 CRC-8 的占位 */
        (void)ck;
#endif
    }
#if EMM42_CHECKSUM_MODE == EMM42_CHECKSUM_0x6B
    return 0x6B;
#elif EMM42_CHECKSUM_MODE == EMM42_CHECKSUM_XOR
    return ck;
#else
    return 0x6B;  /* CRC-8 暂用 0x6B 占位 */
#endif
}

static inline void Emm42_SendCmd(uint8_t addr, uint8_t func,
                                 uint8_t *params, uint8_t param_len)
{
    uint8_t buf[EMM42_TX_BUF_SIZE];
    uint8_t idx = 0;
    buf[idx++] = addr;
    buf[idx++] = func;
    for (uint8_t i = 0; i < param_len; i++) {
        buf[idx++] = params[i];
    }
    buf[idx] = Emm42_CalcChecksum(buf, idx);
    idx++;

    Emm42_SendBuf(buf, idx);
}

static inline uint8_t Emm42_RecvResponse(uint8_t *status)
{
    /* 等待响应: [addr][func][status][checksum] */
    uint8_t buf[4];
    for (uint8_t i = 0; i < 4; i++) {
        buf[i] = Emm42_RecvByte();
    }
    if (status) *status = buf[2];
    /* 简单校验：第三个字节是状态码 */
    return buf[2];
}

/* ===================================================================
 * 1. 电机使能控制
 * ===================================================================*/

static inline uint8_t Emm42_Enable(uint8_t addr, uint8_t on)
{
    uint8_t params[] = {0xAB, on, 0x00};  /* 0xAB 固定标志 + 使能 + 同步 */
    Emm42_SendCmd(addr, 0xF3, params, 3);
    return Emm42_RecvResponse(NULL);
}

/* ===================================================================
 * 2. 速度模式
 * ===================================================================*/

static inline uint8_t Emm42_SetSpeed(uint8_t addr, uint8_t dir,
                                     uint16_t rpm, uint8_t acc)
{
    uint8_t params[] = {
        dir,
        (uint8_t)(rpm >> 8),     /* 速度高字节 */
        (uint8_t)(rpm & 0xFF),   /* 速度低字节 */
        acc,                     /* 加速度档位 0~255 */
        0x00                     /* 多机同步标志 */
    };
    Emm42_SendCmd(addr, 0xF6, params, 5);
    return Emm42_RecvResponse(NULL);
}

/* ===================================================================
 * 3. 位置模式（相对位置）
 * ===================================================================*/

static inline uint8_t Emm42_MoveRel(uint8_t addr, uint8_t dir,
                                    uint16_t rpm, uint8_t acc,
                                    int32_t pulses)
{
    uint8_t params[] = {
        dir,
        (uint8_t)(rpm >> 8), (uint8_t)(rpm & 0xFF),
        acc,
        (uint8_t)(pulses >> 24),  /* 脉冲数高字节（大端序）*/
        (uint8_t)(pulses >> 16),
        (uint8_t)(pulses >> 8),
        (uint8_t)(pulses & 0xFF),
        0x00,   /* 相对位置模式 */
        0x00    /* 多机同步标志 */
    };
    Emm42_SendCmd(addr, 0xFD, params, 10);
    return Emm42_RecvResponse(NULL);
}

/* ===================================================================
 * 4. 位置模式（绝对位置）
 * ===================================================================*/

static inline uint8_t Emm42_MoveAbs(uint8_t addr, uint8_t dir,
                                    uint16_t rpm, uint8_t acc,
                                    int32_t pulses)
{
    uint8_t params[] = {
        dir,
        (uint8_t)(rpm >> 8), (uint8_t)(rpm & 0xFF),
        acc,
        (uint8_t)(pulses >> 24),
        (uint8_t)(pulses >> 16),
        (uint8_t)(pulses >> 8),
        (uint8_t)(pulses & 0xFF),
        0x01,   /* 绝对位置模式 */
        0x00
    };
    Emm42_SendCmd(addr, 0xFD, params, 10);
    return Emm42_RecvResponse(NULL);
}

/* ===================================================================
 * 5. 立即停止
 * ===================================================================*/

static inline uint8_t Emm42_Stop(uint8_t addr)
{
    uint8_t params[] = {0x98, 0x00};
    Emm42_SendCmd(addr, 0xFE, params, 2);
    return Emm42_RecvResponse(NULL);
}

/* ===================================================================
 * 6. 回零
 * ===================================================================*/

static inline uint8_t Emm42_Home(uint8_t addr, uint8_t mode)
{
    /* mode: 0=单圈就近, 1=单圈方向, 2=多圈无限位, 3=多圈有限位 */
    uint8_t params[] = {mode, 0x00};
    Emm42_SendCmd(addr, 0x9A, params, 2);
    return Emm42_RecvResponse(NULL);
}

/* ===================================================================
 * 7. 读取状态
 * ===================================================================*/

/**
 * @brief 读取实时位置
 * @param addr   电机地址
 * @param pos    输出位置值（32位有符号）
 * @return 状态码
 */
uint8_t Emm42_ReadPosition(uint8_t addr, int32_t *pos);

/**
 * @brief 读取实时转速
 * @param addr   电机地址
 * @param rpm    输出转速（正=CCW, 负=CW）
 * @return 状态码
 */
uint8_t Emm42_ReadSpeed(uint8_t addr, int16_t *rpm);

/**
 * @brief 读取编码器值
 * @param addr    电机地址
 * @param enc_val 输出编码器值 0~65535
 * @return 状态码
 */
uint8_t Emm42_ReadEncoder(uint8_t addr, uint16_t *enc_val);

/**
 * @brief 读取电机状态标志
 * @param addr    电机地址
 * @param status  输出状态字节
 *                 Bit0=使能, Bit1=到位, Bit2=堵转, Bit3=堵转保护
 * @return 状态码
 */
uint8_t Emm42_ReadStatusFlag(uint8_t addr, uint8_t *status);

/* ===================================================================
 * 8. 当前位置清零 / 解除堵转
 * ===================================================================*/

static inline uint8_t Emm42_ClearPosition(uint8_t addr)
{
    uint8_t params[] = {0x6D};
    Emm42_SendCmd(addr, 0x0A, params, 1);
    return Emm42_RecvResponse(NULL);
}

static inline uint8_t Emm42_ClearStall(uint8_t addr)
{
    uint8_t params[] = {0x52};
    Emm42_SendCmd(addr, 0x0E, params, 1);
    return Emm42_RecvResponse(NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* XHAL_EMM42_H */
