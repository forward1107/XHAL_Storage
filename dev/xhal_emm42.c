/**
 * @file    xhal_emm42.c
 * @brief   张大头 Emm42 步进电机串口控制 — 读取命令实现
 * @note    简单的发送/接收由头文件中 inline 函数处理，
 *          读取命令需接收多字节响应，放在 .c 中实现。
 */

#include "xhal_emm42.h"

/* 响应帧: [addr][func][状态/数据...][校验] */

static uint8_t Emm42_ReadCmd(uint8_t addr, uint8_t func,
                             uint8_t *data_buf, uint8_t data_len)
{
    /* 发送 [addr][func][校验] */
    uint8_t cmd[3] = {addr, func, 0};
    cmd[2] = Emm42_CalcChecksum(cmd, 2);
    Emm42_SendBuf(cmd, 3);

    /* 接收响应 [addr][func][data0..dataN][checksum] */
    uint8_t resp_len = 3 + data_len;  /* addr + func + data + ck */
    uint8_t buf[32];
    for (uint8_t i = 0; i < resp_len && i < 32; i++) {
        buf[i] = Emm42_RecvByte();
    }

    /* 提取数据段（从字节2开始，共 data_len 个）*/
    for (uint8_t i = 0; i < data_len; i++) {
        data_buf[i] = buf[2 + i];
    }

    return buf[2];  /* 状态码在第一个数据位置：对于读取命令，这里可能是状态或第一个数据字节 */
}


uint8_t Emm42_ReadPosition(uint8_t addr, int32_t *pos)
{
    uint8_t raw[5];  /* 符号(1) + 位置(4) */
    uint8_t status = Emm42_ReadCmd(addr, 0x36, raw, 5);

    if (pos) {
        int32_t val = (int32_t)((uint32_t)raw[1] << 24 |
                                (uint32_t)raw[2] << 16 |
                                (uint32_t)raw[3] << 8  |
                                (uint32_t)raw[4]);
        if (raw[0]) val = -val;  /* 符号字节非零表示负数 */
        *pos = val;
    }
    return status;
}


uint8_t Emm42_ReadSpeed(uint8_t addr, int16_t *rpm)
{
    uint8_t raw[3];  /* 符号(1) + 转速(2) */
    uint8_t status = Emm42_ReadCmd(addr, 0x35, raw, 3);

    if (rpm) {
        int16_t val = (int16_t)((uint16_t)raw[1] << 8 | raw[2]);
        if (raw[0]) val = -val;
        *rpm = val;
    }
    return status;
}


uint8_t Emm42_ReadEncoder(uint8_t addr, uint16_t *enc_val)
{
    uint8_t raw[2];
    uint8_t status = Emm42_ReadCmd(addr, 0x31, raw, 2);

    if (enc_val) {
        *enc_val = (uint16_t)((uint16_t)raw[0] << 8 | raw[1]);
    }
    return status;
}


uint8_t Emm42_ReadStatusFlag(uint8_t addr, uint8_t *status_flag)
{
    uint8_t raw[1];
    uint8_t status = Emm42_ReadCmd(addr, 0x3A, raw, 1);

    if (status_flag) {
        *status_flag = raw[0];
    }
    return status;
}
