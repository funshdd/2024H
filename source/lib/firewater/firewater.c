/**
  ******************************************************************************
  * @file    lib/firewater/firewater.c
  * @brief   FireWater 组帧库实现（纯格式化，不依赖串口）
  ******************************************************************************
  */

#include "firewater.h"

#include <stdio.h>

/** @brief 数值安全范围：超过这个量级的数一律当 0（NaN/Inf 也走这里） */
#define FW_VALUE_LIMIT      1.0e9f

/**
  * @brief  把一个数整理成"可以打印"的形态
  * @note   -0.00 这种负零在上位机上看着别扭，且某些解析器会显示成 -0，
  *         这里按当前精度把它归零；NaN / Inf 同样归零。
  */
static float Fw_Clean(float Value, uint8_t Precision)
{
    float tiny = 0.5f;
    uint8_t i;

    /* tiny = 0.5 * 10^-Precision：比它小的数四舍五入后就是 0.00 */
    for (i = 0U; i < Precision; i++)
    {
        tiny *= 0.1f;
    }

    if ((Value > -FW_VALUE_LIMIT) && (Value < FW_VALUE_LIMIT))
    {
        if ((Value > -tiny) && (Value < tiny))
        {
            return 0.0f;
        }

        return Value;
    }

    return 0.0f;
}

uint16_t FW_FormatLine(char *Buf, uint16_t Size, const float *Values,
                       uint8_t Count, uint8_t Precision)
{
    uint16_t pos = 0U;
    uint8_t i;

    if ((Buf == 0) || (Values == 0) || (Count == 0U) ||
        (Count > FW_MAX_CHANNELS) || (Size < 4U))
    {
        return 0U;
    }

    if (Precision > FW_MAX_PRECISION)
    {
        Precision = FW_MAX_PRECISION;
    }

    Buf[0] = '\0';

    for (i = 0U; i < Count; i++)
    {
        int n;
        uint16_t remain = (uint16_t)(Size - pos);
        float v = Fw_Clean(Values[i], Precision);

        if (remain < 2U)
        {
            return 0U;
        }

        if (i == 0U)
        {
            n = snprintf(&Buf[pos], (size_t)remain, "%.*f",
                         (int)Precision, (double)v);
        }
        else
        {
            n = snprintf(&Buf[pos], (size_t)remain, ",%.*f",
                         (int)Precision, (double)v);
        }

        /* n < 0 = 格式化失败；n >= remain = 被截断 */
        if ((n < 0) || ((uint32_t)n >= (uint32_t)remain))
        {
            Buf[0] = '\0';
            return 0U;
        }

        pos = (uint16_t)(pos + (uint16_t)n);
    }

    /* 结尾 '\n' + '\0' */
    if ((uint32_t)(pos + 2U) > (uint32_t)Size)
    {
        Buf[0] = '\0';
        return 0U;
    }

    Buf[pos] = '\n';
    pos++;
    Buf[pos] = '\0';

    return pos;
}

uint8_t FW_SendLine(FW_WriteFn Write, const float *Values,
                    uint8_t Count, uint8_t Precision)
{
    char line[FW_MAX_LINE];
    uint16_t n;

    if (Write == 0)
    {
        return 0U;
    }

    n = FW_FormatLine(line, (uint16_t)sizeof(line), Values, Count, Precision);
    if (n == 0U)
    {
        return 0U;
    }

    return (Write(line, n) != 0U) ? 1U : 0U;
}
