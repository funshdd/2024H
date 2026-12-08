/**
  ******************************************************************************
  * @file    lib/firewater/firewater.h
  * @brief   FireWater 组帧库（VOFA+ 的 FireWater 协议 = 一行 ASCII、逗号分隔）
  *
  *          协议格式：
  *
  *              ch0,ch1,ch2,...,chN-1\n
  *              例：-12.34,5.67,89.01\n
  *
  *          上位机（VOFA+）里选 **FireWater** 协议、串口波特率配套、
  *          通道数 = 这里的 Count，就能直接出波形。
  *
  *          ★ 两条流不能混在一起：VOFA+ 的 FireWater 是"每行一组固定通道"，
  *            这一帧 3 通道、下一帧 6 通道，它会把两边错位接到同一组变量上。
  *            所以本工程里"IMU 原始数据流"和"姿态流"是互斥的（见 main.c）。
  *
  *          本库只负责"把 float 拼成一行"，不碰串口、不依赖任何 BSP：
  *          发送用调用者给的 FW_WriteFn，方便整帧丢弃、也方便在 PC 上测试。
  ******************************************************************************
  */

#ifndef __FIREWATER_H
#define __FIREWATER_H

#include <stdint.h>

/** @brief 一帧最大长度（含 '\n' 和结尾 '\0'）：8 通道 3 位小数约 80 字节 */
#define FW_MAX_LINE         128U

/** @brief 最多通道数 */
#define FW_MAX_CHANNELS     16U

/** @brief 小数位上限 */
#define FW_MAX_PRECISION    6U

/**
  * @brief 发送回调
  * @param Buf 整帧数据（含 '\n'，不保证以 '\0' 结尾）
  * @param Len 整帧长度
  * @retval 1 = 已经排进发送队列；0 = 缓冲不够，**整帧丢弃**
  * @note  本库只调用一次；回调必须"要么全收、要么全丢"，
  *        不能发一半（半帧会让上位机解析出一个错误的点）。
  */
typedef uint8_t (*FW_WriteFn)(const char *Buf, uint16_t Len);

/**
  * @brief  把一组 float 拼成一行 FireWater 数据
  * @param  Buf       输出缓冲（建议 FW_MAX_LINE）
  * @param  Size      缓冲大小（含结尾 '\0'）
  * @param  Values    数值数组
  * @param  Count     通道数（1~FW_MAX_CHANNELS）
  * @param  Precision 小数位（0~6）
  * @retval 整帧长度（含 '\n'）；0 = 参数非法或缓冲不够（此时不要发）
  * @note   -0.00 会输出成 0.00；NaN / Inf 输出成 0.00，不会污染上位机。
  */
uint16_t FW_FormatLine(char *Buf, uint16_t Size, const float *Values,
                       uint8_t Count, uint8_t Precision);

/**
  * @brief  拼一帧并调用发送回调（内部缓冲 FW_MAX_LINE）
  * @retval 1 = 已整帧发出；0 = 参数非法 / 缓冲不够 / 回调拒收
  */
uint8_t FW_SendLine(FW_WriteFn Write, const float *Values,
                    uint8_t Count, uint8_t Precision);

#endif /* __FIREWATER_H */
