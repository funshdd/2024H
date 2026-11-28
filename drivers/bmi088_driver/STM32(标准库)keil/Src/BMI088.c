#include "BMI088.h"
#include "stdint.h"
#include "stdio.h"
#include "_MySPI_.h"
#include "_MyI2C_.h"
#include "math.h"
#include <stdlib.h>
#include "generic.h" 

i2cbus_struct bmi088_acc_bus_ins;
i2cbus_struct bmi088_gyro_bus_ins;

#if BMI088_USE_SPI
    //CS1=加速度片选，CS2=陀螺仪片选
    static void bmi088_spi_write(uint8_t is_acc,uint8_t reg,uint8_t data)
    {
        if(is_acc)
            MYSPI_CS_WRITE(0);
        else
            MYSPI_CS2_WRITE(0);

        MySPI_WriteReg(reg,data);
        // 写完必须拉高对应CS
        if(is_acc)
            MYSPI_CS_WRITE(1);
        else
            MYSPI_CS2_WRITE(1);
    }

    // 单字节读封装：加速度多读1字节丢弃哑字节，陀螺仪正常读
    static uint8_t bmi088_spi_read(uint8_t is_acc,uint8_t reg)
    {
        uint8_t ret_data = 0;
        if(is_acc)
        {
            uint8_t temp_buf[2] = {0};
            MYSPI_CS_WRITE(0);
            // 加速度读：地址+2字节（哑字节+真实数据）
            My_SPI_ReadWriteByte(reg | 0x80);
            temp_buf[0] = My_SPI_ReadWriteByte(0x00); // Dummy哑字节，丢弃
            temp_buf[1] = My_SPI_ReadWriteByte(0x00); // 有效寄存器数据
            MYSPI_CS_WRITE(1);
            ret_data = temp_buf[1];
        }
        else
        {
            MYSPI_CS2_WRITE(0);
            ret_data = MySPI_ReadReg(reg);
            MYSPI_CS2_WRITE(1);
        }
        return ret_data;
    }

    // 连续读封装：加速度长度+1，自动跳过首字节哑字节
    static void bmi088_spi_read_continuous(uint8_t is_acc,uint8_t reg,uint8_t len,uint8_t *buf)
    {
        if(is_acc)
        {
            uint8_t temp_buf[8] = {0}; // 最大6字节加速度+1哑字节，预留8字节
            MYSPI_CS_WRITE(0);
            // 发送读地址，读取 len+1 字节（首字节dummy）
            My_SPI_ReadWriteByte(reg | 0x80);
            for(uint8_t i = 0; i < len + 1; i++)
            {
                temp_buf[i] = My_SPI_ReadWriteByte(0x00);
            }
            MYSPI_CS_WRITE(1);
            // 拷贝有效数据：跳过temp_buf[0]哑字节
            for(uint8_t i = 0; i < len; i++)
            {
                buf[i] = temp_buf[i + 1];
            }
        }
        else
        {
            MYSPI_CS2_WRITE(0);
            MySPI_ReadReg_Continue(reg, len, buf);
            MYSPI_CS2_WRITE(1);
        }
    }

    #define BMI088_ACC_WRITE_REG(reg,data) bmi088_spi_write(1,reg,data)
    #define BMI088_ACC_READ_REG(reg) bmi088_spi_read(1,reg)
    #define BMI088_ACC_READ_REG_CONTINUE(reg,len,buf) bmi088_spi_read_continuous(1,reg,len,buf)

    #define BMI088_GYRO_WRITE_REG(reg,data) bmi088_spi_write(0,reg,data)
    #define BMI088_GYRO_READ_REG(reg) bmi088_spi_read(0,reg)
    #define BMI088_GYRO_READ_REG_CONTINUE(reg,len,buf) bmi088_spi_read_continuous(0,reg,len,buf)
#else
    #define BMI088_ACC_WRITE_REG(reg,data) MYI2C_Write_Reg(&bmi088_acc_bus_ins,reg,data)
    #define BMI088_ACC_READ_REG(reg) MYI2C_Read_Reg(&bmi088_acc_bus_ins,reg)
    #define BMI088_ACC_READ_REG_CONTINUE(reg,len,buf) MYI2C_Read_Reg_Continue(&bmi088_acc_bus_ins,reg,len,buf)

    #define BMI088_GYRO_WRITE_REG(reg,data) MYI2C_Write_Reg(&bmi088_gyro_bus_ins,reg,data)
    #define BMI088_GYRO_READ_REG(reg) MYI2C_Read_Reg(&bmi088_gyro_bus_ins,reg)
    #define BMI088_GYRO_READ_REG_CONTINUE(reg,len,buf) MYI2C_Read_Reg_Continue(&bmi088_gyro_bus_ins,reg,len,buf)
#endif
#define BMI088_DELAY_MS(x) Delay_ms(x)


///////////////////////////////////////////////////////////////////////////////
#define BMI088_ACC_CHIP_ID 0x00
#define BMI088_GYRO_CHIP_ID 0x00

#define BMI088_ACC_Z_MSB 0x17
#define BMI088_ACC_Z_LSB 0x16
#define BMI088_ACC_Y_MSB 0x15
#define BMI088_ACC_Y_LSB 0x14
#define BMI088_ACC_X_MSB 0x13
#define BMI088_ACC_X_LSB 0x12
#define BMI088_ACC_CONF 0x40
#define BMI088_ACC_RANGE 0x41
#define BMI088_ACC_PWR_CONF 0x7C
#define BMI088_ACC_PWR_CTRL 0x7D
#define BMI088_ACC_SOFTRESET 0x7E

#define BMI088_GYRO_RANGE 0x0F
#define BMI088_GYRO_BANDWIDTH 0x10
#define BMI088_GYRO_LPM1 0x11
#define BMI088_GYRO_SOFTRESET 0x14
#define BMI088_GYRO_RATE_Z_MSB 0x07
#define BMI088_GYRO_RATE_Z_LSB 0x06
#define BMI088_GYRO_RATE_Y_MSB 0x05
#define BMI088_GYRO_RATE_Y_LSB 0x04
#define BMI088_GYRO_RATE_X_MSB 0x03
#define BMI088_GYRO_RATE_X_LSB 0x02

typedef enum{//加速度计采样率
    ACC_RATE_12_5Hz = 0x05,
    ACC_RATE_25Hz = 0x06,
    ACC_RATE_50Hz = 0x07,
    ACC_RATE_100Hz = 0x08,
    ACC_RATE_200Hz = 0x09,
    ACC_RATE_400Hz = 0x0A,
    ACC_RATE_800Hz = 0x0B,
    ACC_RATE_1600Hz = 0x0C,

    ACC_FILTER_STRONGH = (0x08 << 4),//强滤波
    ACC_FILTER_MEDIUM = (0x09 << 4),//中滤波
    ACC_FILTER_NORMAL = (0x0A << 4),//弱滤波
}BMI088_ACC_CONF_TypeDef;

typedef enum{//加速度计量程
    ACC_RANGE_3G= 0x00,
    ACC_RANGE_6G= 0x01,
    ACC_RANGE_12G= 0x02,
    ACC_RANGE_24G= 0x03,
}BMI088_ACC_RANGE_TypeDef;

typedef enum{//陀螺仪量程
    GYRO_RANGE_2000 = 0x00,
    GYRO_RANGE_1000 = 0x01,
    GYRO_RANGE_500 = 0x02,
    GYRO_RANGE_250 = 0x03,
    GYRO_RANGE_125 = 0x04,
}BMI088_GYRO_RANGE_TypeDef;

typedef enum{//陀螺仪采样率(采样率,带宽)
    GYRO_RATE_2000_532 = 0x00,
    GYRO_RATE_2000_230 = 0x01,
    GYRO_RATE_1000_116 = 0x02,
    GYRO_RATE_400_47 = 0x03,
    GYRO_RATE_200_23 = 0x04,
    GYRO_RATE_100_12 = 0x05,
    GYRO_RATE_200_64 = 0x06,
    GYRO_RATE_100_32 = 0x07,
}BMI088_GYRO_RATE_TypeDef;

typedef struct
{
    BMI088_ACC_CONF_TypeDef acc_rate;    //加速度计采样率
    BMI088_ACC_RANGE_TypeDef acc_range;  //加速度计量程
    BMI088_ACC_CONF_TypeDef acc_filter;  //加速度计滤波

    BMI088_GYRO_RANGE_TypeDef gyro_range;//陀螺仪量程
    BMI088_GYRO_RATE_TypeDef gyro_rate;  //陀螺仪采样率&带宽
}BMI088_Init_Typedef;

///////////////////////////////////////////////////////////////////////////////////
static float bmi088_gyroScale;     // 角速度量程缩放因子 raw -> rad/s
static float bmi088_accelScale;    // 加速度计量程缩放因子 raw -> g
static float bmi088_dt_acc;        // 加速度计采样周期(s) 自动由配置生成
static float bmi088_dt_gyro;       // 陀螺仪采样周期(s) 自动由配置生成

static void bmi088_register_init(BMI088_Init_Typedef* _this)
{
    float temp_acc_scale;
    float temp_gyro_scale;
	
	  BMI088_DELAY_MS(100);

    //加速度计复位:写0xB6到0x7E,复位后至少延时1ms
    BMI088_ACC_WRITE_REG(BMI088_ACC_SOFTRESET,0xB6);
    BMI088_DELAY_MS(50);

    //陀螺仪复位:写0xB6到0x14,复位后至少延时30ms
    BMI088_GYRO_WRITE_REG(BMI088_GYRO_SOFTRESET,0xB6);
    BMI088_DELAY_MS(50);

    switch (_this->acc_rate)
    {
        case ACC_RATE_12_5Hz:  bmi088_dt_acc = 1.0f / 12.5f;   break;
        case ACC_RATE_25Hz:    bmi088_dt_acc = 1.0f / 25.0f;    break;
        case ACC_RATE_50Hz:    bmi088_dt_acc = 1.0f / 50.0f;    break;
        case ACC_RATE_100Hz:   bmi088_dt_acc = 1.0f / 100.0f;   break;
        case ACC_RATE_200Hz:   bmi088_dt_acc = 1.0f / 200.0f;   break;
        case ACC_RATE_400Hz:   bmi088_dt_acc = 1.0f / 400.0f;   break;
        case ACC_RATE_800Hz:   bmi088_dt_acc = 1.0f / 800.0f;   break;
        case ACC_RATE_1600Hz:  bmi088_dt_acc = 1.0f / 1600.0f;  break;
        default: bmi088_dt_acc = 0.01f; //默认100Hz
    }

    switch (_this->gyro_rate)
    {
        case GYRO_RATE_2000_532:
        case GYRO_RATE_2000_230:
            bmi088_dt_gyro = 1.0f / 2000.0f; break;
        case GYRO_RATE_1000_116:
            bmi088_dt_gyro = 1.0f / 1000.0f; break;
        case GYRO_RATE_400_47:
            bmi088_dt_gyro = 1.0f / 400.0f; break;
        case GYRO_RATE_200_23:
        case GYRO_RATE_200_64:
            bmi088_dt_gyro = 1.0f / 200.0f; break;
        case GYRO_RATE_100_12:
        case GYRO_RATE_100_32:
            bmi088_dt_gyro = 1.0f / 100.0f; break;
        default: bmi088_dt_gyro = 0.005f; //默认200Hz
    }

    switch (_this->acc_range)
    {
        case ACC_RANGE_3G:
            temp_acc_scale = 4096.0f;
            break;
        case ACC_RANGE_6G:
            temp_acc_scale = 2048.0f;
            break;
        case ACC_RANGE_12G:
            temp_acc_scale = 1024.0f;
            break;
        case ACC_RANGE_24G:
            temp_acc_scale = 512.0f;
            break;
        default:
            temp_acc_scale = 1024.0f;
            break;
    }

    switch (_this->gyro_range)
    {
        case GYRO_RANGE_125:
            temp_gyro_scale = 262.4f;
            break;
        case GYRO_RANGE_250:
            temp_gyro_scale = 131.2f;
            break;
        case GYRO_RANGE_500:
            temp_gyro_scale = 65.6f;
            break;
        case GYRO_RANGE_1000:
            temp_gyro_scale = 32.8f;
            break;
        case GYRO_RANGE_2000:
            temp_gyro_scale = 16.4f;
            break;
        default:
            temp_gyro_scale = 16.4f;
            break;
    }
    bmi088_accelScale = 1.0f / temp_acc_scale;
    bmi088_gyroScale  = 0.0174533f / temp_gyro_scale; // deg -> rad

    //加速度计
    BMI088_ACC_WRITE_REG(BMI088_ACC_SOFTRESET,0xB6);
    BMI088_DELAY_MS(10);
    BMI088_ACC_WRITE_REG(BMI088_ACC_CONF,_this->acc_rate | _this->acc_filter);
    BMI088_DELAY_MS(1);
    BMI088_ACC_WRITE_REG(BMI088_ACC_RANGE,_this->acc_range);
    BMI088_DELAY_MS(1);
    BMI088_ACC_WRITE_REG(BMI088_ACC_PWR_CONF,0x00);
    BMI088_DELAY_MS(1);
    BMI088_ACC_WRITE_REG(BMI088_ACC_PWR_CTRL,0x04);
    BMI088_DELAY_MS(50);

    //陀螺仪
    BMI088_GYRO_WRITE_REG(BMI088_GYRO_SOFTRESET,0xB6);
    BMI088_DELAY_MS(50);
    BMI088_GYRO_WRITE_REG(BMI088_GYRO_RANGE,_this->gyro_range);
    BMI088_DELAY_MS(1);
    BMI088_GYRO_WRITE_REG(BMI088_GYRO_BANDWIDTH,_this->gyro_rate);
    BMI088_DELAY_MS(1);
    BMI088_GYRO_WRITE_REG(BMI088_GYRO_LPM1,0x00);
    BMI088_DELAY_MS(50);
}

int8_t BMI088_init(BMI088* _this)
{    
    _this->q0 = 1.0f;
	_this->q1 = 0.0f;
	_this->q2 = 0.0f;
	_this->q3 = 0.0f;
	
		
	    //初始化三轴速度为0
    _this->vel_x = 0.0f;
    _this->vel_y = 0.0f;
    _this->vel_z = 0.0f;

    // 初始化陀螺仪零偏为0（校准完成后会被覆盖）
    _this->gyro_zero_x = 0;
    _this->gyro_zero_y = 0;
    _this->gyro_zero_z = 0;

    // 初始化欧拉角为0
    _this->yaw   = 0.0f;
    _this->roll  = 0.0f;
    _this->pitch = 0.0f;
#if BMI088_USE_SPI//如果是spi模式
    MySPI_Init();
#else
    MyI2C_Init(&bmi088_acc_bus_ins,
        GPIOA, GPIO_Pin_5,
        GPIOA, GPIO_Pin_7,
        BMI088_ACC_I2C_ADDR, 2);
    MyI2C_Init(&bmi088_gyro_bus_ins,
        GPIOA, GPIO_Pin_5,
        GPIOA, GPIO_Pin_7,
        BMI088_GYRO_I2C_ADDR, 2);
#endif
    
    BMI088_Init_Typedef bmi088_init_struct;
    bmi088_init_struct.acc_rate    = ACC_RATE_100Hz;//加速度计采样率
    bmi088_init_struct.acc_range   = ACC_RANGE_12G;//加速度计量程
    bmi088_init_struct.acc_filter  = ACC_FILTER_NORMAL;//加速度计硬件滤波器
    bmi088_init_struct.gyro_range  = GYRO_RANGE_2000;//陀螺仪量程
    bmi088_init_struct.gyro_rate   = GYRO_RATE_200_23;//陀螺仪采样率
    bmi088_register_init(&bmi088_init_struct);

    //ID校验
    uint8_t acc_id  = BMI088_get_acc_id();
    uint8_t gyro_id = BMI088_get_gyro_id();
    if(acc_id != 0x1e || gyro_id != 0x0F)
        return -1;
    return 0;
}

void BMI088_Get_raw_data(BMI088* _this)
{
    uint8_t dat[6];

    BMI088_ACC_READ_REG_CONTINUE(BMI088_ACC_X_LSB, 6, dat);
    _this->acc_x = (int16_t)(((uint16_t)dat[1] << 8 | dat[0]));
    _this->acc_y = (int16_t)(((uint16_t)dat[3] << 8 | dat[2]));
    _this->acc_z = (int16_t)(((uint16_t)dat[5] << 8 | dat[4]));

    BMI088_GYRO_READ_REG_CONTINUE(BMI088_GYRO_RATE_X_LSB, 6, dat);
    _this->gyro_x = (int16_t)((uint16_t)dat[1] << 8 | dat[0]);
    _this->gyro_y = (int16_t)((uint16_t)dat[3] << 8 | dat[2]);
    _this->gyro_z = (int16_t)((uint16_t)dat[5] << 8 | dat[4]);

    _this->gyro_x -= _this->gyro_zero_x;
    _this->gyro_y -= _this->gyro_zero_y;
    _this->gyro_z -= _this->gyro_zero_z;
}

#define bmi088_INTEGRAL_LIMIT  0.5f
#define bmi088_ACC_GATE_LOW    0.81f    // 加速度模长平方下限(≈0.9g)，低于此视为失重/加减速
#define bmi088_ACC_GATE_HIGH   1.21f    // 加速度模长平方上限(≈1.1g)，高于此视为大过载/震动
#define bmi088_INTEGRAL_DECAY  0.9f     // 运动期间积分项每采样衰减系数
// 快速平方根倒数算法
static inline float invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));  // 一次牛顿迭代
    return y;
}
static float constrain(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    else if (value > max_val) return max_val;
    else return value;
}

// Mahony互补滤波，支持陀螺仪/加速度计不同采样周期dt
void BMI088_Get_Angle_Plus(BMI088* _this)
{
    static float Kp, Ki;
    static float integralX = 0.0f, integralY = 0.0f, integralZ = 0.0f;
    static float unwrapped_yaw = 0.0f;
    static float last_yaw = 0.0f;
    static uint8_t first_run   = 1;
    static uint16_t startup_cnt = 0;   // 开机快速收敛计数器

    BMI088_Get_raw_data(_this);

    float new_ax = (float)_this->acc_x * bmi088_accelScale;
    float new_ay = (float)_this->acc_y * bmi088_accelScale;
    float new_az = (float)_this->acc_z * bmi088_accelScale;
    float new_gx = (float)_this->gyro_x * bmi088_gyroScale;
    float new_gy = (float)_this->gyro_y * bmi088_gyroScale;
    float new_gz = (float)_this->gyro_z * bmi088_gyroScale;

    static float ax_buf = 0, ay_buf = 0, az_buf = 0;

    ax_buf = new_ax;
    ay_buf = new_ay;
    az_buf = new_az;

    float accMag = ax_buf * ax_buf + ay_buf * ay_buf + az_buf * az_buf;

    // 开机前200次：大Kp更相信加速度计，姿态快速收敛到重力方向
    if(startup_cnt < 200){
        Kp = 8.0f;
        Ki = 0.005f;
        startup_cnt++;
    }else{
        Kp = 1.2f;
        Ki = 0.04f;
    }

    //仅当加速度模长接近1g(静止/匀速)时信任加速度计，计算重力误差、积分校正
    if (accMag > bmi088_ACC_GATE_LOW && accMag < bmi088_ACC_GATE_HIGH)
    {
        float recipNorm = invSqrt(accMag);
        float ax_norm = ax_buf * recipNorm;
        float ay_norm = ay_buf * recipNorm;
        float az_norm = az_buf * recipNorm;

        float vx = 2.0f * (_this->q1 * _this->q3 - _this->q0 * _this->q2);
        float vy = 2.0f * (_this->q0 * _this->q1 + _this->q2 * _this->q3);
        float vz = _this->q0 * _this->q0 - _this->q1 * _this->q1 - _this->q2 * _this->q2 + _this->q3 * _this->q3;

        float ex = ay_norm * vz - az_norm * vy;
        float ey = az_norm * vx - ax_norm * vz;
        float ez = ax_norm * vy - ay_norm * vx;

        if (Ki > 0.0f)
        {
            integralX += ex * bmi088_dt_acc;
            integralY += ey * bmi088_dt_acc;
            integralZ += ez * bmi088_dt_acc;

            integralX = constrain(integralX, -bmi088_INTEGRAL_LIMIT, bmi088_INTEGRAL_LIMIT);
            integralY = constrain(integralY, -bmi088_INTEGRAL_LIMIT, bmi088_INTEGRAL_LIMIT);
            integralZ = constrain(integralZ, -bmi088_INTEGRAL_LIMIT, bmi088_INTEGRAL_LIMIT);
        }

        new_gx += Kp * ex;
        new_gy += Kp * ey;
        new_gz += Kp * ez;
    }
    else
    {
        // 运动/失重期间衰减积分项，避免污染零偏估计
        integralX *= bmi088_INTEGRAL_DECAY;
        integralY *= bmi088_INTEGRAL_DECAY;
        integralZ *= bmi088_INTEGRAL_DECAY;
    }

    new_gx += Ki * integralX;
    new_gy += Ki * integralY;
    new_gz += Ki * integralZ;

    //四元数微分使用陀螺仪采样间隔 dt_gyro
    float qDot0 = 0.5f * (-_this->q1 * new_gx - _this->q2 * new_gy - _this->q3 * new_gz);
    float qDot1 = 0.5f * (_this->q0 * new_gx + _this->q2 * new_gz - _this->q3 * new_gy);
    float qDot2 = 0.5f * (_this->q0 * new_gy - _this->q1 * new_gz + _this->q3 * new_gx);
    float qDot3 = 0.5f * (_this->q0 * new_gz + _this->q1 * new_gy - _this->q2 * new_gx);

    _this->q0 += qDot0 * bmi088_dt_gyro;
    _this->q1 += qDot1 * bmi088_dt_gyro;
    _this->q2 += qDot2 * bmi088_dt_gyro;
    _this->q3 += qDot3 * bmi088_dt_gyro;

    float norm = invSqrt(_this->q0 * _this->q0 + _this->q1 * _this->q1 + _this->q2 * _this->q2 + _this->q3 * _this->q3);
    _this->q0 *= norm;
    _this->q1 *= norm;
    _this->q2 *= norm;
    _this->q3 *= norm;

    //四元数转欧拉角(deg)
    _this->roll  = atan2f(2.0f * (_this->q0 * _this->q1 + _this->q2 * _this->q3),
                          1.0f - 2.0f * (_this->q1 * _this->q1 + _this->q2 * _this->q2)) * 57.29578f;

    _this->pitch = asinf(2.0f * (_this->q0 * _this->q2 - _this->q3 * _this->q1)) * 57.29578f;

    float current_yaw = atan2f(2.0f * (_this->q0 * _this->q3 + _this->q1 * _this->q2),
                               1.0f - 2.0f * (_this->q2 * _this->q2 + _this->q3 * _this->q3)) * 57.29578f;

    //yaw解卷绕
    if (first_run)
    {
        unwrapped_yaw = current_yaw;
        last_yaw = current_yaw;
        first_run = 0;
    }
    else
    {
        float diff = current_yaw - last_yaw;
        if (diff > 180.0f) diff -= 360.0f;
        else if (diff < -180.0f) diff += 360.0f;
        unwrapped_yaw += diff;
        last_yaw = current_yaw;
    }
    _this->yaw = unwrapped_yaw;
}

void BMI088_Scan_Add()
{
    printf("ACC:I2C_ADDR=0x%02X\n",MYI2C_Add_Scan(&bmi088_acc_bus_ins));
    printf("GYRO:I2C_ADDR=0x%02X\n",MYI2C_Add_Scan(&bmi088_gyro_bus_ins));
    BMI088_DELAY_MS(1000);
}

void bmi088_suspend()
{
    BMI088_ACC_WRITE_REG(BMI088_ACC_PWR_CONF,0x03);
}

uint8_t BMI088_get_acc_id()
{
    return BMI088_ACC_READ_REG(BMI088_ACC_CHIP_ID);
}

uint8_t BMI088_get_gyro_id()
{
    return BMI088_GYRO_READ_REG(BMI088_GYRO_CHIP_ID);
}

//BMI088软件校准(以一定的频率执行该函数)
//return 0:校准成功 return 1:校准中
#define BMI088_CALIBRATION_LEVEL 2   // 校准完成阈值(补偿后残差LSB)，残差小于该值即校准成功
uint8_t BMI088_calibration(BMI088* _this,uint16_t sample_count){
    static uint16_t i = 0;
    static int32_t  gx_sum=0, gy_sum=0, gz_sum = 0;

    BMI088_Get_raw_data(_this);   // 内部已 gyro -= gyro_zero, 读到的是补偿后残差

    gx_sum += _this->gyro_x;
    gy_sum += _this->gyro_y;
    gz_sum += _this->gyro_z;
    i++;

    if(i >= sample_count){
        i = 0;
        int16_t gx_ave = (int16_t)(gx_sum / sample_count);   // 本批补偿后残差均值
        int16_t gy_ave = (int16_t)(gy_sum / sample_count);
        int16_t gz_ave = (int16_t)(gz_sum / sample_count);
        gx_sum = 0;
        gy_sum = 0;
        gz_sum = 0;

        // 迭代补偿: 把本批残差并入零偏(即"应用零偏后再测")
        _this->gyro_zero_x += gx_ave;
        _this->gyro_zero_y += gy_ave;
        _this->gyro_zero_z += gz_ave;

        // 残差已收敛到阈值内 -> 校准成功; 否则继续卡死下一批, 直到补偿到位
        if(abs(gx_ave) <= BMI088_CALIBRATION_LEVEL &&
           abs(gy_ave) <= BMI088_CALIBRATION_LEVEL &&
           abs(gz_ave) <= BMI088_CALIBRATION_LEVEL){
            return 0;
        }
    }
    return 1;
}
