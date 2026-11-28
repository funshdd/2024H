#include "BMI088.h"
#include <Ticker.h>//定时器

Ticker tick;
BMI088 bmi088_ins; // 创建一个BMI088结构体对象

//如果你出现了报错，可能是你ESP32库的问题
/*示例ESP32C3(使用定时器的方法读取数据)
硬件接线:
BMI088 SCL A5    SDI A7  SDO A6  CS(ACC_CS) A4 CS2(GYRO_CS) A3
BMI088 SCL A5    SDA A7  
如果串口没有输出，可能你的ESP32是使用USB通信的，你要打开CDC虚拟串口,如果是Arduino，那么这个开关在“工具”里
*/

// 定时器中断回调函数
void timerTask()
{
  BMI088_Get_Angle_Plus(&bmi088_ins);//获取角度
}

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  BMI088_init(&bmi088_ins);
	
	//ID校验
	while(BMI088_get_acc_id() != 0x1E){
		delay(1000);
		printf("acc id error!!!\n");
	}

	while(BMI088_get_gyro_id() != 0x0F){
		delay(1000);
		printf("gyro id error!!!\n");
	}
  //打开定时器
  tick.attach_ms(5, timerTask);
}

void loop() {
  // put your main code here, to run repeatedly:
		// printf("%d,%d,%d,%d,%d,%d\n", bmi088_ins.acc_x,bmi088_ins.acc_y,bmi088_ins.acc_z,bmi088_ins.gyro_x,bmi088_ins.gyro_y,bmi088_ins.gyro_z);//原始值
		printf("%.2f,%.2f,%.2f\n", bmi088_ins.pitch,bmi088_ins.roll,bmi088_ins.yaw);//显示欧拉角
		// printf("%.2f,%.2f,%.2f,%.2f\n",bmi088_ins.q0,bmi088_ins.q1,bmi088_ins.q2,bmi088_ins.q3);//显示四元数
}
