# BMI088驱动模块

该项目提供了基于STM32的BMI088姿态传感器驱动，有标准库有HAL库。

# 目录
-  一.修改硬件参数  
-  二.访问数据  
-  三.IIC模式  
-  四.SPI模式  
-  五.移植    
-  六.注意    
//////////////////////////////////////////////////////  
## 一.修改硬件参数
在函数int8_t BMI088_init(BMI088* _this)中可以修改BMI088的参数，如滤波器、采样率。  
注意事项:  
1.1.采样率越高，精度越低，但是响应更高，也就是在剧烈变化的情况下，角度可以很好的跟进。如果你的设备不需要剧烈运动，不需要太高的采样率。无人机一般是1K~500Hz，穿戴设备可以500Hz左右，超级慢的麦轮小车可以200Hz。  
1.2.滤波器变强，角度数据会越干净，但是会带来数据延时，这是一个基础的知识，加滤波器一定会导致波形相位延时。如果你不知道什么是相位延时，你可以查阅资料。  
1.3.量程会影响分辨率，比如有16bit的ADC，我们的加速度计量程是12g,那么加速度计分辨率就是12/65535 ，如果是3g，那么加速度计分辨率就是3/65535。可以发现量程越小，那么分辨率就越精细。
![image.png](https://raw.gitcode.com/user-images/assets/10449959/183ecc8c-9098-405d-9b17-bf19b65bdde8/image.png 'image.png')
在bmi088.h里可以修改通信iic地址(注意!!!你最好知道你在干什么,不是你修改了代码里的iic地址bmi088的iic地址就改变了，你改的只是通信地址)  
如果你要修改为SPI通信，非常简单，只需要把例程里的BMI088_USE_SPI置为1就行
![image.png](https://raw.gitcode.com/user-images/assets/10449959/78819ef7-ebac-42c7-a1f5-d0b27a96f828/image.png 'image.png')
## 二.访问数据  
你要访问的数据都在结构体BMI088里，如果你没有创建结构体，那么最好创建一个结构体如 BMI088 bmi088_ins;然后你只需要通过bmi088_ins.xxxx的方式即可获得结构体成员变量。如果你连这么简单的知识都不会，那么你可以不用看了。你全程ai吧,告诉ai"帮我使用这个驱动，并获取角度,然后在串口上打印出来，我使用的是SPI协议"
![image.png](https://raw.gitcode.com/user-images/assets/10449959/6b73ff43-a3f7-40ee-96f7-1ee01042a719/image.png 'image.png')
## 三.IIC模式 
<span style="font-size:20px;">*4.1* </span> 在iic模式下，必须把两个iic引脚模式配置为开漏模式并且芯片必须带有上拉电阻  
<span style="font-size:20px;">*4.2* </span>当你需要修改iic的地址的时候，记得给SDO低或高电平，然后修改BMI088.h里的BMI088_GYRO_I2C_ADDR宏定义和BMI088_ACC_I2C_ADDR,如图5  
<span style="font-size:20px;">*4.3* </span>当你使用iic模式的时候,记得把BMI088_USE_SPI置为0，如图5  
 <span style="color:#e60000;">图5  </span>
![image.png](https://raw.gitcode.com/user-images/assets/10449959/5a97be6d-6548-4c20-8b9c-1dcb9641eae6/image.png 'image.png')  
<span style="font-size:20px;">*4.4* </span>当你使用iic模式的时候,如果你购买的是图6的这个模块，你需要把这个电阻改到这个地方  
 <span style="color:#e60000;">图6  </span>
![iicmode.jpg](https://raw.gitcode.com/user-images/assets/10449959/190aabf7-ff8f-4437-8b12-fbbd16c5c3f7/iicmode.jpg 'iicmode.jpg')
## 四.SPI模式 
<span style="font-size:20px;">*5.1* </span>当你使用spi模式的时候,记得把SBMI088_USE_SPI置为1，如图5  
<span style="font-size:20px;">*5.2* </span>如果你要修改软件spi的引脚，那么请你到_MySPI_.h里进行修改，如图7   
<span style="font-size:20px;">*5.3* </span>当你想使用硬件spi的时候，只需要修改其中的宏定义如图9，比如BMI088_GYRO_WRITE_REG的宏定义里的bmi088_spi_write(0,reg,data)换为硬件的函数，一般官方的库都会提供对应的硬件iic或者spi接口    
 <span style="color:#e60000;">图7  </span>
![image.png](https://raw.gitcode.com/user-images/assets/10449959/ba125e7e-768a-4aea-9d80-2625cbb7e1eb/image.png 'image.png')
<span style="font-size:20px;">*5.4* </span>当你使用spi模式的时候,如果你购买的是图8的这个模块，你需要把这个电阻改到这个地方  
 <span style="color:#e60000;">图8  </span>
![spimode.jpg](https://raw.gitcode.com/user-images/assets/10449959/e7d209ac-700b-4d9d-a759-8f83671c26f1/spimode.jpg 'spimode.jpg')
## 五.移植  
移植比较简单在BMI088.c的顶部，直接给我提供对应的读写寄存器接口函数即可，这样可以很容易移植和替换为硬件IIC或硬件SPI，如果你不知道怎么做，那就问AI，如"帮我写一个AT32的硬件SPI读写寄存器函数，写寄存器函数形参有两个(寄存器，数据)......."，然后替换掉我的宏定义的函数即可。  
 <span style="color:#e60000;">图9  </span>
![image.png](https://raw.gitcode.com/user-images/assets/10449959/bbfd6655-a220-4135-ba31-36537c05917c/image.png 'image.png')
## 六.注意
不要根据三个欧拉角来判断传感器的性能，不同的算法，会带来不同的效果。  
判断要根据传感器的原始数据来进行判断，然后进行温度测试，应力测试，震动测试.....看看原始数据是否偏离正常值很多。比如使用热风枪吹姿态传感器，然后看看它的陀螺仪是不是在漂移，漂移多少。