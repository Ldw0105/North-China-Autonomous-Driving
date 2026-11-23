/*LLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLL
【平    台】北京龙邱智能科技TC264DA核心板
【编    写】chiusir
【E-mail】chiusir@163.com
【软件版本】V1.1 版权所有，单位使用请先联系授权
【最后更新】2021年6月16日
【相关信息参考下列地址】
【网    站】http://www.lqist.cn
【淘宝店铺】http://longqiu.taobao.com
------------------------------------------------
【dev.env.】AURIX Development Studio1.4及以上版本
【Target 】 TC264DA/TC264D
【Crystal】 20.000Mhz
【SYS PLL】 200MHz
________________________________________________________________
基于iLLD_1_0_1_11_0底层程序,

使用例程的时候，建议采用没有空格的英文路径，
除了CIF为TC264DA独有外，其它的代码兼容TC264D
本库默认初始化了EMEM：512K，如果用户使用TC264D，注释掉EMEM_InitConfig()初始化函数。
工程下\Libraries\iLLD\TC26B\Tricore\Cpu\CStart\IfxCpu_CStart0.c第164行左右。
=================================================================
程序配套视频地址：https://space.bilibili.com/95313236
=================================================================
摄像头接口                  龙邱神眼模块
● 数据端口：P02.0-P02.7口，共8位，接摄像头的数据端口；
● SCCB端口：P11_2  P11_3
● 时钟像素：外部中断第0组：P00_4；
● 场信号：外部中断第3组：P15_1；
-----------------------------------------------------------------
推荐GPT12模块，共可以实现5路正交解码增量编码器（兼容带方向编码器）信号采集，任意选择四路即可；
P33_7, P33_6   龙邱TC母板编码器1 右轮
P02_8, P33_5   龙邱TC母板编码器2 左轮
P10_3, P10_1   龙邱TC母板编码器3
P20_3, P20_0   龙邱TC母板编码器4
-----------------------------------------------------------------
默认电机接口
使用GTM模块，ATOM四个通道可产生4*8共32路PWM，而且各自频率和占空比可调，推荐使用ATOM0的0-7通道；
第一组双路全桥驱动
P23_1         龙邱TC母板MOTOR1_P
P32_4         龙邱TC母板MOTOR1_N
P21_2         龙邱TC母板MOTOR2_P
P22_3         龙邱TC母板MOTOR2_N
第二组双路全桥驱动
P21_4         龙邱TC母板MOTOR3_P
P21_3         龙邱TC母板MOTOR3_N
P20_8         龙邱TC母板MOTOR4_P
P21_5         龙邱TC母板MOTOR4_N
-----------------------------------------------------------------
默认舵机接口
使用GTM模块，ATOM四个通道可产生4*8共32路PWM，而且各自频率和占空比可调，推荐使用ATOM2；
P33_10        龙邱TC母板舵机1
P33_13        龙邱TC母板舵机2
-----------------------------------------------------------------
 默认屏幕显示接口，用户可以使用TFT或者OLED模块
TFTSPI_CS     P20_14     龙邱TC母板 CS管脚 默认拉低，可以不用
TFTSPI_SCK    P20_11     龙邱TC母板 SPI SCK管脚
TFTSPI_SDI    P20_10     龙邱TC母板 SPI MOSI管脚
TFTSPI_DC     P20_12     龙邱TC母板 D/C管脚
TFTSPI_RST    P20_13     龙邱TC母板 RESET管脚
-----------------------------------------------------------------
OLED_CK       P20_14     龙邱TC母板OLED CK管脚
OLED_DI       P20_11     龙邱TC母板OLED DI管脚
OLED_RST      P20_10     龙邱TC母板OLED RST管脚
OLED_DC       P20_12     龙邱TC母板OLED DC管脚
OLED_CS       P20_13     龙邱TC母板OLED CS管脚 默认拉低，可以不用
----------------------------------------------------------------
默认按键接口
KEY0p         P22_0      龙邱TC母板上按键0
KEY1p         P22_1      龙邱TC母板上按键1
KEY2p         P22_2      龙邱TC母板上按键2
DSW0p         P33_9      龙邱TC母板上拨码开关0
DSW1p         P33_11     龙邱TC母板上拨码开关1
-----------------------------------------------------------------
默认LED接口
LED0p         P10_6      龙邱TC母板核心板上LED0 翠绿
LED1p         P10_5      龙邱TC母板核心板上LED1 蓝灯
LED2p         P20_6      龙邱TC母板上LED0
LED3p         P20_7      龙邱TC母板上LED1
-----------------------------------------------------------------
默认蜂鸣器接口
BEEPp         P33_8      龙邱TC母板上蜂鸣器接口
-----------------------------------------------------------------
定时器
有两个CCU6模块  每个模块有两个独立定时器  触发定时器中断
推荐使用CCU6模块，STM用作系统时钟或者延时；
QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ*/
#include "../Driver/LQ_GPIO.h"
#include <IfxCpu.h>
#include <IfxScuCcu.h>
#include <IfxScuWdt.h>
#include <IfxStm.h>
#include <IfxStm_reg.h>
#include <stdio.h>
#include "LQ_TFT18.h"
#include "src/APP/LQ_ADC_test.h"
#include "src/APP/LQ_Atom_Motor.h"
#include "src/APP/LQ_CAMERA.h"
#include "src/APP/LQ_EEPROM_TEST.h"
#include "src/APP/LQ_FFT_TEST.h"
#include "src/APP/LQ_GPIO_ExInt.h"
#include "src/APP/LQ_GPIO_KEY.h"
#include "src/APP/LQ_GPIO_LED.h"
#include "src/APP/LQ_GPT_mini512.h"
#include "src/APP/LQ_I2C_9AX.h"
#include "src/APP/LQ_I2C_VL53.h"
#include "src/APP/LQ_ICM20602.h"
#include "src/APP/LQ_OLED096.h"
#include "src/APP/LQ_STM_Timer.h"
#include "src/APP/LQ_TFT18.h"
#include "src/APP/LQ_Tim_InputCature.h"
#include "src/APP/LQ_Tom_Servo.h"
#include "src/APP/LQ_UART_Bluetooth.h"
#include "src/Driver/include.h"
#include "src/Driver/LQ_STM.h"
#include "src/Driver/LQ_UART.h"
#include "src/User/LQ_MotorServo.h"
#include "LQ_ImageProcess.h"
#include "LQ_PID.h"
#include "LQ_CCU6.h"
#include "LQ_TFT18.h"
#include "LQ_TFT2.h"
#include "LQ_IIC_Gyro.h"
#include "src/Driver/LQ_ADC.h"
#include "LQ_MotorServo.h"
#include "LQ_UART.h"
#include "src/User/tc264_usb_bench.h"

App_Cpu0 g_AppCpu0;                       // brief CPU 0 global data
IfxCpu_mutexLock mutexCpu0InitIsOk = 1;   // CPU0 初始化完成标志位
volatile char mutexCpu0TFTIsOk=0;         // CPU1 0占用/1释放 TFT

uint8_t running_flag=0;
uint8_t start[5]={0x42, 0x06, 0x05, 0x11, 0x5E};
uint8_t stop[5]={0x42, 0x06, 0x05, 0xAA, 0xF7};
char data[1];
char data1[1];
char data2[1];
char data3[1];
char data4[1];
char data5[1];
uint16_t BUZZ_Time=0;//蜂鸣器发声时长（0.5ms)
unsigned short BatVol=0;//电池电压

//extern pid_param_t BalDirgyro_PID;
pid_param_t LSpeed_PID;
pid_param_t RSpeed_PID;

/*************************************************************************
*  函数名称：int core0_main (void)
*  功能说明：CPU0主函数
*  参数说明：无
*  函数返回：无
*  修改时间：2020年3月10日
*  备    注：
*************************************************************************/
int core0_main(void)
{
    return tc264_usb_bench_main();
}

int lq_legacy_core0_main (void)
{
	// 关闭CPU总中断
	IfxCpu_disableInterrupts();

	// 关闭看门狗，如果不设置看门狗喂狗需要关闭
	IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
	IfxScuWdt_disableSafetyWatchdog(IfxScuWdt_getSafetyWatchdogPassword());

	// 读取总线频率
	g_AppCpu0.info.pllFreq = IfxScuCcu_getPll2Frequency();
	g_AppCpu0.info.cpuFreq = IfxScuCcu_getCpuFrequency(IfxCpu_getCoreIndex());
	g_AppCpu0.info.sysFreq = IfxScuCcu_getSpbFrequency();
	g_AppCpu0.info.stmFreq = IfxStm_getFrequency(&MODULE_STM0);

	//LED、KEY初始化
	GPIO_LED_Init();
    GPIO_KEY_Init();
    //蜂鸣器初始化
    PIN_InitConfig(P33_8, PIN_MODE_OUTPUT, 0);
    ADC_InitConfig(ADC7, 500000);


	TFTSPI_Init(1);               // TFT1.8初始化0:横屏  1：竖屏
	TFTSPI_CLS(u16BLACK);         // 清屏
	TFTSPI_P8X16Str(3,2,"STOPPING..",u16WHITE,u16RED);

	// 串口P00.0管脚输出,P00.1输入，波特率115200
	UART_InitConfig(UART3_RX_P00_1,UART3_TX_P00_0 ,115200);
	// 开启CPU总中断

	IfxCpu_enableInterrupts();
	// 通知CPU1，CPU0初始化完成
	IfxCpu_releaseMutex(&mutexCpu0InitIsOk);
	// 切记CPU0,CPU1...不可以同时开启屏幕显示，否则冲突不显示
	mutexCpu0TFTIsOk=0;         // CPU1： 0占用/1释放 TFT

	ServoInit();    // 舵机初始化
	MotorInit();    // 电机初始化
	EncInit();      // 编码器初始化

	PidInit(&LSpeed_PID);//pid系数设置
	//PidInit(&RSpeed_PID);
	LSpeed_PID.kp=75;
	LSpeed_PID.ki=1.15;
	LSpeed_PID.kd=7;
//	LSpeed_PID.kp=230;
//	LSpeed_PID.ki=3;
//	LSpeed_PID.kd=0.1;


    //开启CCU6定时器
    CCU6_InitConfig(CCU60, CCU6_Channel1, 5000);  // 5ms进入一次中断
    CCU6_InitConfig(CCU60, CCU6_Channel0, 500);  // 0.5ms进入一次中断
//    STM_InitConfig(STM1, STM_Channel_0, 50000);
//    STM_DisableInterrupt(STM1, STM_Channel_0);

    while (1)	//主循环
    {
//        TFTSPI_P8X8Str(9,0,(unsigned char*)"Speed：",u16RED,u16BLACK);

        BatVol = (char)(BatVol/18.5);
        sprintf(data,"%3d",0-ECPULSE2 );
        sprintf(data1,"%3d",speed );
        sprintf(data2,"%3d",error );
        sprintf(data3,"%3d",BatVol);
        //sprintf(data4,"%3d",distance);
        //sprintf(data5,"%3d",turnflag);
        if( BatVol > 50 && BatVol < 112)
                BUZZ_Time = 400;



//        TFTSPI_P8X8Str(9,5,txt,u16RED,u16BLACK);
//        if(KEY_Read(KEY0)==0){
//            delayms(300);
//            Target_Speed1+=2;
//        }
//        txt[0] = '@' + Target_Speed1 ;
//        if(KEY_Read(KEY1)==0)
//            UART_PutBuff(UART1,txt,1);
//            str_flag =1;
//        if(str_flag)
//            UART_PutBuff(UART0,txt,1);
//        distance= Testdistance();
////        delayms(200);
////        PIN_Write(Trig,1);
////        delayus(50);
////        sprintf(txt, "%05d", distance);         //误差值
  //      TFTSPI_P6X8Str(0, 15, 50, u16RED, u16BLUE);
//        //屏幕信息显示

        TFTSPI_P8X16Str(3,4,"RSpeed",u16WHITE,u16BLACK);
        TFTSPI_P8X16Str(12,4,data,u16WHITE,u16BLACK);
        TFTSPI_P8X16Str(3,5,"TSpeed",u16WHITE,u16BLACK);
        TFTSPI_P8X16Str(12,5,data1,u16WHITE,u16BLACK);
        TFTSPI_P8X16Str(3,6,"Error",u16WHITE,u16BLACK);
        TFTSPI_P8X16Str(12,6,data2,u16WHITE,u16BLACK);
        TFTSPI_P8X16Str(3,7,"Battery",u16WHITE,u16BLACK);
        TFTSPI_P8X16Str(10,7,data3,u16WHITE,u16BLACK);
//        TFTSPI_P8X16Str(3,8,"Dist",u16WHITE,u16BLACK);
//        TFTSPI_P8X16Str(9,8,data4,u16WHITE,u16BLACK);
//        TFTSPI_P8X16Str(12,0,data5,u16WHITE,u16BLACK);

        if(!KEY_Read(KEY1)&&running_flag==1)//停止键
        {
            UART_PutBuff(UART3, stop, 5);
            running_flag=0;
            PIN_Write(LED1p,1);
        }

        if(!KEY_Read(KEY2)&&running_flag==0)//开始键
        {
            UART_PutBuff(UART3, start, 5);
            running_flag=1;
            PIN_Write(LED1p,0);
            BUZZ_Time = 400;
        }
        if(running_flag)
            TFTSPI_P8X16Str(3,2,"RUNNING...",u16BLACK,u16GREEN);
        else
            TFTSPI_P8X16Str(3,2,"STOPPING..",u16WHITE,u16RED);





                }
            }

