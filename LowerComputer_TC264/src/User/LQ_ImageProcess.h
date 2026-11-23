/*LLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLL
【平    台】北京龙邱智能科技TC264DA核心板
【编    写】zyf/chiusir
【E-mail  】chiusir@163.com
【软件版本】V1.0
【最后更新】2020年4月10日
【相关信息参考下列地址】
【网    站】http://www.lqist.cn
【淘宝店铺】http://longqiu.taobao.com
------------------------------------------------
【dev.env.】Hightec4.9.3/Tasking6.3及以上版本
【Target 】 TC264DA
【Crystal】 20.000Mhz
【SYS PLL】 200MHz
基于iLLD_1_0_1_11_0底层程序
QQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQQ*/
#ifndef SRC_APPSW_TRICORE_USER_LQ_IMAGEPROCESS_H_
#define SRC_APPSW_TRICORE_USER_LQ_IMAGEPROCESS_H_
#include "include.h"
#include <Platform_Types.h>
#include <stdio.h>
#include <stdint.h>
#include "LQ_CAMERA.h"
#include "../Driver/LQ_GPIO.h"
extern uint8_t UpdowmSide[2][LCDW];
extern uint8_t ImageSide[LCDH][2];

void CameraCar(void);//检测函数
#define Trig        P15_0 //输入引脚
#define Echo      P15_4 //输出引脚

extern uint32 time;
extern uint32 Distance;
//获取上下边线
uint8_t UpdownSideGet(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[2][LCDW],uint8_t mode);
//检测上边线弧
uint8_t TestUpside(uint8_t UpdowmSide[2][LCDW],uint8_t* flag);
//滤波
uint8_t filter(uint8_t imageInput[LCDH][2]);
//检测左右边线最远点
uint8_t Keeprise(uint8_t image[LCDH][2],uint8_t mode,uint8_t line);

//检测左右是否丢线
uint8_t Testside(uint8_t imageSide[LCDH][2], uint8_t mode, uint8_t line);
//左右边线弧形判断
uint8_t RoundaboutGetArc(uint8_t imageSide[LCDH][2], uint8_t status, uint8_t num,uint8_t* index);

//丢线处理
void RoadNoSideProcess(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[LCDH][2], uint8_t mode, uint8_t lineIndex);

//显示
void TFT_Show_Camera_Info(void);
float Testdistance(void);

//获取左右边线
uint8_t ImageGetSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[LCDH][2],uint8_t mode);

//重新获取左/右边线
void RoundaboutGetSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageSide[LCDH][2], uint8_t status);

//重新获取上/下边线
void Roundabout_Get_UpDowmSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageSide[2][LCDW], uint8_t status);

//补线处理
void ImageAddingLine(uint8_t imageSide[LCDH][2], uint8_t status, uint8_t startX, uint8_t startY, uint8_t endX, uint8_t endY);


#endif /* SRC_APPSW_TRICORE_USER_LQ_IMAGEPROCESS_H_ */
