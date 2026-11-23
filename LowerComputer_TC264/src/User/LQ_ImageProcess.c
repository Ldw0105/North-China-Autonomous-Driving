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
#include "LQ_PID.h"
#include "LQ_ImageProcess.h"
#include "../Driver/LQ_GPIO.h"
#include <Platform_Types.h>
#include <stdio.h>
#include "LQ_GPT12_ENC.h"
#include "../APP/LQ_CAMERA.h"
#include "../APP/LQ_GPIO_KEY.h"
#include "../APP/LQ_GPIO_LED.h"
#include "../APP/LQ_TFT18.h"
#include "../Driver/LQ_ADC.h"
#include "../Driver/LQ_CCU6.h"
#include "../Driver/LQ_STM.h"
#include "LQ_Inductor.h"
#include "LQ_MotorServo.h"
#include "LQ_PID.h"
#include "LQ_UART.h"

/**  @brief    转向误差  */
sint16 g_sSteeringError = 0;
/**  @brief    丢线标志位  */
uint8_t g_ucIsNoSide = 0;
sint16 g_sSteeringError1 = 0;
/**  @brief    主跑行  */
#define ROAD_MAIN_ROW      60

/**  @brief    使用起始行  */
#define ROAD_START_ROW     110

/**  @brief    使用结束行  */
#define ROAD_END_ROW       20
 extern pid_param_t LSpeed_PID;
 extern pid_param_t RSpeed_PID;

 static uint8_t Game_over=0;
/**  @brief    环岛标志位  */
uint8_t g_ucFlagRoundabout  = 0;

static uint8_t Roundmark=0;
static uint8_t Ybreakmark=0;
/**  @brief    斑马线标志位  */
uint8_t g_ucFlagZebra  = 0;

/**  @brief    Y型岔口标志位  */
uint8_t g_ucFlagFork  = 0;
uint8_t g_ucForkNum  = 0;

/**  @brief    T型岔口标志位  */
uint8_t g_ucFlagT = 0;

pid_param_t servo_PID1;  // 方向PID

uint8_t Servo_P = 17;


uint32 time;
uint32 Distance;

char txt[30];
/*!
  * @brief    画边线
  *
  * @param
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/28 星期日
  */
void TFTSPI_BinRoadSide(uint8_t imageOut[LCDH][2])
{
    uint8_t i = 0;

    for(i = 0; i < ROAD_START_ROW; i++)
    {
        TFTSPI_Draw_Dot(imageOut[i][0], i, u16RED);

        TFTSPI_Draw_Dot(imageOut[i][1], i, u16GREEN);

    }

}

void TFTSPI_BinRoad_UpdownSide(uint8_t imageOut[2][LCDW])
{
    uint8_t i = 0;

    for(i = 0; i < LCDW; i++)
    {
        TFTSPI_Draw_Dot(i, imageOut[0][i], u16YELLOW);

        TFTSPI_Draw_Dot(i, imageOut[1][i], u16BLUE);

    }

}

/*!
  * @brief    判断上边线是否单调
  * @param    X1 :起始X点
  * @param    X2 :终止X点              X1 < X2
  * @param    imageIn ： 边线数组
  *
  * @return   0：不单调or错误， 1：单调递增， 2：单调递减
  *
  * @note
  *
  * @see
  *
  * @date     2021/11/30 星期二
  */
uint8_t RoadUpSide_Mono(uint8_t X1, uint8_t X2, uint8_t imageIn[2][LCDW])
{
    uint8_t i = 0, num = 0;

    for(i = X1; i < X2-1; i++)
    {
        if(imageIn[0][i] > imageIn[0][i+1])
            num++;
        else
            num = 0;
        if (num >= (X2-X1)*4/5)
            return 1;
    }

    for(i = X1; i < X2-1; i++)
    {
        if(imageIn[0][i] < imageIn[0][i+1])
            num++;
        else
            num = 0;
        if (num >= (X2-X1)*4/5)
            return 2;
    }
    return 0;
}

uint8_t UPSideKeep(uint8_t imageIn[2][LCDW])
{
    uint8_t i = 0, num = 0;
    for(i = 30; i < 129; i++)
    {
        if(imageIn[0][i]!=0&&imageIn[0][i]!=0)
        {
            if((imageIn[0][i]-imageIn[0][i+1])>5)
            num=1;
            if((imageIn[0][i]-imageIn[0][i+1])>5)
            num=1;
        }
        if(num==1)
            return 1;
    }
    return 0;
}

/*检测变线是否丢失   1是左边线 2是右边线 丢线则反馈1*/
uint8_t Testside(uint8_t imageSide[LCDH][2],uint8_t mode,uint8_t line)
{
    uint8_t i=0,j=0 ,count=0;
    switch(mode)
    {
    case 1:
        for(j=ROAD_START_ROW;j>line;j--)
        {
            i=imageSide[j][0];
            if(i==25)
                count++;
        }
            if(count>=20)
                {
                return count;
                break;
                }

            break;
    case 2:
        for(j=ROAD_START_ROW;j>line;j--)
        {
            i=imageSide[j][1];
            if(i==135)
                count++;
        }
            if(count>=20)
            {
                return count;
                break;
            }



            break;

    case 3:
        for(j=ROAD_START_ROW;j>line;j--)
        {
            i=imageSide[j][0];
            if(i!=25)
                count++;
        }
            if(count>=5)
                {
                return count;
                break;
                }

            break;
    }
    return 0;
}


/*!
  * @brief    判断是否是斑马线
  *
  * @param    image ： 二值图像信息
  *
  * @return   0：不是， 1：是
  *
  * @note     思路：
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
uint8_t RoadIsZebra(uint8_t image[LCDH][LCDW], uint8_t *flag)
{
    int i = 0, j = 0;
    int count = 0;

    for(i = ROAD_MAIN_ROW - 30; i >  ROAD_MAIN_ROW + 30; i++)
    {
        for(j = 1; j < LCDW; j++)
        {
            if(image[i][j] == 1 && image[i][j-1] == 0)
            {
                count ++;
            }
        }
        if(count > 5)
        {
            *flag = 1;
            return 1;
        }
    }


    return 0;
}


/*判断左右边线最大值多少 1是左边线 2是右边线 递增则反馈1*/
uint8_t Keeprise(uint8_t image[LCDH][2],uint8_t mode,uint8_t line)
{
    uint8_t j=0,count=0;
    switch(mode)
    {
        case 1:
        for(j=45;j>ROAD_END_ROW ;j--)
        {
             if(image[j][0]>line)
                 count++;

        }
        if(count>10)
        {
            return count;
               break;
        }
        break;
        case 2:
            for(j=45;j>ROAD_END_ROW ;j--)
            {
                 if(image[j][1]<160-line)
                     count++;

             }
            if(count>10)
            {
                return count;
                   break;
            }
           break;
         }

    return 0;
}





uint8_t RoadIsRoundabout(uint8_t Upimage[2][LCDW], uint8_t imageInput[LCDH][LCDW], uint8_t image[LCDH][2], uint8_t *flag)
{
    uint8_t i = 0,j=0;
    uint8_t errL=0, errR=0,errl=0,errr=0;
    uint8_t leftState = 0, rightState = 0;
    uint8_t count = 0,py;
    uint8_t num = 0;
    uint8_t  pointXL=0,pointXR=0;
//    if(RoadUpSide_Mono(5, 120, Upimage))
//        return 0;
    /* 从车头往前 左边线是否单调 */
    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
    {

        if(image[i][0] >= image[i+1][0])    // i是Y坐标值  0 是图像左线X坐标
        {
            num++;
            if(num == 85)
            {
                num = 0;
                leftState = 1;   // 左单调标志
                break;
            }
        }
        else
        {
            num = 0;
        }
        if(i == ROAD_END_ROW+1)  // Y加到11  清0
            num = 0;
    }

//    if(image[70][0]!=25)
//    {
//        i=10*(image[60][0]-image[70][0])-10*(image[50][0]-image[60][0]);
//        if(i<5)
//        {
//            leftState1 = 1;   // 左单调标志
//
//        }
//    }


//    if(image[70][1]!=135)
//    {
//        i=10*(image[60][1]-image[70][1])-10*(image[50][1]-image[60][1]);
//        if(i<0)
//            i=-i;
//        if(-5<i<5)
//        {
//           rightState1 = 1;   // 左单调标志
//
//        }
//    }
    errL = RoundaboutGetArc(image, 1, 3, &pointXL);
    errR = RoundaboutGetArc(image, 2, 3, &pointXR);
    errr = RoundaboutGetArc(image, 2, 2, &pointXR);
    errl= RoundaboutGetArc(image, 3, 4, &pointXL);
//    errR1= RoundaboutGetArc(image, 6, 2, &pointXR);
    j=TestUpside(Upimage,&py);
    /* 右边线是否单调 */
    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
    {
        if(image[i][1]  <= image[i+1][1])
        {
            num++;
            if(num == 85)
            {
                num = 0;
                rightState = 1;
                break;
            }
        }
        else
        {
            num = 0;
        }
        if(i == ROAD_END_ROW+1)  // Y加到11  清0
            num = 0;
    }
    /* 左边单调， 检测右侧是否是环岛 */
    if(leftState==1&&errL==0&&j==0)
    {
        count = 0;

        if(errR&&Roundmark==0)//左圆弧检测 (5个连续增 且 5个连续减)
        {
            *flag = 1;
            return 1;
        }
        if(errr&&Roundmark==1)
        {
            *flag = 18;
            return 1;
        }

        else
            return 0;
    }

    /* 右边单调， 检测左侧是否是环岛 */
    if(rightState==1&&errR==0&&j==0)
    {
        count = 0;
        if(errl&&Roundmark==3&&g_ucFlagZebra==5)//左圆弧检测 (5个连续增 且 5个连续减)
        {
            *flag = 2;
            return 2;
        }
        else if(errl&&Roundmark==2)//左圆弧检测 (5个连续增 且 5个连续减)
        {
            *flag = 2;
            return 2;
        }
        else
            return 0;
    }
    return 0;
}
/*!
  * @brief    获取环岛边线
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  * @param    status     ： 1：左环岛(边线)  2：右环岛(边线)
  *
  * @return
  *
  * @note     思路：环岛一边边线严格单调，根据一边边线，获取另一边线
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
void RoundaboutGetSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageSide[LCDH][2], uint8_t status)
{
    uint8_t i = 0, j = 0;

    switch(status)
    {

        /* 左环岛 */
      case 1:
        {
            /* 重新确定左边界 */
            for(i = ROAD_START_ROW; i > ROAD_END_ROW; i--)
            {
                for(j = LCDW/2; j > 25; j--)
                {
                    if(!imageInput[i][j])
                    {
                        imageSide[i][0] = j;
                        break;
                    }
                }
            }
            break;
        }

      case 2:
        {
            /* 重新确定右边界 */
            for(i = ROAD_START_ROW; i > ROAD_END_ROW; i--)
            {
                for(j = LCDW/2; j < 135; j++)
                {
                    if(!imageInput[i][j])
                    {
                        imageSide[i][1] = j;
                        break;
                    }
                }
            }
            break;
        }
    }
}

void Roundabout_Get_UpDowmSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageSide[2][LCDW], uint8_t status)
{
    uint8_t i = 0, j = 0;

    switch(status)
    {
      case 1:
        {
            /* 重新确定上边界 */
            for(i = 130; i > 30; i--)
            {
                for(j = 115; j > 30; j--)
                {
                    if(!imageInput[j][i])
                    {
                        imageSide[0][i] = j;
                        break;
                    }
                }
            }
            break;
        }

      case 2:
        {
            /* 重新确定下边界 */
            for(i = 120; i > 20; i--)
            {
                for(j = LCDH/2; j < LCDH; j++)
                {
                    if(!imageInput[j][i])
                    {
                        imageSide[1][i] = j;
                        break;
                    }
                }
            }
            break;
        }
    }
}
/*!
  * @brief    判断边线是否存在弧形
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  * @param    status     ： 1：左边线  2：右边线
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
uint8_t RoundaboutGetArc(uint8_t imageSide[LCDH][2], uint8_t status, uint8_t num,uint8_t* index)
{
    int i = 0,j=0;
    uint8_t inc = 0, dec = 0, n = 0;
    static a=0,b=0;
    switch(status)
    {
        case 1:
        for(j = ROAD_START_ROW-1; j > ROAD_END_ROW; j--)
        {
            if(imageSide[j][0] >= 27&& imageSide[j+1][0] == 25)
            {
                for(i=j;i>j-20;i--)
                {
                if(imageSide[i][0] == imageSide[i+1][0])
                {
                    n++;
                    continue;
                }
                if(imageSide[i][0] > imageSide[i+1][0]+2)
                {
                    inc++;
                    inc+=n;
                    n=0;
                }
                else if(imageSide[i][0] > imageSide[i+1][0])
                {
                    dec++;
                    dec+=n;
                    n=0;
                }

                /* 有弧线 */
                if(inc > num-1 && dec > num)
                {
                    *index = i + num;
                    return 1;
                }
            }
           }
            else
            {
                inc = 0;
                dec = 0;n=0;
            }
        }

        break;

        case 5:
            for(j = ROAD_START_ROW-1; j > ROAD_END_ROW; j--)
            {
                if(imageSide[j][0] >= 28 && imageSide[j+1][0] != 25)
                {
                    for(i=j;i>j-20;i--)
                    {
                      if(imageSide[i][0] == imageSide[i+1][0])
                      {
                          n++;
                          continue;
                      }
                      if(imageSide[i][0] > imageSide[i+1][0]&&a==0)
                      {
                           inc++;
                           inc+=n;
                            n=0;

                      }
                      else
                     {
                          a=1;
                          dec++;
                          dec+=n;
                          n=0;
                      }

                    /* 有弧线 */
                     if(inc > num && dec > num)
                     {
                        *index = i + num;
                        return 1;
                        a=0;
                      }
                    }
                }
                else
                {
                    a=0;
                    inc = 0;
                    dec = 0;n=0;
                }
            }

              break;


      case 2:
          for(j = ROAD_START_ROW-1; j > ROAD_END_ROW; j--)
          {
              if(imageSide[j][1] <= 132 && imageSide[j+1][1] == 135)
              {
                  for(i=j;i>j-20;i--)
                  {
                  if(imageSide[i][1] == imageSide[i+1][1])
                  {
                      n++;
                      continue;
                  }
                  if(imageSide[i][1] < imageSide[i+1][1]-2)
                  {
                      inc++;
                      inc+=n;
                      n = 0;
                  }
                  else if(imageSide[i][1] < imageSide[i+1][1])
                  {
                      dec++;
                      dec+=n;
                      n=0;
                  }

                  /* 有弧线 */
                  if(inc > num-1 && dec > num)
                  {
                      *index = i + num;
                      return 1;
                  }
                  }
              }
              else
              {
                  inc = 0;
                  dec = 0;n=0;
              }
          }

          break;
      case 6:
          for(j = ROAD_START_ROW-1; j > ROAD_END_ROW; j--)
          {
              if(imageSide[j][1] <= 132 && imageSide[j+1][1] == 135)
              {
                  for(i=j;i>j-20;i--)
                  {
                      if(imageSide[i][1] == imageSide[i+1][1])
                      {
                          n++;
                          continue;
                      }
                      if(imageSide[i][1] < imageSide[i+1][1]&&b==0)
                      {
                          inc++;
                          inc+=n;
                          n = 0;
                      }
                      else
                      {
                          b=1;
                          dec++;
                          dec+=n;
                          n=0;
                      }

                  /* 有弧线 */
                  if(inc > num && dec > num)
                  {
                      *index = i + num;
                      return 1;
                      b=0;
                  }
                  }
              }
              else
              {
                  b=0;
                  inc = 0;
                  dec = 0;n=0;
              }
          }

          break;

        case 3:
          for(i = ROAD_START_ROW-1; i >30; i--)
          {
              if(imageSide[i][0] != 25 && imageSide[i+1][0] != 25)
              {
                  if(imageSide[i][0] == imageSide[i+1][0])
                  {
                      n++;
                      continue;
                  }
                  if(imageSide[i][0] > imageSide[i+1][0]&&a==0)
                  {
                      inc++;
                      inc+=n;
                      n=0;

                  }
                  else
                  {
                      a=1;
                      dec++;
                      dec+=n;
                      n=0;
                  }

                  /* 有弧线 */
                  if(inc > num && dec > num)
                  {
                      *index = i + num;
                      return 1;
                      a=0;
                  }
              }
              else
              {
                  a=0;
                  inc = 0;
                  dec = 0;n=0;
              }
          }

          break;

        case 4:
          for(i = ROAD_START_ROW-1; i > 30; i--)
          {
              if(imageSide[i][1] != 135 && imageSide[i+1][1] != 135)
              {
                  if(imageSide[i][1] == imageSide[i+1][1])
                  {
                      n++;
                      continue;
                  }
                  if(imageSide[i][1] < imageSide[i+1][1]&&b==0)
                  {
                      inc++;
                      inc+=n;
                      n = 0;
                  }
                  else
                  {
                      b=1;
                      dec++;
                      dec+=n;
                      n=0;
                  }

                  /* 有弧线 */
                  if(inc > num && dec > num)
                  {
                      *index = i + num;
                      return 1;
                      b=0;
                  }
              }
              else
              {
                  b=0;
                  inc = 0;
                  dec = 0;n=0;
              }
          }

          break;
      }

    return 0;
}

/*!
  * @brief    判断边线是否存在弧形
  *
  * @param    SideInput ： 上边线数组
  * @param    num       ： 检测幅度
  * @param    index     ： 最低点
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2021/12/01 星期三
  */
uint8_t UpSideErr(uint8_t SideInput[2][LCDW],uint8_t status ,uint8_t num, uint8_t * index)
{
    uint8_t dec = 0, inc = 0, i;
    //上线是否右突起
    switch(status)
    {
        case 1:
            for(i = 159-1; i > 0; i--)
                {
                  if(UpdowmSide[0][i] > 1 && UpdowmSide[0][i+1] > 1)
                  {
                      if(UpdowmSide[0][i] >= UpdowmSide[0][i+1])
                          inc++;
                      else
                          dec++;
                      /* 有弧线 */
                      if(inc > num && dec > num)
                      {
                          * index = i + num;
                          return 1;
                      }
                  }
                  else
                  {
                      inc = 0;
                      dec = 0;
                  }
                }
            break;
        //下边线
        case 2:
            for(i = 159-1; i > 0; i--)
                {
                  if(UpdowmSide[1][i] != 1 && UpdowmSide[1][i+1] != 1)
                  {
                      if(UpdowmSide[1][i] >= UpdowmSide[1][i+1])
                          inc++;
                      else
                          dec++;
                      /* 有弧线 */
                      if(inc > num && dec > num)
                      {
                          * index = i + num;
                          return 1;
                      }
                  }
                  else
                  {
                      inc = 0;
                      dec = 0;
                  }
                }
            break;
    }

    return 0;
}

/*!
  * @brief    补线处理
  *
  * @param    imageSide  : 边线
  * @param    status     : 1：左边线补线   2：右边线补线
  * @param    startX     : 起始点 列数
  * @param    startY     : 起始点 行数
  * @param    endX       : 结束点 列数
  * @param    endY       : 结束点 行数
  *
  * @return
  *
  * @note     endY 一定要大于 startY
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
void ImageAddingLine(uint8_t imageSide[LCDH][2], uint8_t status, uint8_t startX, uint8_t startY, uint8_t endX, uint8_t endY)
{
    int i = 0;

    /* 直线 x = ky + b*/
    float k = 0.0f, b = 0.0f;
    switch(status)
    {
      case 1://左补线
        {
            k = (float)((float)endX - (float)startX) / (float)((float)endY - (float)startY);
            b = (float)startX - (float)startY * k;

            for(i = startY; i < endY; i++)
            {
                imageSide[i][0] = (uint8_t)(k * i + b);
            }
            break;
        }

      case 2://右补线
        {
            k = (float)((float)endX - (float)startX) / (float)((float)endY - (float)startY);
            b = (float)startX - (float)startY * k;

            for(i = startY; i < endY; i++)
            {
                imageSide[i][1] = (uint8_t)(k * i + b);
            }
            break;
        }

    }
}

/*!
  * @brief    寻找跳变点
  *
  * @param    imageSide   ： 边线数组
  * @param    status      ：1：左边界   2：右边界
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
uint8_t ImageGetHop(uint8_t imageSide[LCDH][2], uint8_t state, uint8_t *x, uint8_t *y)
{
    int i = 0;
    uint8_t px = 0, py = 0;
    uint8_t count = 0,num=0;
    switch(state)
    {
      case 1:
        /* 寻找跳变点 */
        for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
        {
            if(imageSide[i][0] == 25 && i > 25)
            {
                count++;

                if(count > 40)
                {
                    if(imageSide[i-1][0] > (imageSide[i][0] + 2))
                    {
                     num++;
                     py = i - 1;
                     px = imageSide[py][0];
                    }
                   if(num>=3)
                   {
                       *x = px;
                       *y = py;
                       return 1;
                   }

                }

            }
            else
            {
                count = 0;
            }
        }

        break;


      case 2:
          for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
           {
               if(imageSide[i][1] == 135 && i > 25)
               {
                   count++;

                   if(count > 40)
                   {
                       if(imageSide[i-1][1] < (imageSide[i][1]-2))
                       {
                        num++;
                        py = i - 1;
                        px = imageSide[py][1];
                       }
                      if(num>=3)
                      {
                          *x = px;
                          *y = py;
                          return 1;
                      }

                   }

               }
               else
               {
                   count = 0;
               }
           }

           break;
    }

    return 0;

}


/*!
  * @brief    环岛补线处理
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageSide  ： 边线数组
  * @param    status     ：环岛标志位   奇数为右环岛，偶数为左环岛（0为结束，左环岛没有修改）
  *
  * @return
  *
  * @note     这里只写了左环岛，右环岛大家可以参考左环岛自己完善
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
void RoundaboutProcess(uint8_t imageInput[LCDH][LCDW], uint8_t imageSide[LCDH][2], uint8_t UpdowmSide[2][LCDW], uint8_t* state)
{
    uint8_t num=0,i=0;
    uint8_t pointX = 0, pointY = 0,py, pointY1 = 0;
    uint8_t flag= 0,uperr=0 ,err1 = 0,err2=0;
    static uint8_t finderr = 0,j=0,m=0;
    switch(*state)
    {
        /* 发现右环岛 环岛出口处补线 */
       case 1:
         RoundaboutGetSide(imageInput, imageSide, 2);
         if(Roundmark==1)
         {
             Target_Speed1=14;
             Target_Speed2=14;
         }
         if(Roundmark==0)
         {
             Target_Speed1=17;
             Target_Speed2=17;
         }
         /* 检查弧线 */
         err1 = RoundaboutGetArc(imageSide, 2, 3, &pointY);
         err2=RoundaboutGetArc(imageSide, 4, 5, &py);
         /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
         if(err1)
         {
//             num=Keeprise(imageSide,1,80);
             pointX = imageSide[pointY][1];
 //            UART_PutStr(UART0, "err\r\n");
 //
 //            /* 准备入环岛 */
 //            if((pointY + 10) > ROAD_MAIN_ROW)
 //            {
 //                * state = 3;
 //            }
             //补线
             ImageAddingLine(imageSide, 2, pointX-2, pointY, 159, ROAD_START_ROW);
//             finderr=1;
//          if(num!=0)
//           {
//            *state = 9;
//            finderr=0;
//              break;
//
         }

         if(err2)
         {
             *state = 17;
             finderr=0;
         }

       break;



        /* 发现右环岛 环岛出口处补线 */
      case 17:
          if(Roundmark==1)
          {
              Target_Speed1=14;
              Target_Speed2=14;
          }
          if(Roundmark==0)
          {
              Target_Speed1=17;
              Target_Speed2=17;
          }
        RoundaboutGetSide(imageInput, imageSide, 2);

        /* 检查弧线 */
        err1 = RoundaboutGetArc(imageSide, 4, 3, &pointY);
        /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
        if(err1)
        {

//                if(imageSide[60][0]!=25)
//                {
//                    x=(5*(imageSide[30][0]-imageSide[45][0])-5*(imageSide[45][0]-imageSide[60][0]));
//                    if(x>30)
//                    {
//                       num = 1;   // 左单调标志
//                    }
//                    else
//                        num=0;
//                }
//            num=Keeprise(imageSide,1,80);
            pointX = imageSide[pointY][1];
//            UART_PutStr(UART0, "err\r\n");
//
//            /* 准备入环岛 */
//            if((pointY + 10) > ROAD_MAIN_ROW)
//            {
//                * state = 3;
//            }
            //补线
            ImageAddingLine(imageSide, 2, pointX-2, pointY, 159, ROAD_START_ROW);
            finderr = 1;

        }
        else if( err1==0&&finderr==1)
        {
            if(Roundmark==1)
            {
                finderr=0;
                *state = 9;
                break;
                num=0;
           }

        else
        {
                *state = 3;
                finderr=0;
        }
        }

      break;

      /* 发现左环岛 环岛出口处补线 */
    case 2:
        Target_Speed1=17;
        Target_Speed2=17;
        RoundaboutGetSide(imageInput, imageSide, 1);
        /* 检查弧线 */
        err1 = RoundaboutGetArc(imageSide, 1, 3, &pointY);
        err2=RoundaboutGetArc(imageSide, 3, 3, &py);
        /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
        if(err1)
        {
//            num=Keeprise(imageSide,2,80);
            pointX = imageSide[pointY][0];
            ImageAddingLine(imageSide, 1, pointX+3, pointY, 0, ROAD_START_ROW);
//            finderr = 1;
//            if(num!=0)
//                {
//                 *state = 10;
//                 finderr=0;
//                   break;
//                 }
        }

            if(err2)
            {
                *state = 18;
                finderr=0;
            }

      break;



        /* 发现左环岛 环岛出口处补线 */
      case 18:
          Target_Speed1=17;
          Target_Speed2=17;
          RoundaboutGetSide(imageInput, imageSide, 1);
          /* 检查弧线 */
          err1 = RoundaboutGetArc(imageSide, 3, 3, &pointY);
          /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
          if(err1)
          {
//              if(imageSide[60][1]!=135)
//              {
//                  x=(5*(imageSide[45][1]-imageSide[30][1])-5*(imageSide[60][1]-imageSide[45][1]));
//                  if(x>30)
//                  {
//                     num = 1;   // 左单调标志
//                  }
//                  else
//                      num=0;
//              }
//              num=Keeprise(imageSide,2,80);
              pointX = imageSide[pointY][0];
              ImageAddingLine(imageSide, 1, pointX+3, pointY, 0, ROAD_START_ROW);
              finderr = 1;

          }
          else if( err1==0&&finderr==1)
          {
              if(Roundmark==3)
              {
                  *state = 10;
                  break;
                  finderr =0;
             }

          else
          {

                  *state = 4;
                  finderr=0;

          }
          }
        break;


        /* 准备进入环岛， 左补线 */
       case 3:
         /* 重新确定上边界 */
         Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
         //获取上下边线
          UpdownSideGet(imageInput, UpdowmSide,2);
         pointY = 0;
         pointX = 0;

         uperr=TestUpside(UpdowmSide,&pointY);
         pointX=UpdowmSide[0][pointY];
         if( uperr)//最低点大于50（根据自己实际情况修改）
         {
             ImageAddingLine(imageSide, 1,pointY+3,pointX,0, ROAD_START_ROW); //补线（补线角度自行修改）
         }
         if(pointX >= 55)
         {
             ImageAddingLine(imageSide, 1, 130, 35, 0, ROAD_START_ROW);
             j=1;
         }
         if(j==1&&uperr==0)
             {
                 j=0;
                 *state = 5;
             }

         break;

       case 4:
           /* 重新确定上边界 */
           Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
           UpdownSideGet(imageInput, UpdowmSide,1);
           pointY = 0;
           pointX = 0;

           uperr=TestUpside(UpdowmSide,&pointY);
           pointX=UpdowmSide[0][pointY];
           if(uperr)//最低点大于50（根据自己实际情况修改）
           {
               ImageAddingLine(imageSide, 2,pointY-3, pointX,159, ROAD_START_ROW); //补线（补线角度自行修改）
           }

           if(pointX >= 55)//最低点大于50（根据自己实际情况修改）
           {
               ImageAddingLine(imageSide, 2,30, 35,159, ROAD_START_ROW); //补线（补线角度自行修改）
               j=1;
           }
           if(j==1&&uperr==0)
           {
               j=0;
               *state = 6;
           }
         break;
         /* 出环岛， 直道处补线 */
      case 5:

          flag=Testside(imageSide,1,25);
           if(flag>32&&(UpdowmSide[0][45]-UpdowmSide[0][115])<5&&UpdowmSide[0][45]!=0&&UpdowmSide[0][115]!=0)
           {
           ImageAddingLine(imageSide, 1, 115, 40, 0, ROAD_START_ROW);
           *state=7;
           }
          break;

          /* 出环岛， 直道处补线 */
      case 6:

         flag=Testside(imageSide,2,25);
          if(flag>32&&(UpdowmSide[0][115]-UpdowmSide[0][45])<5&&UpdowmSide[0][45]!=0&&UpdowmSide[0][115]!=0)
          {
              ImageAddingLine(imageSide, 2, 45, 40, 159, ROAD_START_ROW);
          *state=8;
          }
        break;
        //出环
      case 7:
              pointX=100;
              if(UpdowmSide[0][pointX]!=0)
              {
              pointY=UpdowmSide[0][pointX];
              }
              else
                  pointY=35;
              flag=Testside(imageSide,1,25);
              Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
              if((UpdowmSide[0][50]-UpdowmSide[0][110])<40)
              {
                  ImageAddingLine(imageSide, 1, pointX, pointY, 0, ROAD_START_ROW);
              }
              if((UpdowmSide[0][50]-UpdowmSide[0][110])>40)
              {
                  j=1;
              }
              if(j==1)
              {
                  j=0;
                  *state=15;

              }
//              if(i==1&&(UpdowmSide[0][50]-UpdowmSide[0][110])>35)
//                  k=1;
//              if(k)
//              {
//                if(uperr)
//                {
//                  ImageAddingLine(imageSide, 2, pointY, pointX, 159, ROAD_START_ROW);
//                  j=1;
//                }
//              }
//              if(uperr==0&&j==1)
//              {
//                  Servo_P = 15;
//                  *state=0;
//                  j=0;
//                  i=0;
//                  k=0;
//              }
                break;

         case 15:
//             Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
//             UpdownSideGet(imageInput, UpdowmSide,2);
//             uperr=TestUpside(UpdowmSide,&pointY);
//              pointX=UpdowmSide[0][pointY];
//             if(uperr)
//             {
//                ImageAddingLine(imageSide, 2, pointY, pointX, 159, ROAD_START_ROW);
//               j=1;
//              }
//            if(uperr==0&&j==1&&imageSide[65][1]!=135)
//            {
//                j=0;
//                Roundmark++;
//               *state=0;
//             }
             Target_Speed1=14;
             Target_Speed2=14;
             err1 = RoundaboutGetArc(imageSide, 2, 3, &pointY);
             /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
             if(err1)
             {
                 pointX = imageSide[pointY][1];

                 ImageAddingLine(imageSide, 2, pointX, pointY, 159, ROAD_START_ROW);
                 finderr=1;
             }
             else if(err1==0&&finderr==1)
             {
                 Roundmark++;
                *state=0;
             }
            break;

          case 8:
              pointX=60;
              if(UpdowmSide[0][pointX]!=0)
              {
              pointY=UpdowmSide[0][pointX];
              }
              else
                  pointY=35;
              flag=Testside(imageSide,2,25);
              Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
              if((UpdowmSide[0][110]-UpdowmSide[0][50])<40)
              {
                  ImageAddingLine(imageSide, 2, pointX, pointY, 159, ROAD_START_ROW);
              }
              if((UpdowmSide[0][110]-UpdowmSide[0][50])>40)
              {
                     m=1;
              }
              if(m==1)
              {
                   *state=16;
                   m=0;
              }
//              if(i==1&&(UpdowmSide[0][110]-UpdowmSide[0][50])>35)
//                  k=1;
//              if(k)
//              {
//                if(uperr)
//               {
//                  ImageAddingLine(imageSide, 1, pointY, pointX, 0, ROAD_START_ROW);
//                  j=1;
//               }
//              }
//              if(uperr==0&&j==1)
//              {
//                  Servo_P = 15;
//                  *state=0;
//                  j=0;
//                  i=0;
//                  k=0;
//              }
//
//           pointY = 0;
//           pointX = 0;
//
//           /* 上边界最低点 */
//           for(i = 40; i < 80; i++)
//           {
//               if(UpdowmSide[0][i] > pointY)
//               {
//                   pointX = i;
//                   pointY = UpdowmSide[0][i];
//               }
//           }
//          if(pointY>50)
//            ImageAddingLine(imageSide, 2, 120, 30, 159, ROAD_START_ROW);
//            ImageAddingLine(imageSide, 1, pointX , pointY, 0, ROAD_START_ROW);
//          if(pointY>90)
//          {
//              *state = 0;                         //环岛结束
//                  break;
//          }
          break;
//          }


      case 16:
          Target_Speed1=17;
          Target_Speed2=17;
      Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
      UpdownSideGet(imageInput, UpdowmSide,1);
      uperr=TestUpside(UpdowmSide,&pointY);
       pointX=UpdowmSide[0][pointY];
      if(uperr)
      {
         ImageAddingLine(imageSide, 1, pointY, pointX, 0, ROAD_START_ROW);
        j=1;
       }
     if(uperr==0&&j==1)
     {
         j=0;
         Roundmark++;
        *state=0;
      }
     break;


//      case 9:
//          RoundaboutGetSide(imageInput, imageSide, 2);
//
//          /* 检查弧线 */
//          err1 = RoundaboutGetArc(imageSide, 4, 3, &pointY);
//          /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
//          if(err1)
//          {
//  //            num=Keeprise(imageSide,1,80);
//              pointX = imageSide[pointY][1];
//  //            UART_PutStr(UART0, "err\r\n");
//  //
//  //            /* 准备入环岛 */
//  //            if((pointY + 10) > ROAD_MAIN_ROW)
//  //            {
//  //                * state = 3;
//  //            }
//              //补线
//              ImageAddingLine(imageSide, 2, pointX, pointY, 159, ROAD_START_ROW);
//              finderr = 1;
//
//          }
//          else
//          {
//              if(finderr)
//              {
//                  *state = 11;
//                  finderr = 0;
//              }
//          }
//        break;
//
//      case 10:
//          RoundaboutGetSide(imageInput, imageSide, 1);
//
//          /* 检查弧线 */
//          err1 = RoundaboutGetArc(imageSide, 3, 3, &pointY);
//          /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
//          if(err1)
//          {
//  //            num=Keeprise(imageSide,1,80);
//              pointX = imageSide[pointY][0];
//  //            UART_PutStr(UART0, "err\r\n");
//  //
//  //            /* 准备入环岛 */
//  //            if((pointY + 10) > ROAD_MAIN_ROW)
//  //            {
//  //                * state = 3;
//  //            }
//              //补线
//              ImageAddingLine(imageSide, 1, pointX, pointY, 0, ROAD_START_ROW);
//              finderr = 1;
//
//          }
//          else
//          {
//              if(finderr)
//              {
//                  *state = 12;
//                  finderr = 0;
//              }
//          }
//        break;

      case 9:
          Target_Speed1=17;
          Target_Speed2=17;
          flag=Testside(imageSide,1,25);
           if(flag>40&&(UpdowmSide[0][50]-UpdowmSide[0][110])<5&&UpdowmSide[0][50]!=0&&UpdowmSide[0][110]!=0)
           {
           ImageAddingLine(imageSide, 2, 35, 35, 159, ROAD_START_ROW);
           *state=11;
           }
          break;

      case 10:
          Target_Speed1=17;
          Target_Speed2=17;
          flag=Testside(imageSide,2,25);
           if(flag>42&&(UpdowmSide[0][110]-UpdowmSide[0][50])<5&&UpdowmSide[0][50]!=0&&UpdowmSide[0][110]!=0)
           {
           ImageAddingLine(imageSide, 1, 125, 35, 0, ROAD_START_ROW);
           *state=12;
           }
           break;

      case 11:
          Target_Speed1=14.5;
          Target_Speed2=14.5;
          Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
          if((UpdowmSide[0][110]-UpdowmSide[0][50])<40)
          ImageAddingLine(imageSide, 2, 35, 35, 159, ROAD_START_ROW);
  //          Up_flag = RoadUpSide_Mono(20, 155,UpdowmSide);
  //          if(flag == 1)
  //
          else
          {
              *state = 0;
              Roundmark++;
          }
          break;

      case 12:
          Target_Speed1=14.5;
          Target_Speed2=14.5;
          Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
          if((UpdowmSide[0][50]-UpdowmSide[0][110])<40)
          ImageAddingLine(imageSide, 1, 125, 35, 0, ROAD_START_ROW);
  //          Up_flag = RoadUpSide_Mono(20, 155,UpdowmSide);
  //          if(flag == 1)
  //
          else
          {
              *state = 0;
              Roundmark++;
          }
          break;
    }
}




/*!
  * @brief    获取十字边线
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  *
  * @return
  *
  * @note     思路：从中间向两边搜线
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
void CrossGetSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageSide[LCDH][2])
{
    uint8_t i = 0, j = 0;

    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
    {
        for(j = 78; j > 1; j--)
        {
            if(imageInput[i][j])
            {
                imageSide[i][0] = j;
                break;
            }
        }

        for(j = 78; j < 159; j++)
        {
            if(imageInput[i][j])
            {
                imageSide[i][1] = j;
                break;
            }
        }
    }

}

/*!
  * @brief    十字补线处理
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageSide  ： 边线数组
  * @param    status     ：十字标志位   1：发现十字    2：进入十字   3：出十字
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
void CrossProcess(uint8_t imageInput[LCDH][LCDW], uint8_t imageSide[LCDH][2], uint8_t* state)
{

    uint8_t pointX = 0, pointY = 0;
    uint8_t leftIndex = 0;
    static uint8_t count  = 0;
    switch(*state)
    {
      case 1:
        {
            /* 重新获取边线 */
            CrossGetSide(imageInput, imageSide);

            /* 寻找跳变点 */
            if(ImageGetHop(imageSide, 1, &pointX, &pointY))
            {
                /* 补线 */
                ImageAddingLine(imageSide, 1, pointX, pointY, 0, ROAD_START_ROW);
            }

            leftIndex = pointY;
            pointX = 0;
            pointY = 0;

            /* 寻找跳变点 */
            if(ImageGetHop(imageSide, 2, &pointX, &pointY))
            {
                /* 补线 */
                ImageAddingLine(imageSide, 2, pointX, pointY, (LCDW - 1), ROAD_START_ROW);
            }

            if(leftIndex != 0 && pointY != 0 && leftIndex >= ROAD_MAIN_ROW && pointY >= ROAD_MAIN_ROW)
            {
                * state = 2;
                count = 0;
            }

            if(count++ > 20)
            {
                * state = 2;
                count = 0;
            }

            break;
        }

      case 2:
        {

            /* 检查弧线 */
            if(RoundaboutGetArc(imageSide, 1, 5, &leftIndex))
            {
                /* 重新确定左边界 */
                RoundaboutGetSide(imageInput, imageSide, 1);

                if(ImageGetHop(imageSide, 1, &pointX, &pointY))
                {
                    /* 补线 */
                    ImageAddingLine(imageSide, 1, pointX, pointY, imageSide[leftIndex][0], leftIndex);

                    * state = 3;

                    count = 0;
                }
                else
                {
                    imageSide[ROAD_MAIN_ROW][0] = LCDW/2;
                    imageSide[ROAD_MAIN_ROW][1] = LCDW - 1;
                }
            }

            break;
        }

      case 3:
        {

            /* 重新确定左边界 */
            RoundaboutGetSide(imageInput, imageSide, 1);


            if(ImageGetHop(imageSide, 1, &pointX, &pointY))
            {
                /* 检查弧线 */
                if(RoundaboutGetArc(imageSide, 1, 5, &leftIndex))
                {
                    /* 补线 */
                    ImageAddingLine(imageSide, 1, pointX, pointY, imageSide[leftIndex][0], leftIndex);
                }
                else
                {
                    /* 补线 */
                    ImageAddingLine(imageSide, 1, pointX, pointY, 0, ROAD_START_ROW);
                }

                if(pointY >= ROAD_MAIN_ROW)
                {
                    * state = 0;
                    count = 0;
                }
            }
            else
            {
                imageSide[ROAD_MAIN_ROW][0] = 120;
                imageSide[ROAD_MAIN_ROW][1] = LCDW - 1;
            }

            if(count++ > 10)
            {
                *state = 0;
                count = 0;
            }

            break;
        }
    }

}

void Carback(void)
{
    MotorInit();
    MotorCtrl(-1500,-1500);

}

/*!
  * @brief    判断是否是Y型岔口
  *
  * @param    imageSide ： 图像边线信息
  * @param    flag      ： Y型状态信息
  *
  * @return   0：不是， 1：是
  *
  * @note     思路：三线成弧
  *
  * @see
  *
  * @date     2021/12/8 星期三
  */
uint8_t RoadIsFork(uint8_t imageInput[2][LCDW],uint8_t imageSide[LCDH][2], uint8_t *flag )
{

    uint8_t  errR = 0, errL= 0;
    uint8_t i=0,py;
    uint8_t pointYL=0, pointYR=0,pointXR=0,pointXL=0;

    /* 检查弧线 */
    errR = RoundaboutGetArc(imageSide, 4, 3, &pointYR);
    errL = RoundaboutGetArc(imageSide, 3, 2, &pointYL);
    pointXR=imageSide[pointYR][1];
    pointXL=imageSide[pointYL][0];
    i=TestUpside(imageInput,&py);
    if(Roundmark==0||Roundmark==3)
    {
     if(errR&&errL&&pointXR>80&&pointXL<60)
     {
       if(i)
       {
            *flag=1;
            return 1;
        }
      }
    }
    return 0;
}


/*!
  * @brief    Y字补线处理
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageSide  ： 边线数组
  * @param    status     ：十字标志位   1：发现十字    2：进入十字   3：出十字
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */

sint32 RAllFork = 0;
void ForkProcess(uint8_t UpSideInput[2][LCDW], uint8_t imageSide[LCDH][2], uint8_t* state)
{

  uint8_t pointY=0, pointX=0,i=0,m=0,n=0,distance=0;
  static uint8_t j=0,mark=0;
    //重新获取上边线


    switch(*state)
    {
        case 1://判断拐点 进入拐点
            UpdownSideGet(Bin_Image, UpdowmSide,3);
            i=TestUpside(UpSideInput,&pointX);
            pointY=UpSideInput[0][pointX];
//            Target_Speed1=21;
//            Target_Speed2=21;
                if(i&&pointY<50&&Ybreakmark==0)
                {
                    ImageAddingLine(imageSide, 1, pointX,pointY, 0, ROAD_START_ROW);
                    j=1;
                }
                if(i&&pointY>45&&Ybreakmark==0)
                {

                    ImageAddingLine(imageSide, 1, 130,35, 0, ROAD_START_ROW);
                }

                if(i&&pointY<50&&Ybreakmark==1)
                       {
                           ImageAddingLine(imageSide, 2, pointX,pointY, 159, ROAD_START_ROW);
                           j=1;
                       }
                       if(i&&pointY>45&&Ybreakmark==1)
                       {

                           ImageAddingLine(imageSide, 2, 30,35, 159, ROAD_START_ROW);
                       }
            if(j==1&&i==0)
            {
                 j=0;
                *state=2;
            }

            break;
        case 2://出 补线

            UpdownSideGet(Bin_Image, UpdowmSide,3);
            i=TestUpside(UpSideInput,&pointX);
            pointY=UpSideInput[0][pointX];
//            m=Testside(imageSide,1,30);
//            n=Testside(imageSide,2,30);
//            distance=Testdistance();
            if(mark==0)
            {
//                Target_Speed1=21;
//                Target_Speed2=21;
            }
//            if(distance<=25&&mark==0)
//            {
//                PidInit(&LSpeed_PID);//pid系数设置
//                PidInit(&RSpeed_PID);
//                LSpeed_PID.kp=360;
//                LSpeed_PID.ki=10;
//                LSpeed_PID.kd=0.2;
//                RSpeed_PID.kp=360;
//                RSpeed_PID.ki=10;
//                RSpeed_PID.kd=0.2;
//                mark=1;
//                Target_Speed1=42;
//                Target_Speed2=37;
//            }
//            if(mark==1&&distance>=65)
//            {
//                mark=2;
//
//            }
//            if(mark==2&&distance<=40)
//            {
//                mark=3;
//                PidInit(&LSpeed_PID);//pid系数设置
//                PidInit(&RSpeed_PID);
//                LSpeed_PID.kp=450;
//                LSpeed_PID.ki=3;
//                LSpeed_PID.kd=0.1;
//                RSpeed_PID.kp=450;
//                RSpeed_PID.ki=3;
//                RSpeed_PID.kd=0.1;
//                Target_Speed1=21;
//                Target_Speed2=21;
//            }
            if(i&&pointY<45&&Ybreakmark==0)
            {
                ImageAddingLine(imageSide, 1, pointX,pointY, 0, ROAD_START_ROW);
                j=1;
            }
            if(i&&j&&pointY>45&&Ybreakmark==0)
            {
                ImageAddingLine(imageSide, 1, 130,30, 0, ROAD_START_ROW);
            }

            if(i&&pointY<45&&Ybreakmark==1)
            {
                ImageAddingLine(imageSide, 2, pointX,pointY, 159, ROAD_START_ROW);
                j=1;
            }
            if(i&&j&&pointY>45&&Ybreakmark==1)
            {
                ImageAddingLine(imageSide, 2, 30,30, 159, ROAD_START_ROW);
            }


                if(j==1&&i==0)
                {
                    Ybreakmark++;
                     j=0;
                    *state=0;
//                    PidInit(&LSpeed_PID);//pid系数设置
//                    PidInit(&RSpeed_PID);
//                    LSpeed_PID.kp=230;
//                    LSpeed_PID.ki=3;
//                    LSpeed_PID.kd=0.1;
//                    RSpeed_PID.kp=230;
//                    RSpeed_PID.ki=3;
//                    RSpeed_PID.kd=0.1;
//                    Target_Speed1=23;
//                    Target_Speed2=23;
                }
            break;

    }
}

uint8_t ZebraTest(uint8_t imageInput[LCDH][LCDW], uint8_t *flag, uint8_t state)
{
    uint8_t i=0,count=0,j=0;
    switch (state)
    {
        case 1:
    for(i=110;i>30;i--)
    {
        if(imageInput[i][80]==0&&imageInput[i-1][80]!=0)
         count++;
        if(imageInput[i][80]!=0&&imageInput[i-1][80]==0)
         count++;
        if(count==1)
        {
            j=i;
        }
        if(count>9)
        {
            *flag=1;
            return j;
            break;
        }
    }
         return 0;
     break;

        case 2:

     for(i=110;i>30;i--)
     {
         if(imageInput[i][140]==0&&imageInput[i-1][140]!=0)
          count++;
         if(imageInput[i][140]!=0&&imageInput[i-1][140]==0)
          count++;
         if(count>5)
         {
             return 1;
             break;
         }
     }
          return 0;
          break;

        case 3:

            for(i=100;i>60;i--)
            {
                if(imageInput[50][i]==0&&imageInput[50][i-1]!=0)
                 count++;
                if(imageInput[50][i]!=0&&imageInput[50][i-1]==0)
                 count++;
                if(count>6)
                {
                    return 1;
                    break;
                }
            }

          return 0;
          break;

        case 4:

     for(i=110;i>50;i--)
     {
         if(imageInput[100][i]==0&&imageInput[100][i-1]!=0)
          count++;
         if(imageInput[100][i]!=0&&imageInput[100][i-1]==0)
          count++;
         if(count>5)
         {
             return 1;
             break;
         }
     }
          return 0;
          break;

        case 5:

     for(i=110;i>50;i--)
     {
         if(imageInput[90][i]==0&&imageInput[90][i-1]!=0)
          count++;
         if(imageInput[90][i]!=0&&imageInput[90][i-1]==0)
          count++;
         if(count>5)
         {
             return 1;
             break;
         }
     }
          return 0;
          break;

        case 6:

     for(i=110;i>50;i--)
     {
         if(imageInput[110][i]==0&&imageInput[110][i-1]!=0)
          count++;
         if(imageInput[110][i]!=0&&imageInput[110][i-1]==0)
          count++;
         if(count>6)
         {
             return 1;
             break;
         }
     }
          return 0;
          break;

  }
    return 0;
}

/*!
  * @brief    停车线处理
  *
  * @param    imageSide  ： 边线数组
  * @param    state      ： 停车状态  1：车库在左侧   2：车库在右侧
  * @param    speed      ： 速度
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
void ZebraProcess(uint8_t imageInput[LCDH][LCDW] ,uint8_t imageSide[LCDH][2], uint8_t* state)
{
    uint8_t i=0,j=0,py=0,count=0;
    static int a=0,b=0;
   switch (*state)
  {
    case 1:
        Target_Speed1=17;
        Target_Speed2=17;
        i=ZebraTest(imageInput,&py,1);
        if(i>100)
         a=1;
        if(a)
        {
            ImageAddingLine(imageSide, 1, 10, 30, 0, ROAD_START_ROW);
            ImageAddingLine(imageSide, 2, 45, 35, 159, ROAD_START_ROW);
        }
        j=ZebraTest(imageInput,&py,2);
    if(i==0&&j==0)
    {
        *state=2;
//        Target_Speed1=18.5;
//        Target_Speed2=18.5;
        a=0;
    }
    break;
    case 2:

        Target_Speed1=17;
        Target_Speed2=17;
        i=Testside(imageSide,3,30);
//        pointY = 0;
//        pointX = 0;
//        Roundabout_Get_UpDowmSide(imageInput, UpdowmSide, 1);
        if(i==0)
        {
            ImageAddingLine(imageSide, 1, 10, 30, 0, ROAD_START_ROW);
            ImageAddingLine(imageSide, 2, 45, 35, 159, ROAD_START_ROW);
        }
        else
        {
            *state=3;
            break;
        }

        break;
    case 3:
//        if(g_ucFlagFork!=0)
//        {
//            Target_Speed1=18;
//            Target_Speed2=18;
//        }
//        else
//        {
//            Target_Speed1=22;
//            Target_Speed2=22;
//        }
        Target_Speed1=19;
        Target_Speed2=19;
        i=ZebraTest(imageInput,&py,3);

        if(i&&Roundmark==3)
        {

            *state=4;
            ImageGetSide(Bin_Image, ImageSide,2);
//            ImageAddingLine(imageSide, 1, 80, 30, 0, ROAD_START_ROW);
//            ImageAddingLine(imageSide, 2, 80, 30, 159, ROAD_START_ROW);
         }


        break;


    case 4:
        Target_Speed1=19;
        Target_Speed2=19;
        j=ZebraTest(imageInput,&py,4);
        if(j==0&&a==0)
            ImageGetSide(Bin_Image, ImageSide,2);
        if(j==1)
        {
            ImageGetSide(Bin_Image, ImageSide,2);
            a=1;
        }
        if(j==0&&a==1)
        {
            *state=5;
            a=0;
        }
        break;

    case 5:
//        if(g_ucFlagRoundabout!=0&&g_ucFlagFork!=0)
//        {
//            Target_Speed1=20;
//            Target_Speed2=20;
//        }
//        else
//        {
//            Target_Speed1=21;
//            Target_Speed2=21;
//        }
        Target_Speed1=0;
        Target_Speed2=0;
        i=ZebraTest(imageInput,&py,3);
        j=ZebraTest(imageInput,&py,6);
        if(i)
         a=1;
        if(a)
        {
            ImageGetSide(Bin_Image, ImageSide,3);
        }
        if(j)
        {
            b=1;
            Target_Speed1=30;
            Target_Speed2=30;
        }
        if(j==0&&b==1)
            *state=6;
        break;

    case 6:
        CCU6_DisableInterrupt(CCU60, CCU6_Channel1);
        ImageAddingLine(imageSide, 1,0, 40, 0, ROAD_START_ROW);
        ImageAddingLine(imageSide, 2, 50,40, 159, ROAD_START_ROW);
        Carback();
         count=ZebraTest(imageInput,&py,1);
            if(count<=90&&py)
            {
                *state=0;
                CCU6_DisableInterrupt(CCU60, CCU6_Channel0);

            }



        break;
  }
}

/*!
  * @brief    根据主跑行，求取舵机偏差
  *
  * @param
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
int16_t RoadGetSteeringError(uint8_t imageSide[LCDH][2], uint8_t lineIndex)
{
    int16_t i=0,j=0,err=0;
    i= imageSide[lineIndex][0] + imageSide[lineIndex][1] - 159;
//    err=0.0012*i*i;
//    if(err>1.4)
//        err=1.4;
    PidInit(&servo_PID1);
//    servo_PID.kp=1.6+err;
    servo_PID1.kd=0.0802;
    servo_PID1.ki=0;
    j=PidLocCtrl(&servo_PID1,i);

    return j;

}


int16_t RoadGetSteeringError1(uint8_t imageSide[LCDH][2], uint8_t lineIndex)
{
    int16_t i=0;
    i= imageSide[lineIndex][0] + imageSide[lineIndex][1] - 159;

    return i;

}

int16_t RoadGetSteeringError2(uint8_t imageSide[LCDH][2], uint8_t lineIndex)
{
    int16_t i=0,m=0;
    static int16_t j=0;
    i= imageSide[lineIndex][0] + imageSide[lineIndex][1] - 159;
    m=i-j;
    j=i;
    return m;

}
/*!
  * @brief    判断是否丢线
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  * @param    lineIndex  ： 行
  *
  * @return   0：没有丢线   1:左边丢线  2：右边丢线  3： 左右都丢线   4：错误
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
uint8_t RoadIsNoSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[LCDH][2], uint8_t lineIndex)
{
    uint8_t state = 0;
    uint8_t i = 0;
    static uint8_t last = 78;

    imageOut[lineIndex][0] = 0;
    imageOut[lineIndex][1] = 159;
    /* 用距离小车比较近的行 判断是否丢线 */
    for(i = last; i > 1; i--)
    {
        if(imageInput[lineIndex][i])
        {
            imageOut[lineIndex][0] = i;
            break;
        }
    }

    if(i == 1)
    {
        /* 左边界丢线 */
        state = 1;
    }


    for(i = last; i < 159; i++)
    {
        if(imageInput[lineIndex][i])
        {
            imageOut[lineIndex][1] = i;
            break;
        }
    }

    if(i == 159)
    {
        /* 左右边界丢线 */
        if(state == 1)
        {
            state = 3;
        }

        /* 右边界丢线 */
        else
        {
            state = 2;
        }

    }
    if(imageOut[lineIndex][1] <= imageOut[lineIndex][0])
    {
        state = 4;
    }
    return state;

}


/*!
  * @brief    丢线处理
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  * @param    mode       ： 那边丢线？   1：左边丢线  2：右边丢线
  * @param    lineIndex  ： 丢线行数
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
void RoadNoSideProcess(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[LCDH][2], uint8_t mode, uint8_t lineIndex)
{
    uint8_t i = 0, j = 0, count = 0;

    switch(mode)
    {
      case 1:
        for(i = imageOut[lineIndex][1]; i > 25; i--)
        {
            count++;
            for(j = lineIndex; j > ROAD_END_ROW && lineIndex > count; j--)
            {
                if(imageInput[j][i])
                {
                    imageOut[lineIndex - count][0] = 25;
                    imageOut[lineIndex - count][1] = i;
                    break;
                }

            }
        }
        break;


      case 2:
        for(i = imageOut[lineIndex][0]; i < 135; i++)
        {
            count++;
            for(j = lineIndex; j > ROAD_END_ROW && lineIndex > count; j--)
            {
                if(imageInput[j][i])
                {
                    imageOut[lineIndex - count][0] = i;
                    imageOut[lineIndex - count][1] = 135;
                    break;
                }

            }
        }
        break;

    }

}



/*!
  * @brief    获取边线
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  *
  * @return   是否丢线
  *
  * @note     思路：从距离车头较近的行开始从中间向两边搜线
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
uint8_t ImageGetSide(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[LCDH][2],uint8_t mode)
{
    uint8_t i = 0, j = 0;

 switch(mode)
 {
     case 1:
    /* 离车头近的40行 寻找边线 */
    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
    {
        imageOut[i][0] = 25;
        imageOut[i][1] = 135;

        /* 根据边界连续特性 寻找边界 */
        for(j = imageOut[i+1][0] + 23; j > 25; j--)
        {
            if(!imageInput[i][j])
            {
                imageOut[i][0] = j;
                break;
            }
        }
        for(j = imageOut[i+1][1] - 23; j < 135; j++)
        {
            if(!imageInput[i][j])
            {
                imageOut[i][1] = j;
                break;
            }
        }
    }
        break;
//        /* 如果左边界 即将超出中线 则检查是否右丢线 */
//        if(imageOut[i][0] > (LCDW/2 - 10) && imageOut[i][1] >  (LCDW - 5))
//        {
//            /* 右丢线处理 */
//            RoadNoSideProcess(imageInput, imageOut, 2, i);
//
//            if(i > 70)
//            {
//                imageOut[i][0] += 50;
//            }
//            return 1;
//        }
//
//        /* 如果右边界 即将超出中线 则检查是否左丢线 */
//        if(imageOut[i][1] < (LCDW/2 + 10) && imageOut[i][0] <  (5))
//        {
//            /* 左丢线处理 */
//            RoadNoSideProcess(imageInput, imageOut, 1, i);
//
//            if(i > 70)
//            {
//                imageOut[i][1] -= 50;
//            }
//            return 2;
//
//        }
     case 2:
         for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
          {
              imageOut[i][0] = 25;
              imageOut[i][1] = 135;

              /* 根据边界连续特性 寻找边界 */
              for(j =20; j<70; j++)
              {
                  if(!imageInput[i][j])
                  {
                      imageOut[i][0] = j;
                      break;
                  }

              }


         }
         for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
         {
                 imageOut[i][1]=157-imageOut[i][0];
         }
         break;

     case 3:
         for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
          {
              imageOut[i][0] = 25;
              imageOut[i][1] = 135;

              /* 根据边界连续特性 寻找边界 */
              for(j =140; j>90; j--)
              {
                  if(!imageInput[i][j])
                  {
                      imageOut[i][1] = j;
                      break;
                  }

              }


         }
         for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
         {
             imageOut[i][0]=159-imageOut[i][1];
         }
         break;

   }
 return 0;
}


uint8_t filter(uint8_t imageInput[LCDH][2])
{
    uint8_t i=0,count=0;
    for(i=ROAD_START_ROW;i>ROAD_END_ROW;i--)
    {
        if(imageInput[i][0]==25)
            count++;
    }
    if(count>80)
        for(i=ROAD_START_ROW;i>ROAD_END_ROW;i--)
        {
            imageInput[i][0]=25;
        }
    for(i=ROAD_START_ROW;i>ROAD_END_ROW;i--)
    {
        if(imageInput[i][1]==135)
            count++;
    }
    if(count>80)
        for(i=ROAD_START_ROW;i>ROAD_END_ROW;i--)
        {
            imageInput[i][1]=135;
        }
    return 0;
}

/*!
  * @brief    获取边线  1是左边 2是右边
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  *
  * @return   是否丢线
  *
  * @note     思路：从距离车头较近的行开始从中间向两边搜线
  *
  * @see
  *
  * @date     2021/11/30 星期二
  */
uint8_t UpdownSideGet(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[2][LCDW],uint8_t mode)
{
    uint8_t i = 0, j = 0;
    uint8_t last = 100;

    imageOut[0][159] = 0;
    imageOut[1][159] = 0;
    /* 用中线比较近的行 判断是否丢线 */
    switch(mode)
    {
        case 1:
    for(i = last; i >= 0; i--)
    {
        if(!imageInput[i][50])
        {
            imageOut[0][50] = i;
            break;
        }
    }


    /* 中线往左 寻找边线 */
    for(i = 35-1; i > 30; i--)
    {
        imageOut[0][i] = 0;
        imageOut[1][i] = 119;

        /* 根据边界连续特性 寻找边界 */
        for(j = imageOut[0][i+1] + 10; j > 30; j--)
        {
            if(!imageInput[j][i])
            {
                imageOut[0][i] = j;
                break;
            }
        }
        for(j = imageOut[1][i+1] - 10; j < 130; j++)
        {
            if(!imageInput[j][i])
            {
                imageOut[1][i] = j;
                break;
            }
        }
    }
    /*中线往右 寻找边线*/
    for(i = 35+1; i < 90; i++)
        {
            imageOut[0][i] = 0;
            imageOut[1][i] = 119;

            /* 根据边界连续特性 寻找边界 */
            for(j = imageOut[0][i-1] + 10; j > 30; j--)
            {
                if(!imageInput[j][i])
                {
                    imageOut[0][i] = j;
                    break;
                }
            }
            for(j = imageOut[1][i-1] - 10; j < 110; j++)
            {
                if(!imageInput[j][i])
                {
                    imageOut[1][i] = j;
                    break;
                }
            }
        }
    break;
        case 2:
       for(i = last; i >= 0; i--)
       {
           if(!imageInput[i][110])
           {
               imageOut[0][110] = i;
               break;
           }
       }


       /* 中线往左 寻找边线 */
       for(i = 125-1; i > 70; i--)
       {
           imageOut[0][i] = 0;
           imageOut[1][i] = 119;

           /* 根据边界连续特性 寻找边界 */
           for(j = imageOut[0][i+1] + 10; j > 30; j--)
           {
               if(!imageInput[j][i])
               {
                   imageOut[0][i] = j;
                   break;
               }
           }
           for(j = imageOut[1][i+1] - 10; j < 110; j++)
           {
               if(!imageInput[j][i])
               {
                   imageOut[1][i] = j;
                   break;
               }
           }
       }
       /*中线往右 寻找边线*/
       for(i = 125+1; i < 130; i++)
           {
               imageOut[0][i] = 0;
               imageOut[1][i] = 119;

               /* 根据边界连续特性 寻找边界 */
               for(j = imageOut[0][i-1] + 10; j > 30; j--)
               {
                   if(!imageInput[j][i])
                   {
                       imageOut[0][i] = j;
                       break;
                   }
               }
               for(j = imageOut[1][i-1] - 10; j < 110; j++)
               {
                   if(!imageInput[j][i])
                   {
                       imageOut[1][i] = j;
                       break;
                   }
               }
           }
       break;
        case 3:
       for(i = last; i >= 0; i--)
       {
           if(!imageInput[i][80])
           {
               imageOut[0][80] = i;
               break;
           }
       }


       /* 中线往左 寻找边线 */
       for(i = 80-1; i > 30; i--)
       {
           imageOut[0][i] = 0;
           imageOut[1][i] = 119;

           /* 根据边界连续特性 寻找边界 */
           for(j = imageOut[0][i+1] + 10; j > 20; j--)
           {
               if(!imageInput[j][i])
               {
                   imageOut[0][i] = j;
                   break;
               }
           }

       }
       /*中线往右 寻找边线*/
       for(i = 80+1; i < 130; i++)
           {
               imageOut[0][i] = 0;
               imageOut[1][i] = 119;

               /* 根据边界连续特性 寻找边界 */
               for(j = imageOut[0][i-1] + 10; j > 20; j--)
               {
                   if(!imageInput[j][i])
                   {
                       imageOut[0][i] = j;
                       break;
                   }
               }

           }
       break;

    }
    return 0;
}

/*!
  * @brief    除单一的噪点
  *
  * @param
  *
  * @return
  *
  * @note     思路： 检查边沿邻域内的9个点，如果大于设置值，则保留该点
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
void ImagePortFilter(uint8_t imageInput[LCDH][LCDW], uint8_t imageOut[LCDH][LCDW])
{
    uint8_t temp = 0;

    for(int i = 1; i < LCDH - 1; i++)
    {
        for(int j = 1; j < LCDW - 1; j++)
        {
            temp = imageInput[i-1][j-1] + imageInput[i-1][j] + imageInput[i-1][j+1] +
                   imageInput[i  ][j-1] + imageInput[i  ][j] + imageInput[i  ][j+1] +
                   imageInput[i+1][j-1] + imageInput[i+1][j] + imageInput[i+1][j+1];

            /* 邻域内5个点是边沿 则保留该点 可以调节这里优化滤波效果 */
            if(temp > 4)
            {
                imageOut[i][j] = 1;
            }
            else
            {
                imageOut[i][j] = 0;
            }

        }
    }
}

/*超声波测距*/
float Testdistance(void)
{
    unsigned short temp_val=0;
    float distemp=0.0;
    ADC_InitConfig(ADC0, 8000);
    temp_val=ADC_ReadAverage(ADC0,20);
    distemp=temp_val*3.3/4095;
    distemp=(-13.2*distemp*distemp*distemp)+72.84*distemp*distemp-140*distemp+107.12;
    if (distemp>80.0)
        distemp=80.0;
    if (distemp<10.0)
        distemp=10.0;
    return distemp;
}

/*检测上边线是否有弧 有弧反馈1*/
uint8_t TestUpside(uint8_t UpdowmSide[2][LCDW],uint8_t* flag)
{
    uint8_t i=0,num=0, inc=0,dec=0,pointX,pointY;
    static uint8_t a=0;
    for(i = 120; i > 40; i--)
        {
          if(UpdowmSide[0][i] != 0 && UpdowmSide[0][i+1] != 0)
          {
              if(UpdowmSide[0][i] == UpdowmSide[0][i+1])
              {
                  num++;
                  continue;
              }
              if(UpdowmSide[0][i] > UpdowmSide[0][i+1]&&a==0)
              {

                  inc++;
                  inc+=num;
                  num=0;
              }
              if(UpdowmSide[0][i] < UpdowmSide[0][i+1])
              {
                  a=1;
                  dec++;
                  dec+=num;
                  num=0;
              }
              /* 有弧线 */
              if(inc > 3 && dec > 3)
              {
                  a=0;
                 for(i = 40; i < 120; i++)
                   {
                    if(UpdowmSide[0][i] > pointX)
                     {
                        pointX=UpdowmSide[0][i] ;
                        pointY=i;
                      }
                   }
                *flag = pointY;
                return 1;
              }
          }
          else
          {
              inc = 0;
              dec = 0;
              num = 0;
              a=0;
          }
        }
      return 0;
}


/*!
  * @brief    边线数组
  *
  * @note
  */
uint8_t ImageSide[LCDH][2];
uint8_t UpdowmSide[2][LCDW];
uint8_t spinodalX;
uint8_t spinodalY;


void TFT_Show_Camera_Info(void)
{
    //按下K2锁死屏幕画面，不可恢复
//    if(KEY_Read(KEY2)==0) while(1);
       /* 调试时可以打开这里 */
    if(KEY_Read(KEY0)==0)
    {
        //TFTSPI_BinRoad(0, 0, LCDH, LCDW, (uint8_t*)Image_Use);        //图像显示
        TFTSPI_BinRoad(0, 0, LCDH, LCDW, (unsigned char *) Bin_Image);  //显示边缘提取图像
        TFTSPI_BinRoadSide(ImageSide);                                  //左右边线
        TFTSPI_BinRoad_UpdownSide(UpdowmSide);                          //上下边线
        TFTSPI_Draw_Line(0, ROAD_MAIN_ROW, 159, ROAD_MAIN_ROW, u16RED); //领跑行显示
        TFTSPI_Draw_Line(80, 0, 80, 119, u16RED);                       //显示中线
    }
    else
   {
        TFTSPI_CLS(u16BLACK);                   // 清屏
        TFTSPI_BinRoadSide(ImageSide);          //左右边线
        TFTSPI_BinRoad_UpdownSide(UpdowmSide);  //上下边线
    }
    char txt[32];
    sprintf(txt, "%05d", g_sSteeringError);         //误差值
    TFTSPI_P6X8Str(0, 15, txt, u16RED, u16BLUE);

    sprintf(txt, "%02d", g_ucFlagRoundabout);       //环岛标志
    TFTSPI_P6X8Str(8, 15, txt, u16RED, u16BLUE);

    sprintf(txt, "%02d", g_ucFlagZebra);                //T口标志
    TFTSPI_P6X8Str(12, 15, txt, u16RED, u16BLUE);

    sprintf(txt, "%02d", g_ucFlagFork);             //Y口标志
    TFTSPI_P6X8Str(16, 15, txt, u16RED, u16BLUE);

//    sprintf(txt, "%02d", g_ucFlagZebra);            //斑马线
//    TFTSPI_P6X8Str(20, 15, txt, u16RED, u16BLUE);


//    sprintf(txt, "%d", );
//    TFTSPI_P6X8Str(23, 15, txt, u16RED, u16BLUE);

}
/*************************************************************************
 *  函数名称：void CameraCar(void)
 *  功能说明：电磁车双电机差速控制
 -->1.入门算法：简单的分段比例控制算法，教学演示控制算法；
 2.进阶算法：PID典型应用控制算法，教学演示控制算法；
 3.高端算法：改进粒子群协同控制算法；
 *  参数说明：无
 *  函数返回：无
 *  修改时间：2020年10月28日
 *  备    注：驱动2个电机
 *************************************************************************/
static uint8_t g_ucFlagRoundabout_flag = 0;

//环岛元素处理，其中自行修改得参数与小车的速度，误差放大比例有关，需要同学们自己根据实际情况来修改
void CameraCar (void)
{

    ////////////////////////车库识别代码///////////////////////////
   if(g_ucFlagRoundabout == 0 &&  g_ucFlagFork == 0 )
  {
        /* 检测车库 */
       ZebraTest(Bin_Image, &g_ucFlagZebra,1);
    }
   if(g_ucFlagRoundabout == 0 &&  g_ucFlagFork == 0 )
   {
       if(g_ucFlagZebra)
       {
           ZebraProcess(Bin_Image,ImageSide,&g_ucFlagZebra);
       }
   }


     if(g_ucFlagRoundabout == 0 && g_ucFlagFork == 0&&g_ucFlagZebra!=1&&g_ucFlagZebra!=4&&g_ucFlagZebra!=2&&g_ucFlagZebra!=6)
     {
         // 检测环岛
         RoadIsRoundabout(UpdowmSide, Bin_Image, ImageSide, &g_ucFlagRoundabout);
     }
    if(g_ucFlagRoundabout)
     {
//        Target_Speed1=19;
//        Target_Speed2=19;
        g_ucFlagRoundabout_flag = 1;
       //   环岛处理
        RoundaboutProcess(Bin_Image, ImageSide, UpdowmSide, &g_ucFlagRoundabout);

     }


     /************************************************************************
       2021/7/19测试代码  Y形路口
       ************************************************************************/
     if(g_ucFlagRoundabout == 0 && g_ucFlagFork == 0&&g_ucFlagZebra!=1&&g_ucFlagZebra!=4 &&g_ucFlagZebra!=2&&g_ucFlagZebra!=6)
       {
           RoadIsFork(UpdowmSide, ImageSide, &g_ucFlagFork);
       }

       if(g_ucFlagFork)//遇到岔口
       {

           // Y字处理
           ForkProcess(UpdowmSide, ImageSide, &g_ucFlagFork);
       }

     /* 根据主跑行，求取舵机偏差 */
     g_sSteeringError=RoadGetSteeringError1(ImageSide, ROAD_MAIN_ROW);
     g_sSteeringError1=RoadGetSteeringError2(ImageSide, ROAD_MAIN_ROW);
     //偏差放大
     ServoDuty = RoadGetSteeringError(ImageSide, ROAD_MAIN_ROW);
     //偏差限幅
     if(ServoDuty>160)    ServoDuty=160;
     if(ServoDuty<-160)   ServoDuty=-160;
     //舵机打角
     ServoCtrl(Servo_Center_Mid-ServoDuty);
}
