#include "ultrasonic.h"
#include "timer.h"

#define ULTRASONIC_SAMPLE_COUNT      2     // 每次取 2 次测量求平均（速度优先，避障要快）
#define ULTRASONIC_SAMPLE_INTERVAL   15    // 两次触发的间隔（ms）
#define ULTRASONIC_ECHO_TIMEOUT      20000 // 等待 ECHO 翻转的最大循环次数（约 30~40ms）


void Ultrasonic_Init(void)
{
		GPIO_InitTypeDef GPIO_InitStructure;

		RCC_APB2PeriphClockCmd (ULTRASONIC_GPIO_CLK, ENABLE );			// 打开连接 超声波传感器 的单片机引脚端口时钟
		GPIO_InitStructure.GPIO_Pin = ULTRASONIC_TRIG_GPIO_PIN;			// 配置连接 传感器TRIG 的单片机引脚模式
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;						// 设置为推挽输出
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;					// 输出速度 50 MHz
		GPIO_Init(ULTRASONIC_GPIO_PORT, &GPIO_InitStructure);				// 初始化
		TRIG_Send = 0;													// 空闲时 TRIG 保持低电平

		GPIO_InitStructure.GPIO_Pin = ULTRASONIC_ECHO_GPIO_PIN;			// 配置连接 传感器ECHO 的单片机引脚模式
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;						// 下拉输入：模块没接时稳定读到低电平
		GPIO_Init(ULTRASONIC_GPIO_PORT, &GPIO_InitStructure);				// 初始化

		TIM3_Init_Us();												// ECHO 脉宽计时用 TIM3（TIM4 已给电机 PWM）
}


/*
 * 等待 ECHO 电平翻转
 * level      : 当前电平（0 = 正在等它变高，1 = 正在等它变低）
 * timeout_us : 超时循环次数，每次约 1~3 us
 * 返回       : 0 = 等到，1 = 超时
 */
static u8 WaitEcho(u8 level, u32 timeout_us)
{
   while (ECHO_Reci == level)
   {
      if (timeout_us == 0)
      {
         return 1;
      }
      timeout_us--;
      Delay_us(1);
   }
   return 0;
}



/*
 * 通过 TIM3 计数器值推算距离
 * 返回 -1.0f 表示 ECHO 超时（传感器没接、坏掉或超出量程）
 */
float UltrasonicGetLength(void)     // 返回距离参数
{
   u32 t;
   int i;
   uint8_t done = 0;
   float sum = 0.0f;

   for (i = 0; i < ULTRASONIC_SAMPLE_COUNT; i++)
   {
      TRIG_Send = 1;					// 给 TRIG 一个 >=10us 的高脉冲，启动一次测距
      Delay_us(20);
      TRIG_Send = 0;

      if (WaitEcho(0, ULTRASONIC_ECHO_TIMEOUT) == 0)	// 等 ECHO 变高
      {
         OpenTimerForHc();				// ECHO 变高的同时开始计时

         if (WaitEcho(1, ULTRASONIC_ECHO_TIMEOUT) == 0)	// 等 ECHO 变低
         {
            CloseTimerForHc();
            t = GetEchoTimer();			// 读取高电平的微秒数
            sum += ((float)t / 58.0f);	// cm
            done++;
         }
         else
         {
            CloseTimerForHc();
         }
      }

      Delay_ms(ULTRASONIC_SAMPLE_INTERVAL);	// 等上一次回波消失，避免干扰下一次测量
   }

   if (done == 0) return -1.0f;			// 两次都失败：当作测不到
   return sum / (float)done;
}
