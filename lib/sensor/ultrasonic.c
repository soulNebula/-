#include "ultrasonic.h"
#include "timer.h"
#include "usart3.h"

/*
 * HC-SR04 一次测距只发一个 TRIG；两次触发之间必须留足测量周期（手册建议 >= 60 ms）。
 * 旧实现一次调用连续发两次触发、只隔 15 ms，第二次常被模块忽略；连续调用时更可能
 * 两次都落在模块恢复期里，表现为一直返回 -1（超时）。
 */
#define ULTRASONIC_MIN_INTERVAL_MS   65U  // 相邻两次 TRIG 的最小间隔（60 ms + 1 ms 余量）
#define ULTRASONIC_ECHO_TIMEOUT      20000 // 等待 ECHO 翻转的最大循环次数（实测约 35 ms）
#define ULTRASONIC_MAX_ATTEMPTS      5U   // 丢失回波按测量周期重试，最多 5 次（相邻仍 >=65 ms）

static uint8_t  s_have_last_trigger;
static uint32_t s_last_trigger_ms;

/* 诊断计数器：仅累加 RAM 变量，便于 ST-Link 无串口读取测距成功率；不影响控制逻辑 */
volatile uint32_t g_us_debug_calls;      /* UltrasonicGetLength() 调用次数 */
volatile uint32_t g_us_debug_attempts;   /* 实际发出的 TRIG 次数 */
volatile uint32_t g_us_debug_ok;         /* 成功采到回波的次数 */
volatile uint32_t g_us_debug_retry_ok;   /* 其中靠重试成功的次数 */
volatile uint32_t g_us_debug_fail;       /* 5 次尝试全部超时的调用次数 */


void Ultrasonic_Init(void)
{
		GPIO_InitTypeDef GPIO_InitStructure;

		RCC_APB2PeriphClockCmd (ULTRASONIC_TRIG_GPIO_CLK | ULTRASONIC_ECHO_GPIO_CLK, ENABLE );	// 打开 GPIOB / GPIOC 时钟
		GPIO_InitStructure.GPIO_Pin = ULTRASONIC_TRIG_GPIO_PIN;			// 配置连接 传感器TRIG 的单片机引脚模式
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;						// 设置为推挽输出
		GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;					// 输出速度 50 MHz
		GPIO_Init(ULTRASONIC_TRIG_GPIO_PORT, &GPIO_InitStructure);			// PB5 = TRIG
		TRIG_Send = 0;													// 空闲时 TRIG 保持低电平

		GPIO_InitStructure.GPIO_Pin = ULTRASONIC_ECHO_GPIO_PIN;			// 配置连接 传感器ECHO 的单片机引脚模式
		GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;						// 下拉输入：模块没接时稳定读到低电平
		GPIO_Init(ULTRASONIC_ECHO_GPIO_PORT, &GPIO_InitStructure);			// PC14 = ECHO（经分压）

		TIM3_Init_Us();												// ECHO 脉宽计时用 TIM3（TIM4 已给电机 PWM）
		s_have_last_trigger = 0;
		s_last_trigger_ms = 0;
		g_us_debug_calls = 0;
		g_us_debug_attempts = 0;
		g_us_debug_ok = 0;
		g_us_debug_retry_ok = 0;
		g_us_debug_fail = 0;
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



/* 保证相邻 TRIG 的起点间隔 >= 65 ms；时基为 Usart3 初始化后的 TIM2 1 ms 计数 */
static void Ultrasonic_WaitCycle(void)
{
   uint32_t elapsed;

   if (!s_have_last_trigger) return;
   elapsed = (uint32_t)(Usart3_Millis() - s_last_trigger_ms);
   if (elapsed < ULTRASONIC_MIN_INTERVAL_MS)
   {
      Delay_ms(ULTRASONIC_MIN_INTERVAL_MS - elapsed);
   }
}

/* 一次触发并测脉宽；-1.0f 表示本次未采到完整的 ECHO 高脉冲 */
static float Ultrasonic_MeasureOnce(void)
{
   u32 t;

   Ultrasonic_WaitCycle();
   s_last_trigger_ms = Usart3_Millis();
   s_have_last_trigger = 1;

   TRIG_Send = 1;                       // >= 10 us 的高脉冲启动一次测距
   Delay_us(20);
   TRIG_Send = 0;

   if (WaitEcho(0, ULTRASONIC_ECHO_TIMEOUT) != 0) return -1.0f;  // 等上升沿

   OpenTimerForHc();
   if (WaitEcho(1, ULTRASONIC_ECHO_TIMEOUT) != 0)                // 等下降沿
   {
      CloseTimerForHc();
      return -1.0f;
   }
   CloseTimerForHc();
   t = GetEchoTimer();

   return ((float)t) / 58.0f;            // 高电平微秒数 / 58 = 厘米
}

/*
 * 对外测距接口，返回距离（cm）；连续 5 次均未采到回波才返回 -1.0f。
 * 每次重试前由 Ultrasonic_WaitCycle() 保证相邻 TRIG 的间隔；调用前 Usart3_Init() 必须已执行。
 */
float UltrasonicGetLength(void)
{
   u8 attempt;

   g_us_debug_calls++;
   for (attempt = 0; attempt < ULTRASONIC_MAX_ATTEMPTS; attempt++)
   {
      float distance = Ultrasonic_MeasureOnce();
      g_us_debug_attempts++;
      if (distance >= 0.0f)
      {
         g_us_debug_ok++;
         if (attempt > 0) g_us_debug_retry_ok++;
         return distance;
      }
   }
   g_us_debug_fail++;
   return -1.0f;
}

/* 周期监测用：只尝试一次，不在本函数内连续等多个 65ms 周期。
   仍受 Ultrasonic_WaitCycle() 的硬件触发间隔保护。 */
float Ultrasonic_TryGetLength(void)
{
   float distance = Ultrasonic_MeasureOnce();
   g_us_debug_calls++;
   g_us_debug_attempts++;
   if (distance >= 0.0f) g_us_debug_ok++;
   else g_us_debug_fail++;
   return distance;
}
