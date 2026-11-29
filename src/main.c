// #include "Irtracking.h"             // 红外循迹模块（本工程只做避障，故注释掉）
// #include "LEDSEG.h"                 // 数码管显示模块（PA0~PA7，与超声波 PA0/PA1 冲突，本工程不再使用）
#include "stm32f10x.h"                  // 设备头文件（外设寄存器与标准库定义）
#include "Delay.h"                      // 延时函数模块
#include "robot.h"                      // 机器人运动控制模块（前进/后退/转向/刹车）
#include "Irobstacle.h"                 // 红外避障传感器模块
#include "Key.h"                        // 按键模块
#include "btlink.h"                      // 蓝牙下行命令（手机发字母遥控小车）
#include "voice.h"                       // SU-03	T 语音模块（USART2）
#include "light.h"                       // 车灯（PC13右/PB1左）
#include "beep.h"                        // 蜂鸣器（PB0，默认关）
#include "battery.h"                     // 电池电压检测（PA5 分压）
#include "Irtracking.h"                  // 红外循迹（PB12/PB13）
#include "lightsensor.h"                 // 光敏 AO（PA4 / ADC1_IN4）
#include "carstate.h"                    // 整车状态快照（Car_GetState）
#include "telemetry.h"                  // 蓝牙遥测（距离/速度/指令/避障/角度）
#include "usart3.h"                      // USART3 公共层（蓝牙）
#include "usart.h"
#include "timer.h"
#include "ultrasonic.h"
#include <stdio.h>


/* =======================================================================
 * 整车状态快照（改避障逻辑时用这一行取数据）
 *
 *   CarState_t st = Car_GetState();
 *   st.timestamp_ms / st.time_text  时间戳（上电毫秒 / "HH:MM:SS.mmm"）
 *   st.speed_scale                  移动速度系数（100 全速 / 50 降速 / 0 急停）
 *   st.left_speed / st.right_speed  两轮速度（0~100）
 *   st.left_dir / st.right_dir      +1 前进 / -1 后退 / 0 停
 *   st.left_rpm_est / right_rpm_est 估算转速 rpm（无编码器，按占空比换算）
 *   st.pwm_left / st.pwm_right      TIM4 CCR（0~100）
 *   st.duty_left / st.duty_right    占空比 %
 *   st.angle_deg / st.angle_dir     本次转弯角度与方向
 *   st.cmd / st.mode                当前指令 / 运行模式
 *   st.distance_cm                  超声波距离（<0 无效）
 *   st.obstacle_l / st.obstacle_r   左右避障是否触发
 * ======================================================================= */
CarState_t Car_GetState(void)
{
	return CarState_Read();
}


// 参数
#define AVOID_SPEED      100           	// 避障运行时电机速度
#define BACK_TIME        1000           // 检测到障碍物后的后退时间
#define SPIN_STEP_TIME   30             // 原地旋转时每一小步的持续时间
#define SPIN_MAX_STEPS   240            // 原地旋转的最大步数，防止一直打转（约 30ms×240=7.2s）
#define TRACK_ENABLE     0              // 0 = 暂停循迹（等新循迹模块到货后改 1）

// 避障确认：连续采样多次、至少命中 N 次才算真障碍，滤掉探头瞬时误判
#define OBST_SAMPLES     3              // 采样次数
#define OBST_HITS        2              // 至少命中几次
#define OBST_SAMPLE_MS   4              // 每次采样间隔
#define BEEP_ON_OBSTACLE 1              // 1 = 遇障蜂鸣器短鸣（替代语音播报，不依赖平台配置）

// 超声波
#define DIST_STOP_CM     15.0f          // 小于 15cm：急停
#define DIST_SLOW_CM     30.0f          // 15~30cm：降速
#define DIST_SLOW_SCALE  50             // 降速时的速度百分比（%）

// GPIO_Pin_15开始按键
static volatile uint8_t g_stop_request = 0;  // 停车0
static uint8_t g_speed_scale = 100;          // 速度百分比

// Check_Stop_Key()停车
static void Check_Stop_Key(void)
{
	if (g_stop_request) return;
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == 0)
	{
		Delay_ms(10);
		if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == 0)
		{
			g_stop_request = 1;		// 更新g_stop_request数据
		}
	}
}

// 超声波测距, >30 全速 / 15~30 降速 / <15 急停	
static void Update_Speed_Scale(float d)
{
	if (d < 0.0f)
		g_speed_scale = 100;
	else if (d < DIST_STOP_CM)
		g_speed_scale = 0;
	else if (d < DIST_SLOW_CM)
		g_speed_scale = DIST_SLOW_SCALE;
	else
		g_speed_scale = 100;

	CarState_SetSpeedScale(g_speed_scale);   // 同步给状态快照
}

// 循迹函数: PB13 = 左探头，PB12 = 右探头；高电平 = 压到黑线
#if TRACK_ENABLE
static void Robot_LineTrack(uint8_t spd)
{
	uint8_t tl = Left_Irtracking_Get();		// 左侧数据tl
	uint8_t tr = Right_Irtracking_Get();	// 右侧数据tr

	if (tl && !tr)                       // 只有左侧压线：右轮驱动，车头向左修正
	{
		makerobo_Left(spd, 0);
		Telemetry_SetMotion('L', spd);
	}
	else if (tr && !tl)                  // 只有右侧压线：左轮驱动，车头向右修正
	{
		makerobo_Right(spd, 0);
		Telemetry_SetMotion('R', spd);
	}
	else                                 // 双压线或都没压线：直行
	{
		makerobo_run(spd, 0);
		Telemetry_SetMotion('F', spd);
	}
}
#endif

/* 带滤波的避障判定：连续采样，多数命中才认。
 * 输出 *pL/*pR：1 = 无障碍，0 = 有障碍；返回值 1 = 至少一侧有障碍。 */
static uint8_t Obstacle_Scan(uint8_t *pL, uint8_t *pR)
{
	uint8_t i, lh = 0, rh = 0;

	for (i = 0; i < OBST_SAMPLES; i++)
	{
		if (Left_Irobstacle_Get() == 0)  lh++;
		if (Right_Irobstacle_Get() == 0) rh++;
		if (i + 1 < OBST_SAMPLES) Delay_ms(OBST_SAMPLE_MS);
	}

	*pL = (lh >= OBST_HITS) ? 0 : 1;
	*pR = (rh >= OBST_HITS) ? 0 : 1;
	return (uint8_t)((*pL == 0 || *pR == 0) ? 1 : 0);
}

// 红外避障处理函数(1: 无障碍 , 0: 有障碍)
void Robot_Avoidance(void)
{
	uint8_t L, R;
	uint16_t guard;                      	// 原地旋转步数计数器

	Check_Stop_Key();
	if (g_stop_request)
	{
		makerobo_brake(0);
		Telemetry_SetMotion('S', 0);	// 停止
		return;
	}

	if (!Obstacle_Scan(&L, &R))            // 滤波后判定：多数采样都无遮挡才走
	{
		uint8_t spd;
		if (g_speed_scale == 0)          // 超声波 < 15cm：急停
		{
			makerobo_brake(0);
			Telemetry_SetMotion('S', 0);
			return;
		}
		spd = (uint8_t)((AVOID_SPEED * g_speed_scale) / 100);	// 占空比的计算
		if (spd < 20) spd = 20;

// 循迹函数被调用
#if TRACK_ENABLE
		Robot_LineTrack(spd);
#else
		makerobo_run(spd, 0);
		Telemetry_SetMotion('F', spd);
#endif
		return;
	}

	// 's'刹车	'B'后腿
	// 以下为检测到障碍物逻辑(左或右至少一侧有障碍时的处理逻辑) 
	Telemetry_SetMotion('S', 0);
#if BEEP_ON_OBSTACLE
	Beep_On();                   // 遇障短鸣一声（模块平台没配播报词条时用它提示）
	Delay_ms(40);
	Beep_Off();
#endif
	Voice_ReportObstacle();		// 播报（平台配了 SAY_OBST 才会响）
	makerobo_brake(200);

	Telemetry_SetMotion('B', AVOID_SPEED);
	makerobo_back(AVOID_SPEED, BACK_TIME);
	Telemetry_SetMotion('S', 0);
	makerobo_brake(100);

	guard = 0;		// 清零旋转步数计数
	while ((Left_Irobstacle_Get() == 0 || Right_Irobstacle_Get() == 0) && guard < SPIN_MAX_STEPS)
	{
		Check_Stop_Key();
		if (g_stop_request)
		{
			Telemetry_SetMotion('S', 0);
			makerobo_brake(0);
			return;
		}
		Telemetry_SetMotion('Y', AVOID_SPEED);		// 计算角度积分
		makerobo_Spin_Right(AVOID_SPEED, SPIN_STEP_TIME);
		guard++;
	}
	Telemetry_SetMotion('S', 0);
	makerobo_brake(100);
}

// 自动灯光: 300ms 读一次光敏, 暗 -> 开灯, 亮 -> 关灯
static void AutoLight_Update(void)
{
	static uint32_t last_ms = 0;
	static uint8_t  print_cnt = 0;
	uint32_t now = Usart3_Millis();
	uint16_t adc;

	if ((uint32_t)(now - last_ms) < 300) return;
	last_ms = now;

	adc = LightSensor_Raw();
	if (LightSensor_IsDark()) Light_On();
	else                      Light_Off();

	/* 每 2 秒打印一次光敏 ADC 和灯状态，方便标定 LIGHT_DARK_TH（USART1 115200） */
	if (++print_cnt >= 7)
	{
		print_cnt = 0;
		printf("light: adc=%u th=%u dark=%d lamp=%s\r\n",
		       adc, LIGHT_DARK_TH, LightSensor_IsDark(),
		       GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13) ? "ON" : "OFF");
	}
}

// 超声波模块, 返回 -1 表示 ECHO 超时
void ultrasonic(void)
{
	// distance超声波距离
	float distance = UltrasonicGetLength();
	Telemetry_SetDistance(distance);     // 输出超声波距离
	Voice_SetDistance(distance);         // 语音查询距离时用这个值
	Update_Speed_Scale(distance);
	if (distance < 0.0f)
		printf("ultrasonic: timeout\r\n");
	else
		printf("distance = %.2f cm\r\n", distance);
}



/**
  * @brief  主函数
  * @retval int 标准返回值（程序在死循环中运行，实际上不会返回）
  */
int main(void)
{
    Ultrasonic_Init();      // 初始化 PA0/PA1 和 TIM3（TIM4 留给电机 PWM）
    USART1_Config();        // 初始化 USART1（PA9/PA10，115200），printf 输出
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);  // 设置中断优先级分组为分组 2（2 位抢占优先级、2 位响应优先级）
	Key_Init();                          // 初始化按键
#if TRACK_ENABLE
	Irtracking_Init();                  // 红外循迹 PB12/PB13
#endif
	Irobstacle_Init();                   // 初始化左右红外避障传感器
	// LEDSEG_Init();                    // 数码管用 PA0~PA7，和超声波 PA0/PA1 冲突，故不再初始化
	robot_Init();                        // 初始化机器人运动控制（PWM 输出等）
	Robot_SetAbsSpeed(1.0f, 0.93f);   // 左右轮绝对转速标定：左1.0、右0.93（实测走直线），补偿两轮机械差速
	Usart3_Init(USART3_BAUD);            // USART3：蓝牙 HC-05/JDY-31（PB10/PB11），9600 8N1
	BT_Init();                           // 蓝牙命令解析（手机发 F/B/L/R/X/Y/S/Vnn 遥控）
	Voice_Init();                        // 语音模块（USART2，9600）：识别命令 + 播报
	Light_Init();                        // 车灯 PC13(右)/PB1(左)，上电默认灭
	Beep_Init();                         // 蜂鸣器 PB0，上电默认关（与车灯已分开）
	LightSensor_Init();                  // 光敏 AO：PA4 / ADC1_IN4
	Battery_Init();                      // 电池电压检测（PA5 分压）
	Telemetry_Init();                    // 蓝牙遥测：距离/速度/指令/避障/转弯角度
    printf("Start \r\n");


	for (;;)                             // 外层循环：启动 -> 运行 -> 停车 -> 再等待启动
	{
		makerobo_brake(0);               // 启动前确保电机是停的
		Telemetry_SetMotion('S', 0);
		Telemetry_SetMode('I');          // 上报：待机
		while (Key_GetNum() == 0)        // 等待用户按键，作为启动信号（阻塞等待）
		{
			Telemetry_Tick();            // 待机期间也持续上报
			Voice_Poll(0);               // 待机时只响应“询问电量/距离”等，不响应动作命令
			if (Light_AutoEnabled()) AutoLight_Update();  // 待机也按环境明暗自动开关灯（文档要求）
		}
		g_stop_request = 0;              // 清停车标志，开始运行
		Telemetry_SetMode('A');          // 上报：自动避障模式

		while (!g_stop_request)          // 一直运行，直到再次按下 PA15
		{
			Check_Stop_Key();            // 运行中检测 PA15：按一次 -> 请求停车
			if (g_stop_request) break;
			uint8_t manual;
			BT_Poll();                   // 处理蓝牙命令 / 手动模式超时
			Voice_Poll(1);               // 处理语音命令（动作/模式/灯/查询）
			manual = (uint8_t)(BT_ManualMode() || Voice_ManualMode());
			Telemetry_SetMode(manual ? 'M' : 'A');
			Telemetry_Tick();            // 蓝牙遥测：周期帧 + 避障触发事件
			if (!manual && Light_AutoEnabled()) AutoLight_Update();   // 自动灯光（暗亮/亮灭）
			ultrasonic();                // 每轮都测距：手动模式下也要刷新距离，语音/蓝牙查询才准
			if (!manual)                 // 手动（蓝牙/语音）时不跑自动避障
			{
				Robot_Avoidance();       // 红外避障（前进/后退/转向）
			}
		}

		makerobo_brake(0);               // 收到停车请求：立即刹车
		Voice_Reset();                   // 清除语音手动锁存
		Telemetry_SetMotion('S', 0);
		Telemetry_SetMode('S');          // 上报：已停车
		Telemetry_Tick();
		while (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == 0);  // 等按键松开，避免误当成下一次启动
		Delay_ms(20);
	}
}
