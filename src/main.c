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
#include "linetracker.h"                 // 两路循迹状态机（居中识别/差速/急弯/丢线）
#include "detour.h"                      // 超声波逼近监测与45°绕行规划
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
#define TRACK_ENABLE     1              // 1 = 启用循迹（新模块已装好）；0 = 暂停循迹
/* 循迹速度/差速/急弯/丢线参数统一在 lib/sensor/linetracker.h 中定义 */

// 避障确认：连续采样多次、至少命中 N 次才算真障碍，滤掉探头瞬时误判
#define OBST_SAMPLES     3              // 采样次数
#define OBST_HITS        2              // 至少命中几次
#define OBST_SAMPLE_MS   4              // 每次采样间隔
#define BEEP_ON_OBSTACLE 1              // 1 = 遇障蜂鸣器短鸣（替代语音播报，不依赖平台配置）

// 超声波
#define DIST_STOP_CM     15.0f          // 小于 15cm：急停
#define DIST_SLOW_CM     30.0f          // 15~30cm：降速
#define DIST_SLOW_SCALE  50             // 降速时的速度百分比（%）
#define ULTRASONIC_RUN_PERIOD_MS   50U   // 寻迹监测每50ms请求一次；HC-SR04驱动保证相邻触发>=65ms
#define ULTRASONIC_IDLE_PERIOD_MS  200U  // 待机时也周期刷新距离，避免遥测/App 一直显示 -1

// GPIO_Pin_15开始按键
static volatile uint8_t g_stop_request = 0;  // 停车0
static uint8_t g_speed_scale = 100;          // 速度百分比
static DetourMonitor_t g_detour_monitor;     // 循迹中超声波逼近监测（不阻塞）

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
	else if (d <= DIST_SLOW_CM)
		g_speed_scale = DIST_SLOW_SCALE;
	else
		g_speed_scale = 100;

	CarState_SetSpeedScale(g_speed_scale);   // 同步给状态快照
}

// 循迹函数: PB13 = 左探头，PB12 = 右探头；高电平 = 压到黑线
// 数字探头状态机在 linetracker.c：
//   单侧压线 -> 向该侧差速修正，持续压线则升级原地转向；
//   本车加宽黑线：11 居中直行，10/01 单侧修正并记方向，00 持续 300ms 后按最近方向找回。
#if TRACK_ENABLE
/* 每次启动运行时调用：清空上一轮方向、丢线计时、采样节拍与电机输出 */
static void Track_StateReset(void)
{
	LineTracker_Reset(Left_Irtracking_Get(), Right_Irtracking_Get());
}

static void Robot_LineTrack(uint8_t spd)
{
	LineOutput_t out = LineTracker_Update(Left_Irtracking_Get(), Right_Irtracking_Get(),
	                                      Usart3_Millis(), spd);
	char motion;

	robot_speed(out.left_fwd, out.left_rev, out.right_fwd, out.right_rev);

	switch (out.cmd)
	{
	case LINE_CMD_FORWARD:     motion = 'F'; break;
	case LINE_CMD_STEER_LEFT:
	case LINE_CMD_PIVOT_LEFT:  motion = 'L'; break;
	case LINE_CMD_STEER_RIGHT:
	case LINE_CMD_PIVOT_RIGHT: motion = 'R'; break;
	default:                   motion = 'S'; break;
	}
	Telemetry_SetMotion(motion, (motion == 'S') ? 0 : spd);
}
#endif

/* ======================= 循迹中超声波绕行 =======================
 *
 * 主循环把每次测距结果交给 DetourMonitor_Update()（lib/nav/detour.c）：
 *   - 有效距离 <50cm：开始计时并点亮蜂鸣器；
 *   - 每次比上次更近（超过0.3cm噪声容限）累计逼近趋势；
 *   - 到 <=30cm：先按降低后的占空比行驶，延时10ms后重新测一次 car_dist；
 *   - 以 car_dist 计算开环运动时间，执行五段“斜进-直行-斜回”绕行。
 *
 * 路径（side=+1 向右，-1 向左；每段转角45°）：
 *   转 side → 直行 0.5D → 转 -side → 直行 1.0D
 *            → 转 -side → 直行 0.5D → 转 side → 回正
 * 对右绕：右、左、左、右；左绕镜像是左、右、右、左。
 * 三段路程合计 2D，向前净位移约 1.707D，最后回到原车道方向。
 *
 * 本车没有编码器/陀螺仪：距离与45°都只能按标定速度换算成开环时间。
 */
#define DETOUR_DEFAULT_DIR  1

static uint8_t Detour_WaitMs(uint32_t ms)
{
	while (ms > 0U)
	{
		uint32_t slice = (ms > 10U) ? 10U : ms;
		Delay_ms(slice);
		ms -= slice;
		Check_Stop_Key();
		if (g_stop_request) return 0U;
	}
	return 1U;
}

static uint8_t Detour_Drive(uint32_t ms)
{
	robot_speed(DETOUR_DRIVE_DUTY, 0, DETOUR_DRIVE_DUTY, 0);
	Telemetry_SetMotion('F', DETOUR_DRIVE_DUTY);
	return Detour_WaitMs(ms);
}

static uint8_t Detour_Pivot45(int8_t side, uint32_t ms)
{
	if (side < 0)
	{
		/* 左轮反转、右轮正转：原地左转 */
		robot_speed(0, DETOUR_TURN_DUTY, DETOUR_TURN_DUTY, 0);
		Telemetry_SetMotion('X', DETOUR_TURN_DUTY);
	}
	else
	{
		/* 左轮正转、右轮反转：原地右转 */
		robot_speed(DETOUR_TURN_DUTY, 0, 0, DETOUR_TURN_DUTY);
		Telemetry_SetMotion('Y', DETOUR_TURN_DUTY);
	}
	return Detour_WaitMs(ms);
}

static void Robot_UltrasonicDetour(int8_t side, float fallback_dist)
{
	DetourPlan_t plan;
	float car_dist;
	uint8_t ok;

	/* 已进入 <=30cm：先降速直行，作为转向前最后10ms的缓冲。 */
	Beep_On();
	robot_speed(DETOUR_DRIVE_DUTY, 0, DETOUR_DRIVE_DUTY, 0);
	Telemetry_SetMotion('F', DETOUR_DRIVE_DUTY);
	if (!Detour_WaitMs(10U)) goto detour_stop;

	/* 旋转前重新实测一次；回波失败才退回触发本次绕行的有效距离。 */
	car_dist = Ultrasonic_TryGetLength();
	if (car_dist > 0.0f)
	{
		Telemetry_SetDistance(car_dist);
		Voice_SetDistance(car_dist);
		Update_Speed_Scale(car_dist);
	}
	else
	{
		car_dist = fallback_dist;
	}

	if (!Detour_MakePlan(car_dist, side, &plan))
	{
		printf("detour: invalid car_dist=%.2f\r\n", (double)car_dist);
		goto detour_stop;
	}

	printf("detour: side=%s car_dist=%.2f path=%.2f turn45=%lums half=%lums full=%lums\r\n",
	       (side < 0) ? "LEFT" : "RIGHT", (double)car_dist, (double)plan.path_cm,
	       (unsigned long)plan.turn_ms, (unsigned long)plan.half_ms,
	       (unsigned long)plan.full_ms);

	/* 右绕：R,L,L,R；左绕：L,R,R,L。side 为第一次方向，后三次依次 -side,-side,side。 */
	ok = Detour_Pivot45(plan.turn_dir[0], plan.turn_ms);      /* 1. 向避让侧转45° */
	if (ok) ok = Detour_Drive(plan.half_ms);                  /* 2. 斜进 0.5D */
	if (ok) ok = Detour_Pivot45(plan.turn_dir[1], plan.turn_ms); /* 3. 反打45°，回正车身 */
	if (ok) ok = Detour_Drive(plan.full_ms);                  /* 4. 骑在偏移线上直行 1.0D */
	if (ok) ok = Detour_Pivot45(plan.turn_dir[2], plan.turn_ms); /* 5. 再向回线侧转45° */
	if (ok) ok = Detour_Drive(plan.half_ms);                  /* 6. 斜回 0.5D */
	if (ok) (void)Detour_Pivot45(plan.turn_dir[3], plan.turn_ms); /* 7. 反向回正45°，完成绕行 */

detour_stop:
	robot_speed(0, 0, 0, 0);
	Telemetry_SetMotion('S', 0);
	Beep_Off();
	LineTracker_Reset(Left_Irtracking_Get(), Right_Irtracking_Get());
	Update_Speed_Scale(-1.0f);       /* 绕行完清掉减速比例，循迹从正常速度重新开始 */
}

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

// 循迹函数被调用（自动范围由蓝牙 T0/T1/T2 决定：T0 仅避障不走这里）
#if TRACK_ENABLE
		if (BT_GetAutoScope() == 0)
		{
			makerobo_run(spd, 0);
			Telemetry_SetMotion('F', spd);
		}
		else
		{
			/* 循迹单独降速（相对避障全速），但仍受超声波距离分级约束 */
			uint8_t t_spd = (uint8_t)((AVOID_SPEED * g_speed_scale * TRACK_SPEED_SCALE) / 10000);
			if (t_spd < 20) t_spd = 20;
			Robot_LineTrack(t_spd);
		}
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

/* 寻迹中的实时测距：只触发一次，不用重试阻塞控制节拍。
   无效回波保留上一次距离分级，避免偶发超时让车反而突然提速。 */
static float ultrasonic_tracking_once(void)
{
	float distance = Ultrasonic_TryGetLength();
	Telemetry_SetDistance(distance);
	Voice_SetDistance(distance);
	if (distance >= 0.0f) Update_Speed_Scale(distance);
	return distance;
}

/* 待机静默刷新：只更新遥测/语音缓存，不打印、不改速度分级 */
static void Ultrasonic_RefreshSilent(void)
{
	float distance = UltrasonicGetLength();
	Telemetry_SetDistance(distance);
	Voice_SetDistance(distance);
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
		uint32_t idle_range_ms;
		uint32_t run_range_ms;

		makerobo_brake(0);               // 启动前确保电机是停的
		Beep_Off();
		DetourMonitor_Reset(&g_detour_monitor);
		Telemetry_SetMotion('S', 0);
		Telemetry_SetMode('I');          // 上报：待机
		idle_range_ms = Usart3_Millis() - ULTRASONIC_IDLE_PERIOD_MS;  // 进入待机立刻测一次
		while (Key_GetNum() == 0 && !BT_TakeStartRequest()) // 等待 PA15 或 APP 的 G/G0（自动）/ G1（手动待命）启动请求
		{
			Telemetry_Tick();            // 待机期间也持续上报
			BT_PollIdle();               // 待机允许 G/G1 启动、P 心跳 / D 测距 / T 范围 / V 调速 / A，动作命令回 ERR
			Voice_Poll(0);               // 待机时只响应“询问电量/距离”等，不响应动作命令
			if (Light_AutoEnabled()) AutoLight_Update();  // 待机也按环境明暗自动开关灯（文档要求）
			if ((uint32_t)(Usart3_Millis() - idle_range_ms) >= ULTRASONIC_IDLE_PERIOD_MS)
			{
				idle_range_ms = Usart3_Millis();
				Ultrasonic_RefreshSilent();  // 待机也持续刷新 dist，App/蓝牙遥测有真实距离
			}
		}
		BT_OnRunStart();                 // 消费软件启动请求：G1 直接置手动待命，G 保持自动运行
		g_stop_request = 0;              // 清停车标志，开始运行
		g_speed_scale  = 100;            // 关键：清掉上一轮停车时可能残留的 0（否则本论一启动就急停、不循迹）
		ultrasonic();                    // 立刻测一次距，让速度分级基于当前真实距离
		run_range_ms = Usart3_Millis();
#if TRACK_ENABLE
		Track_StateReset();              // 清循迹状态：否则第二轮启动会残留上一轮丢线/时间戳
#endif
		Telemetry_SetMode(BT_ManualMode() ? 'M' : 'A'); // G→自动运行；G1→手动待命，等推杆前不会自动行驶

		while (!g_stop_request)          // 一直运行，直到再次按下 PA15
		{
			Check_Stop_Key();            // 运行中检测 PA15：按一次 -> 请求停车
			if (g_stop_request) break;
			uint8_t manual;
			BT_Poll();                   // 处理蓝牙命令 / 手动模式超时
			Voice_Poll(1);               // 处理语音命令（动作/模式/灯/查询）
			if (Voice_ManualMode()) BT_ReleaseManual();   /* 语音优先：让出蓝牙接管，避免蓝牙失联刹停误打断语音行驶 */
			manual = (uint8_t)(BT_ManualMode() || Voice_ManualMode());
			Telemetry_SetMode(manual ? 'M' : 'A');
			Telemetry_Tick();            // 蓝牙遥测：周期帧 + 避障触发事件
			if (!manual && Light_AutoEnabled()) AutoLight_Update();   // 自动灯光（暗亮/亮灭）
			uint8_t detour_done = 0;
			/* 寻迹中每50ms请求一次单次测距并把结果喂给监测器；其余模式沿用带重试的测距。
			 * HC-SR04两次TRIG至少间隔约60ms，驱动内部仍会等待到65ms，所以实际采样周期
			 * 可能略大于50ms；这比每50ms强行重触发导致丢回波更可靠。 */
			if ((uint32_t)(Usart3_Millis() - run_range_ms) >= ULTRASONIC_RUN_PERIOD_MS)
			{
				uint8_t tracking_now = (uint8_t)(!manual && BT_GetAutoScope() != 0);
				run_range_ms = Usart3_Millis();
				if (tracking_now)
				{
					float range_cm = ultrasonic_tracking_once();
					DetourObservation_t ob = DetourMonitor_Update(
						&g_detour_monitor, range_cm, Usart3_Millis());

					if (ob.obstacle) Beep_On();
					else             Beep_Off();

					if (ob.trigger)
					{
						/* 路线方向：最近一次单侧压线方向；11居中不覆盖它。无历史默认右绕。 */
						int8_t side = LineTracker_GetLastDir();
						if (side == 0) side = (int8_t)DETOUR_DEFAULT_DIR;

						printf("avoid: range=%.2f trend=%u start_ms=%lu side=%s\r\n",
						       (double)range_cm, (unsigned)g_detour_monitor.closing_samples,
						       (unsigned long)g_detour_monitor.started_ms,
						       (side < 0) ? "LEFT" : "RIGHT");
						Robot_UltrasonicDetour(side, range_cm);
						DetourMonitor_LockUntilClear(&g_detour_monitor);
						run_range_ms = Usart3_Millis();
						detour_done = 1;
					}
				}
				else
				{
					Beep_Off();
					DetourMonitor_Reset(&g_detour_monitor);
					ultrasonic();     // T0/手动：照旧刷新距离、速度分级、语音/蓝牙查询值
				}
			}
			if (!manual && !detour_done) // 手动时不跑自动；刚完成绕行这一轮不重复驱动
			{
#if TRACK_ENABLE
				if (BT_GetAutoScope() == 1)
				{
					if (g_speed_scale == 0)    // T1 不避障，但超声波近距急停仍必须生效
					{
						makerobo_brake(0);
						Telemetry_SetMotion('S', 0);
					}
					else
					{
						uint8_t t1_spd = (uint8_t)((AVOID_SPEED * g_speed_scale * TRACK_SPEED_SCALE) / 10000);
						if (t1_spd < 20) t1_spd = 20;
						Robot_LineTrack(t1_spd);   // T1 仅循迹：不避障，只跟线（同样降速）
					}
				}
				else
#endif
				{
					Robot_Avoidance();              // T0 仅避障 / T2 循迹+避障
				}
			}
		}

		makerobo_brake(0);               // 收到停车请求：立即刹车
		Beep_Off();
		DetourMonitor_Reset(&g_detour_monitor);
		Voice_Reset();                   // 清除语音手动锁存
		Telemetry_SetMotion('S', 0);
		Telemetry_SetMode('S');          // 上报：已停车
		Telemetry_Tick();
		while (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == 0);  // 等按键松开，避免误当成下一次启动
		Delay_ms(20);
	}
}
