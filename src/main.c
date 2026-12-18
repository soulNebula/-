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
#include "detour.h"                      // T1仅循迹的前方障碍绕行监测/路径规划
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

// 超声波：现在专测正前方。<=25cm 停车/后退/执行原避障流程；26~30cm 提前降速。
#define DIST_STOP_CM     25.0f          // 正前方 <=25cm：停车、后退并按原流程避障
#define DIST_SLOW_CM     30.0f          // <=30cm：降速
#define DIST_SLOW_SCALE  50             // 降速时的速度百分比（%）
#define ULTRASONIC_RUN_PERIOD_MS   50U   // 寻迹监测每50ms请求一次；HC-SR04驱动保证相邻触发>=65ms
#define ULTRASONIC_IDLE_PERIOD_MS  200U  // 待机时也周期刷新距离，避免遥测/App 一直显示 -1
#define ULTRASONIC_CACHE_HOLD_MS   600U  // 偶发丢回波最多沿用上次有效距离600ms，持续无回波仍如实上报-1

// GPIO_Pin_15开始按键
static volatile uint8_t g_stop_request = 0;  // 停车0
static uint8_t g_speed_scale = 100;          // 速度百分比
static DetourMonitor_t g_detour_monitor;     // T1：超声逼近监测（不阻塞）

// 左右红外现在安装在前方偏左/偏右45°：只做小角度避让，不再执行旧的倒车大转向。
// 两轮都保持前进；外侧 48%、内侧 20%（底层最低占空比保护会抬到约40%）。
// 例如左侧发现障碍 -> 向右避让：左轮48%、右轮约40%，整体比正常循迹50%/46%慢。
#define SIDE_AVOID_OUTER_DUTY   48U
#define SIDE_AVOID_INNER_DUTY   20U

/* 自动速度滑块已移除：恢复修改前的固定循迹速度，base 即原 AVOID_SPEED*g_speed_scale*TRACK_SPEED_SCALE 计算值。 */
static uint8_t Auto_ScaleSpeed(uint8_t base)
{
	return base;
}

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
	else if (d <= DIST_STOP_CM)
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

/* ======================= T1仅循迹：超声监测+五段式绕行 =======================
 * 仅循迹(T1)不再执行 <=25cm 的旧式急退；改为：
 *   <50cm记录计时并蜂鸣 -> 距离连续下降 -> <=30cm减速并实测car_dist ->
 *   向最近一次循迹偏侧方向(右偏即右绕，左偏即左绕，无记忆默认右)：
 *     转45° → 直行0.5D → 反打回正 → 直行1.0D → 再转45° → 直行0.5D → 回正。
 * 三段前进路程合计2D；D取自绕行前重新测得的car_dist。
 * 转向/直行时间由detour.h的标定参数换算（无编码器/陀螺仪，开环时间控制）。
 * T0仅避障、T2循迹+避障仍保留原正前方<=25cm停车后退流程。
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
		robot_speed(0, DETOUR_TURN_DUTY, DETOUR_TURN_DUTY, 0);
		Telemetry_SetMotion('X', DETOUR_TURN_DUTY);
	}
	else
	{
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

	Beep_On();
	/* <=30cm：先降速直行，延时10ms后在旋转前重新测一次car_dist。 */
	robot_speed(DETOUR_DRIVE_DUTY, 0, DETOUR_DRIVE_DUTY, 0);
	Telemetry_SetMotion('F', DETOUR_DRIVE_DUTY);
	if (!Detour_WaitMs(10U)) goto detour_stop;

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

	ok = Detour_Pivot45(plan.turn_dir[0], plan.turn_ms);
	if (ok) ok = Detour_Drive(plan.half_ms);
	if (ok) ok = Detour_Pivot45(plan.turn_dir[1], plan.turn_ms);
	if (ok) ok = Detour_Drive(plan.full_ms);
	if (ok) ok = Detour_Pivot45(plan.turn_dir[2], plan.turn_ms);
	if (ok) ok = Detour_Drive(plan.half_ms);
	if (ok) (void)Detour_Pivot45(plan.turn_dir[3], plan.turn_ms);

detour_stop:
	robot_speed(0, 0, 0, 0);
	Telemetry_SetMotion('S', 0);
	Beep_Off();
#if TRACK_ENABLE
	Track_StateReset();
#endif
	Update_Speed_Scale(-1.0f);
}

/* 红外侧向避障滤波：连续采样，多数命中才认。
 * 现在 PA11/PA12 的两个探头朝向车头左前45°/右前45°，不是正前方。
 * 输出 pL / pR：1 = 无障碍，0 = 有障碍；返回值 1 = 至少一侧有障碍。 */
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

/* 正前方超声波触发后的原红外避障动作：
 * 蜂鸣提示 -> 刹车 -> 后退 BACK_TIME -> 若侧面红外仍压着障碍，再右旋直到脱离。 */
static void Robot_FrontAvoidance(void)
{
	uint16_t guard;                      	// 原地旋转步数计数器

	Check_Stop_Key();
	if (g_stop_request)
	{
		makerobo_brake(0);
		Telemetry_SetMotion('S', 0);	// 停止
		return;
	}

	/* ---- 以下沿用之前红外触发障碍物时的停车/蜂鸣/后退/旋转流程 ---- */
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
	Beep_Off();

	/* 急停流程结束：清掉循迹中断前的旧方向和计时，下一步重新采样。 */
#if TRACK_ENABLE
	Track_StateReset();
#endif
	Update_Speed_Scale(-1.0f);
}

/* 左右45°红外的小角度减速避让。返回1表示本拍已接管电机，返回0表示两侧均无障碍。 */
static uint8_t Robot_SideAvoid_Step(void)
{
	uint8_t L, R;

	(void)Obstacle_Scan(&L, &R);           // L/R: 0=该侧发现障碍，1=该侧无遮挡

	if (L == 0 && R == 0)
	{
		/* 两侧同时有障碍，方向冲突：停止，不朝任意一侧硬转。 */
		robot_speed(0, 0, 0, 0);
		Telemetry_SetMotion('S', 0);
		return 1;
	}
	if (L == 0)
	{
		/* 左侧红外发现障碍 -> 向右避让，两轮都前进、整体低于原循迹速度 */
		robot_speed(SIDE_AVOID_OUTER_DUTY, 0, SIDE_AVOID_INNER_DUTY, 0);
		Telemetry_SetMotion('R', SIDE_AVOID_OUTER_DUTY);
		return 1;
	}
	if (R == 0)
	{
		/* 右侧红外发现障碍 -> 向左避让 */
		robot_speed(SIDE_AVOID_INNER_DUTY, 0, SIDE_AVOID_OUTER_DUTY, 0);
		Telemetry_SetMotion('L', SIDE_AVOID_OUTER_DUTY);
		return 1;
	}
	return 0;
}

// 自动模式（T0/T2）的避障入口：先看左右红外，再前进或循迹。
// 正前方超声波的 <=25cm 停车/后退由主循环测距后优先调用 Robot_FrontAvoidance()。
void Robot_Avoidance(void)
{
	Check_Stop_Key();
	if (g_stop_request)
	{
		makerobo_brake(0);
		Telemetry_SetMotion('S', 0);
		return;
	}

	if (BT_GetAutoSpeed() == 0U)
	{
		makerobo_brake(0);
		Telemetry_SetMotion('S', 0);
		return;
	}
	if (Robot_SideAvoid_Step()) return;

	/* 两侧均无障碍，才允许正常前进/循迹。 */
	if (g_speed_scale == 0)
	{
		makerobo_brake(0);
		Telemetry_SetMotion('S', 0);
		return;
	}
	{
#if TRACK_ENABLE
		uint8_t t_spd = (uint8_t)((AVOID_SPEED * g_speed_scale * TRACK_SPEED_SCALE) / 10000);
		if (t_spd < 20) t_spd = 20;
		{
			uint8_t duty = Auto_ScaleSpeed(t_spd);
			if (duty == 0U) { makerobo_brake(0); Telemetry_SetMotion('S', 0); return; }
			Robot_LineTrack(duty);   /* T1/T2 共用：自动速度滑块控制循迹速度 */
		}
#else
		{
			uint8_t duty = Auto_ScaleSpeed((uint8_t)((AVOID_SPEED * g_speed_scale) / 100));
			if (duty == 0U) { makerobo_brake(0); Telemetry_SetMotion('S', 0); return; }
			makerobo_run(duty, 0);
			Telemetry_SetMotion('F', duty);
		}
#endif
	}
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
static uint32_t s_last_valid_range_ms;   // 最近一次有效回波的时间（用于有界缓存，防止故障时显示旧值）

static void ultrasonic_report_stale_if_needed(void)
{
	if ((uint32_t)(Usart3_Millis() - s_last_valid_range_ms) >= ULTRASONIC_CACHE_HOLD_MS)
	{
		Telemetry_SetDistance(-1.0f);
		Voice_SetDistance(-1.0f);
	}
}

void ultrasonic(void)
{
	// distance超声波距离
	float distance = UltrasonicGetLength();
	Telemetry_SetDistance(distance);     // 输出超声波距离
	Voice_SetDistance(distance);         // 语音查询距离时用这个值
	if (distance >= 0.0f) s_last_valid_range_ms = Usart3_Millis();
	Update_Speed_Scale(distance);
	if (distance < 0.0f)
		printf("ultrasonic: timeout\r\n");
	else
		printf("distance = %.2f cm\r\n", distance);
}

/* 寻迹中的实时测距：只触发一次，不用重试阻塞控制节拍。
   原始结果（含 -1 超时）返回给避障监测器；只有有效回波才覆盖遥测/语音缓存，
   避免单次丢回波让 App 显示“无回波”，也避免偶发超时让车反而突然提速。 */
static float ultrasonic_tracking_once(void)
{
	float distance = Ultrasonic_TryGetLength();
	if (distance >= 0.0f)
	{
		Telemetry_SetDistance(distance);
		Voice_SetDistance(distance);
		Update_Speed_Scale(distance);
		s_last_valid_range_ms = Usart3_Millis();
	}
	else
	{
		ultrasonic_report_stale_if_needed();
	}
	return distance;
}

/* 手动/待机的非阻塞测距：每次最多发一次 TRIG，丢失回波就保留上一份有效距离。
 * 旧的 UltrasonicGetLength() 在无回波时会连续重试 5 次（可能阻塞数百毫秒），
 * 手动模式下会导致摇杆方向、松手 S 命令排队，表现为“按下慢半拍、松手还在滑行”。 */
static void ultrasonic_cached_once(void)
{
	float distance = Ultrasonic_TryGetLength();
	if (distance >= 0.0f)
	{
		Telemetry_SetDistance(distance);
		Voice_SetDistance(distance);
		s_last_valid_range_ms = Usart3_Millis();
	}
	else
	{
		ultrasonic_report_stale_if_needed();
	}
}

/* 待机静默刷新：只更新遥测/语音缓存，不打印、不改速度分级 */
static void Ultrasonic_RefreshSilent(void)
{
	ultrasonic_cached_once();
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
	Robot_SetAbsSpeed(1.0f, 0.92f);   // 左轮1.0、右轮0.92：右轮偏快导致向左跑偏，小幅下调右轮占空比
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
			BT_TrackDebugTick();         // K1 调试：待机也每 50 ms 输出 L/R 原始探头电平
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
		if (BT_ManualMode()) ultrasonic_cached_once(); // G1 手动待命：单次、不重试，避免启动即卡数百毫秒
		else                 ultrasonic();             // G 自动运行：完整测距，用于速度分级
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
			if (BT_TakeStopRequest()) g_stop_request = 1;   // H：等效再次按 PA15，退出运行循环回待机
			if (g_stop_request) break;
			BT_TrackDebugTick();         // K1 调试：运行/手动/自动均每 50 ms 输出 L/R 原始探头电平
			Voice_Poll(1);               // 处理语音命令（动作/模式/灯/查询）
			if (Voice_ManualMode()) BT_ReleaseManual();   /* 语音优先：让出蓝牙接管，避免蓝牙失联刹停误打断语音行驶 */
			manual = (uint8_t)(BT_ManualMode() || Voice_ManualMode());
			Telemetry_SetMode(manual ? 'M' : 'A');
			Telemetry_Tick();            // 蓝牙遥测：周期帧 + 避障触发事件
			if (!manual && Light_AutoEnabled()) AutoLight_Update();   // 自动灯光（暗亮/亮灭）
			uint8_t front_avoid_done = 0;
			/* 自动模式每50ms请求一次正前方单次测距：
			 * T1仅循迹 -> <50cm计时/逼近监测，<=30cm减速后走45°五段式绕行；
			 * T0/T2避障 -> <=25cm立即走原停车/后退流程。
			 * HC-SR04两次TRIG至少间隔约60ms，驱动内部仍会等待到65ms，所以实际采样周期
			 * 可能略大于50ms；这比每50ms强行重触发导致丢回波更可靠。 */
			if ((uint32_t)(Usart3_Millis() - run_range_ms) >= ULTRASONIC_RUN_PERIOD_MS)
			{
				run_range_ms = Usart3_Millis();
				if (!manual)
				{
					float range_cm = ultrasonic_tracking_once();
					if (BT_GetAutoSpeed() == 0U)
					{
						Beep_Off();
						DetourMonitor_Reset(&g_detour_monitor);
					}
					else if (BT_GetAutoScope() == 1)
					{
						/* ---- T1仅循迹：前方障碍走绕行，不快速后退 ---- */
						DetourObservation_t ob = DetourMonitor_Update(
							&g_detour_monitor, range_cm, Usart3_Millis());
						if (ob.obstacle) Beep_On();
						else             Beep_Off();

						if (ob.trigger)
						{
							int8_t side = LineTracker_GetLastDir();
							if (side == 0) side = (int8_t)DETOUR_DEFAULT_DIR;
							printf("detour trigger: range=%.2f cm trend=%u side=%s\r\n",
							       (double)range_cm, (unsigned)g_detour_monitor.closing_samples,
							       (side < 0) ? "LEFT" : "RIGHT");
							Robot_UltrasonicDetour(side, range_cm);
							DetourMonitor_LockUntilClear(&g_detour_monitor);
							run_range_ms = Usart3_Millis();
							front_avoid_done = 1;
						}
					}
					else
					{
						/* ---- T0仅避障 / T2循迹+避障：保留<=25cm急停后退 ---- */
						Beep_Off();
						DetourMonitor_Reset(&g_detour_monitor);
						if (range_cm > 0.0f && range_cm <= DIST_STOP_CM)
						{
							printf("front obstacle: %.2f cm -> stop and reverse\r\n", (double)range_cm);
							Robot_FrontAvoidance();
							run_range_ms = Usart3_Millis();
							front_avoid_done = 1;
						}
					}
				}
				else
				{
					/* 手动行驶中完全不做阻塞测距，主循环只处理命令/遥测，保证按下与松手的实时性；
					 * 仅手动待命/已停止时做单次缓存测距刷新距离显示。 */
					Beep_Off();
					DetourMonitor_Reset(&g_detour_monitor);
					if (Telemetry_GetCmd() == 'S' || Telemetry_GetCmd() == '-')
						ultrasonic_cached_once();
				}
			}
			if (!manual && !front_avoid_done) // 手动时不跑自动；刚执行前方急停这一轮不重复驱动
			{
#if TRACK_ENABLE
				if (BT_GetAutoScope() == 1)
				{
					uint8_t t1_spd = (uint8_t)((AVOID_SPEED * g_speed_scale * TRACK_SPEED_SCALE) / 10000);
					uint8_t t1_duty;
					if (t1_spd < 20) t1_spd = 20;
					t1_duty = Auto_ScaleSpeed(t1_spd);
					if (g_speed_scale == 0 || t1_duty == 0U)    // 近距急停或自动速度0%均停车
					{
						makerobo_brake(0);
						Telemetry_SetMotion('S', 0);
					}
					else if (!Robot_SideAvoid_Step())  // 左右45°红外小角度减速避让
					{
						Robot_LineTrack(t1_duty);   // 两侧无遮挡时循迹（叠加自动速度系数）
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
