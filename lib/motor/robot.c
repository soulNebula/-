#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "Delay.h"
// 机器人初始化
void robot_Init(void)
{
	PWM_Init(); 
}

//四路PWM控制速度调节
/* Soft start: when starting from rest, ramp PWM 0 -> target in 8 steps (~64ms).
 * Lowers inrush current (safer on 6xAA). Brake (all zero) stays immediate. */
/* 左右电机绝对转速校准系数（0~1，不可大于 1）。
 * 电机总转速 = 绝对转速 × g_speed_scale（避障运行时再乘 AVOID_SPEED）。
 * 左轮偏慢给满 1.0，右轮偏快降到 0.6，两轮实际转速趋于一致，小车走直线。 */
float g_abs_speed_left  = 1.0f;
float g_abs_speed_right = 1.0f;

/* 最低占空比保护：系数缩放后，只要该通道需输出(非 0)就不低于此值，
 * 避免低电压下右轮(系数 0.6)带不动电机。值 0 保持停转不影响。 */
#define MOTOR_MIN_DUTY  40

/* 设置校准系数，并钳制到 0~1（绝对转速不得大于 1） */
void Robot_SetAbsSpeed(float left, float right)
{
      if (left  < 0.0f) left  = 0.0f; else if (left  > 1.0f) left  = 1.0f;
      if (right < 0.0f) right = 0.0f; else if (right > 1.0f) right = 1.0f;
      g_abs_speed_left  = left;
      g_abs_speed_right = right;
}

static uint8_t s_running = 0;

static void robot_apply(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
      TIM_SetCompare1(TIM4, a);
      TIM_SetCompare2(TIM4, b);
      TIM_SetCompare3(TIM4, c);
      TIM_SetCompare4(TIM4, d);
}

void robot_speed(uint8_t left1_speed,uint8_t left2_speed,uint8_t right1_speed,uint8_t right2_speed)
{
      uint8_t tgt_max;
      uint8_t any;
      uint8_t i;

      /* 按左右轮绝对转速校准：实际占空比 = 系数 × 传入占空比。
       * 传入占空比在 main 中已含 g_speed_scale（避障运行时再乘 AVOID_SPEED），
       * 这里再乘左右系数补偿机械差速——直行/后退/转向/遥控一律生效。 */
      left1_speed  = (uint8_t)(left1_speed  * g_abs_speed_left);
      left2_speed  = (uint8_t)(left2_speed  * g_abs_speed_left);
      right1_speed = (uint8_t)(right1_speed * g_abs_speed_right);
      right2_speed = (uint8_t)(right2_speed * g_abs_speed_right);

      /* 最低占空比保护：有输出的通道缩放后也保证可启动的占空比 */
      if (left1_speed  && left1_speed  < MOTOR_MIN_DUTY) left1_speed  = MOTOR_MIN_DUTY;
      if (left2_speed  && left2_speed  < MOTOR_MIN_DUTY) left2_speed  = MOTOR_MIN_DUTY;
      if (right1_speed && right1_speed < MOTOR_MIN_DUTY) right1_speed = MOTOR_MIN_DUTY;
      if (right2_speed && right2_speed < MOTOR_MIN_DUTY) right2_speed = MOTOR_MIN_DUTY;

      tgt_max = left1_speed;
      any = (uint8_t)(left1_speed | left2_speed | right1_speed | right2_speed);

      if (left2_speed  > tgt_max) tgt_max = left2_speed;
      if (right1_speed > tgt_max) tgt_max = right1_speed;
      if (right2_speed > tgt_max) tgt_max = right2_speed;

      if (any && !s_running && tgt_max >= 20)
      {
            for (i = 1; i <= 8; i++)
            {
                  robot_apply((uint8_t)(left1_speed  * i / 8),
                              (uint8_t)(left2_speed  * i / 8),
                              (uint8_t)(right1_speed * i / 8),
                              (uint8_t)(right2_speed * i / 8));
                  Delay_ms(8);
            }
      }

      robot_apply(left1_speed, left2_speed, right1_speed, right2_speed);
      s_running = any ? 1 : 0;
}

// 基本的运动函数
// 机器人前进
void makerobo_run(int8_t speed,uint16_t time)  //前进函数
{
      if(speed > 100)
			{
				speed = 100;
			}
			if(speed < 0)
			{
				speed = 0;
			}
	    robot_speed(speed,0,speed,0);
			Delay_ms(time);                 // 时间为毫秒
			//robot_speed(0,0,0,0);           // 机器人停止
 
}

void makerobo_brake(uint16_t time) //刹车函数
{
		robot_speed(0,0,0,0);     // 电机停止 
		Delay_ms(time);          // 时间为毫秒   
}

void makerobo_Left(int8_t speed,uint16_t time) //左转函数
{
	    if(speed > 100)
			{
				speed = 100;
			}
			if(speed < 0)
			{
				speed = 0;
			}
		robot_speed(0,0,speed,0);
		Delay_ms(time);                 //时间为毫秒  
	  //robot_speed(0,0,0,0);           // 机器人停止

}

void makerobo_Spin_Left(int8_t speed,uint16_t time) //左旋转函数
{
		  if(speed > 100)
			{
				speed = 100;
			}
			if(speed < 0)
			{
				speed = 0;
			}  
		robot_speed(0,speed,speed,0);
		Delay_ms(time);                    //时间为毫秒 
    //robot_speed(0,0,0,0);           // 机器人停止			
}

void makerobo_Right(int8_t speed,uint16_t time) //右转函数
{
	    if(speed > 100)
			{
				speed = 100;
			}
			if(speed < 0)
			{
				speed = 0;
			}
		robot_speed(speed,0,0,0);
		Delay_ms(time);                 //时间为毫秒  
	  //robot_speed(0,0,0,0);           // 机器人停止

}

void makerobo_Spin_Right(int8_t speed,uint16_t time) //右旋转函数
{
		  if(speed > 100)
			{
				speed = 100;
			}
			if(speed < 0)
			{
				speed = 0;
			}  
		robot_speed(speed,0,0,speed);
		Delay_ms(time);                    //时间为毫秒 
    //robot_speed(0,0,0,0);           // 机器人停止			
}

void makerobo_back(int8_t speed,uint16_t time)  //后退函数
{
      if(speed > 100)
			{
				speed = 100;
			}
			if(speed < 0)
			{
				speed = 0;
			}
	    robot_speed(0,speed,0,speed);
			Delay_ms(time);                 // 时间为毫秒
			//robot_speed(0,0,0,0);           // 机器人停止
 
}
