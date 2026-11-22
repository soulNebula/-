#ifndef __ROBOT_H
#define __ROBOT_H

void robot_Init(void);
void robot_speed(uint8_t left1_speed,uint8_t left2_speed,uint8_t right1_speed,uint8_t right2_speed);

/* 左右电机绝对转速校准系数（0.0~1.0，不可大于 1）。
 * 电机总转速 = 绝对转速 × g_speed_scale（避障运行时再乘 AVOID_SPEED）。
 * 左轮 1.0（偏慢，给满）、右轮 0.6（偏快，降速），使两轮实际转速一致、小车直行。 */
extern float g_abs_speed_left;
extern float g_abs_speed_right;
void Robot_SetAbsSpeed(float left, float right);   // 设置校准系数（内部钳制到 0~1）
// 基本运动
void makerobo_run(uint8_t speed,uint16_t time); // 机器人前进
void makerobo_brake(uint16_t time);             // 机器人停止
void makerobo_Left(int8_t speed,uint16_t time); // 左转函数
void makerobo_Spin_Left(int8_t speed,uint16_t time);  // 左旋转函数
void makerobo_Right(int8_t speed,uint16_t time);      //右转函数
void makerobo_Spin_Right(int8_t speed,uint16_t time); //右旋转函数
void makerobo_back(int8_t speed,uint16_t time);      //后退函数
#endif

