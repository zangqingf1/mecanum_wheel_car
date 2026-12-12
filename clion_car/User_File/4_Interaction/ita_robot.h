/**
 * @file ita_robot.h
 * @brief 人机交互控制逻辑, 麦轮小车精简版
 *
 * @note 只保留底盘
 *
 */

#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

/* Includes ------------------------------------------------------------------*/

#include "3_Chariot/1_Module/Chassis/crt_chassis.h"
#include "2_Device/DR16/dvc_dr16.h"
#include "1_Middleware/2_Algorithm/Slope/alg_slope.h"
#include "1_Middleware/1_Driver/Math/drv_math.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Specialized, 机器人整体类
 *
 */
class Class_Robot
{
  public:
    // 同类可复用对象

    // 遥控器
    Class_DR16 DR16;

    // 斜坡函数底盘速度x
    Class_Slope Slope_Velocity_X;

    // 斜坡函数底盘速度y
    Class_Slope Slope_Velocity_Y;

    // 斜坡函数底盘角速度
    Class_Slope Slope_Omega;

    // 专属对象

    // 底盘
    Class_Chassis Chassis;

    void Init();

    void Loop();

    void TIM_1000ms_Alive_PeriodElapsedCallback();

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_100ms_Calculate_Callback();

    void TIM_10ms_Calculate_PeriodElapsedCallback();

    void TIM_2ms_Calculate_PeriodElapsedCallback();

    void TIM_1ms_Calculate_Callback();

  protected:
    // 初始化相关常量

    // 底盘最大线速度, m/s
    // 电机能力上限 = 33 rad/s * 0.030 m = 0.99 m/s, 取 0.9 留 9% 余量
    // 满推 -> 轮速 30 rad/s, 不会撞 Wheel_Omega_Max(33)
    float Chassis_Velocity_Max = 0.9f;
    // 底盘最大角速度, rad/s
    // 满推自转时的轮速 = ω * L / R = ω * 0.200 / 0.030 = ω * 6.67
    // ω = 4.0 -> 轮速 26.7 rad/s (余量 19%), 约 1.57 秒转一圈
    float Chassis_Omega_Max = 4.0f;
    // 摇杆死区比例
    float DR16_Rocker_Dead_Zone = 0.03f;
};

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
