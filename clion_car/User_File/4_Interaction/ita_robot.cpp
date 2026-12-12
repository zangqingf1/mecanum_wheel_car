/**
 * @file ita_robot.cpp
 * @brief 人机交互控制逻辑
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "ita_robot.h"

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 机器人初始化
 *
 */
void Class_Robot::Init()
{
  // 遥控器初始化
  DR16.Init(&huart3);

  // 底盘初始化
  Chassis.Init();

  // 斜坡函数初始化
  // 参数是"每调用一次的增量", 这里在 1ms 回调里调用, 所以物理斜率除以 1000
  // 加速 2.5 m/s², 减速 3.0 m/s²; 减速永远不小于加速, 否则容易冲过头
  Slope_Velocity_X.Init(2.5f / 1000.0f, 3.0f / 1000.0f);
  Slope_Velocity_Y.Init(2.5f / 1000.0f, 3.0f / 1000.0f);
  // 角加速 4π rad/s², 约每秒两圈
  Slope_Omega.Init(4.0f * PI / 1000.0f, 4.0f * PI / 1000.0f);

  Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
}

/**
 * @brief 前台循环任务
 *
 */
void Class_Robot::Loop() {}

/**
 * @brief 机器人存活检测回调函数, 1000ms 周期
 *
 */
void Class_Robot::TIM_1000ms_Alive_PeriodElapsedCallback() {}

/**
 * @brief 机器人存活检测回调函数, 100ms 周期
 *
 */
void Class_Robot::TIM_100ms_Alive_PeriodElapsedCallback()
{
  DR16.TIM_100ms_Alive_PeriodElapsedCallback();

  Chassis.TIM_100ms_Alive_PeriodElapsedCallback();
}

/**
 * @brief 机器人计算回调函数, 100ms 周期
 *
 */
void Class_Robot::TIM_100ms_Calculate_Callback() {}

/**
 * @brief 机器人计算回调函数, 10ms 周期
 *
 */
void Class_Robot::TIM_10ms_Calculate_PeriodElapsedCallback() {}

/**
 * @brief 机器人计算回调函数, 2ms 周期
 *
 */
void Class_Robot::TIM_2ms_Calculate_PeriodElapsedCallback()
{
  Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();
}

/**
 * @brief 机器人计算回调函数, 1ms 周期
 *
 */
void Class_Robot::TIM_1ms_Calculate_Callback()
{
  // 遥控器掉线 或 左拨杆下档 = 全局急停, 目标速度清零, 底盘失能
  if (DR16.Get_Status() == DR16_Status_DISABLE ||
      DR16.Get_Left_Switch() == DR16_Switch_Status_DOWN)
  {
    Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);

    Slope_Velocity_X.Set_Target(0.0f);
    Slope_Velocity_Y.Set_Target(0.0f);
    Slope_Omega.Set_Target(0.0f);

    Slope_Velocity_X.TIM_Calculate_PeriodElapsedCallback();
    Slope_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();
    Slope_Omega.TIM_Calculate_PeriodElapsedCallback();

    return;
  }

  Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_NORMAL);

  // 摇杆映射
  // 左摇杆上下 = 前后(vx), 左摇杆左右 = 平移(vy), 拨轮 = 原地转向(ω)，反了就改下正负
  const float Direction_X = +1.0f;
  const float Direction_Y = +1.0f;
  const float Direction_W = -1.0f;

  float tmp_velocity_x = Direction_X * DR16.Get_Left_Y() * Chassis_Velocity_Max;
  float tmp_velocity_y = Direction_Y * -DR16.Get_Left_X() * Chassis_Velocity_Max;
  float tmp_omega      = Direction_W * DR16.Get_Yaw() * Chassis_Omega_Max;

  // 死区, 防止松手后车缓慢爬行
  if (Math_Abs(tmp_velocity_x) < DR16_Rocker_Dead_Zone * Chassis_Velocity_Max) { tmp_velocity_x = 0.0f; }
  if (Math_Abs(tmp_velocity_y) < DR16_Rocker_Dead_Zone * Chassis_Velocity_Max) { tmp_velocity_y = 0.0f; }
  if (Math_Abs(tmp_omega) < DR16_Rocker_Dead_Zone * Chassis_Omega_Max) { tmp_omega = 0.0f; }

  // 合速度限幅
  float tmp_velocity_norm = sqrtf(tmp_velocity_x * tmp_velocity_x + tmp_velocity_y * tmp_velocity_y);
  if (tmp_velocity_norm > Chassis_Velocity_Max)
  {
    float tmp_scale = Chassis_Velocity_Max / tmp_velocity_norm;

    tmp_velocity_x *= tmp_scale;
    tmp_velocity_y *= tmp_scale;
  }

  // 斜坡平滑
  Slope_Velocity_X.Set_Target(tmp_velocity_x);
  Slope_Velocity_Y.Set_Target(tmp_velocity_y);
  Slope_Omega.Set_Target(tmp_omega);

  Slope_Velocity_X.TIM_Calculate_PeriodElapsedCallback();
  Slope_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();
  Slope_Omega.TIM_Calculate_PeriodElapsedCallback();

  // 下发到底盘
  Chassis.Set_Target_Velocity_X(Slope_Velocity_X.Get_Out());
  Chassis.Set_Target_Velocity_Y(Slope_Velocity_Y.Get_Out());
  Chassis.Set_Target_Omega(Slope_Omega.Get_Out());
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
