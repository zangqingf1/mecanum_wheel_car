/**
 * @file crt_chassis.cpp
 * @brief 麦克纳姆轮底盘
 *
 * @note 坐标系: 前 x 正, 左 y 正, 上 z 正, ω 逆时针为正
 * @note 轮组布局(俯视, 车头朝上): 0=左前 1=右前 2=左后 3=右后
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_chassis.h"

#include "1_Middleware/1_Driver/Math/drv_math.h"

/* Private macros ------------------------------------------------------------*/

// M2006 P36 标准减速箱为 36:1
#define CHASSIS_GEARBOX_RATE 36.0f

// 目标角速度低于这个值(rad/s)就认为"静止", 清掉积分项
#define CHASSIS_INTEGRAL_CLEAR_OMEGA 0.5f

/* Private variables ---------------------------------------------------------*/

/**
 * @brief 电机安装方向系数
 * 0 左前, 1 右前, 2 左后, 3 右后
 */
static const float Wheel_Direction[4] = {-1.0f, +1.0f, -1.0f, +1.0f};

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 底盘初始化
 *
 */
void Class_Chassis::Init()
{
  // 轮速环 PID 初始化
  // 参数顺序: K_P, K_I, K_D, K_F, I_Out_Max, Out_Max, D_T
  // 底盘跑 2ms, D_T 必须是 0.002
  for (int i = 0; i < 4; i++)
  {
    Motor_Wheel[i].PID_Omega.Init(0.3f, 0.036f, 0.0f, 0.0f, 5.0f, 0.0f, 0.002f);
  }

  // 轮向电机初始化, 四个都用 OMEGA 闭环
  Motor_Wheel[0].Init(&hcan1, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_OMEGA, CHASSIS_GEARBOX_RATE,
                      10.0f);

  Motor_Wheel[1].Init(&hcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_OMEGA, CHASSIS_GEARBOX_RATE,
                      10.0f);

  Motor_Wheel[2].Init(&hcan1, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_OMEGA, CHASSIS_GEARBOX_RATE,
                      10.0f);

  Motor_Wheel[3].Init(&hcan1, Motor_DJI_ID_0x204, Motor_DJI_Control_Method_OMEGA, CHASSIS_GEARBOX_RATE,
                      10.0f);

  Chassis_Control_Type = Chassis_Control_Type_DISABLE;
}

/**
 *
 * @brief 底盘存活检测回调函数, 100ms 周期
 *
 */
void Class_Chassis::TIM_100ms_Alive_PeriodElapsedCallback()
{
  for (int i = 0; i < 4; i++)
  {
    Motor_Wheel[i].TIM_100ms_Alive_PeriodElapsedCallback();
  }
}

/**
 * @brief 底盘控制回调函数, 2ms 周期
 *
 */
void Class_Chassis::TIM_2ms_Resolution_PeriodElapsedCallback()
{
  // 失能状态下目标速度清零, 车原地保持
  if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
  {
    Target_Velocity_X = 0.0f;
    Target_Velocity_Y = 0.0f;
    Target_Omega      = 0.0f;
  }

  _Kinematics_Inverse_Resolution();

  for (int i = 0; i < 4; i++)
  {
    Motor_Wheel[i].Set_Target_Omega(Target_Wheel_Omega[i]);

    // 静止时清积分
    if (Math_Abs(Target_Wheel_Omega[i]) < CHASSIS_INTEGRAL_CLEAR_OMEGA)
    {
      Motor_Wheel[i].PID_Omega.Set_Integral_Error(0.0f);
    }

    Motor_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
  }
}

/**
 * @brief 麦轮运动学逆解, 车体速度分解到四个轮子的角速度
 *
 */
void Class_Chassis::_Kinematics_Inverse_Resolution()
{
  // L = 半轴距 + 半轮距
  const float L = Half_Wheelbase + Half_Track;
  //   0 左前(/) 与 3 右后(/) : v = Vx - Vy
  //   1 右前(\) 与 2 左后(\) : v = Vx + Vy
  const float v_FL = Target_Velocity_X - Target_Velocity_Y - Target_Omega * L;
  const float v_FR = Target_Velocity_X + Target_Velocity_Y + Target_Omega * L;
  const float v_RL = Target_Velocity_X + Target_Velocity_Y - Target_Omega * L;
  const float v_RR = Target_Velocity_X - Target_Velocity_Y + Target_Omega * L;

  // 线速度换算成输出轴角速度, 并乘上安装方向系数
  Target_Wheel_Omega[0] = v_FL / Wheel_Radius * Wheel_Direction[0];
  Target_Wheel_Omega[1] = v_FR / Wheel_Radius * Wheel_Direction[1];
  Target_Wheel_Omega[2] = v_RL / Wheel_Radius * Wheel_Direction[2];
  Target_Wheel_Omega[3] = v_RR / Wheel_Radius * Wheel_Direction[3];

  // 限幅
  float tmp_wheel_max = 0.0f;

  for (int i = 0; i < 4; i++)
  {
    if (Math_Abs(Target_Wheel_Omega[i]) > tmp_wheel_max) { tmp_wheel_max = Math_Abs(Target_Wheel_Omega[i]); }
  }

  if (tmp_wheel_max > Wheel_Omega_Max)
  {
    const float tmp_scale = Wheel_Omega_Max / tmp_wheel_max;

    for (int i = 0; i < 4; i++) { Target_Wheel_Omega[i] *= tmp_scale; }
  }

  // 用实际轮速反算车体速度, 只做观测, 不参与控制
  const float tmp_w0 = Motor_Wheel[0].Get_Now_Omega() * Wheel_Direction[0];
  const float tmp_w1 = Motor_Wheel[1].Get_Now_Omega() * Wheel_Direction[1];
  const float tmp_w2 = Motor_Wheel[2].Get_Now_Omega() * Wheel_Direction[2];
  const float tmp_w3 = Motor_Wheel[3].Get_Now_Omega() * Wheel_Direction[3];

  // 存成读变量, 供串口绘图与 Target_Wheel_Omega 直接对比
  Now_Wheel_Omega[0] = tmp_w0;
  Now_Wheel_Omega[1] = tmp_w1;
  Now_Wheel_Omega[2] = tmp_w2;
  Now_Wheel_Omega[3] = tmp_w3;

  Now_Velocity_X = (tmp_w0 + tmp_w1 + tmp_w2 + tmp_w3) * Wheel_Radius / 4.0f;

  Now_Velocity_Y = (-tmp_w0 + tmp_w1 + tmp_w2 - tmp_w3) * Wheel_Radius / 4.0f;

  Now_Omega = ((tmp_w1 + tmp_w3) - (tmp_w0 + tmp_w2)) * Wheel_Radius / (4.0f * L);
}

/**
 * @brief 获取电机安装方向系数
 *
 * @param Index 轮序号, 0=左前 1=右前 2=左后 3=右后
 * @return float +1 或 -1
 */
float Class_Chassis::Get_Wheel_Direction(int Index) { return (Wheel_Direction[Index]); }

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
