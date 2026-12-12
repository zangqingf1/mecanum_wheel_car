/**
 * @file crt_chassis.h
 * @brief 麦克纳姆轮底盘
 *
 * @note 坐标系: 前 x 正, 左 y 正, 上 z 正, ω 逆时针为正
 * @note 轮组布局(俯视, 车头朝上):
 *         0(左前)   1(右前)
 *         2(左后)   3(右后)
 */

#ifndef CRT_CHASSIS_H
#define CRT_CHASSIS_H

/* Includes ------------------------------------------------------------------*/

#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 底盘控制类型
 *
 */
enum Enum_Chassis_Control_Type
{
  Chassis_Control_Type_DISABLE = 0,
  Chassis_Control_Type_NORMAL,
};

/**
 * @brief 麦克纳姆轮底盘类
 *
 */
class Class_Chassis
{
  public:
    // 同类可复用对象, 四个轮向电机
    Class_Motor_DJI_C610 Motor_Wheel[4];

    void Init();

    inline float Get_Now_Velocity_X();

    inline float Get_Now_Velocity_Y();

    inline float Get_Now_Omega();

    inline float Get_Target_Wheel_Omega(int Index);

    inline float Get_Now_Wheel_Omega(int Index);

    float Get_Wheel_Direction(int Index);

    inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

    inline void Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);

    inline void Set_Target_Velocity_X(float __Target_Velocity_X);

    inline void Set_Target_Velocity_Y(float __Target_Velocity_Y);

    inline void Set_Target_Omega(float __Target_Omega);

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_2ms_Resolution_PeriodElapsedCallback();

  protected:
    // 初始化相关常量，根据实际情况修改

    // 轮半径, m  (实测直径 0.030 m)
    float Wheel_Radius = 0.030f;
    // 半轴距, m, 前后轮中心距 0.200 m 的一半
    float Half_Wheelbase = 0.100f;
    // 半轮距, m, 左右轮中心距 0.200 m 的一半
    float Half_Track = 0.100f;
    // 轮速限幅, rad/s, M2006 P36 输出轴空载约 33.5
    // 取 33; 由此推出最大线速度 = 33 * 0.030 = 0.99 m/s
    float Wheel_Omega_Max = 33.0f;

    // 读变量

    // 由四个轮速反算的车体速度, 仅供观测
    float Now_Velocity_X = 0.0f;
    float Now_Velocity_Y = 0.0f;
    float Now_Omega      = 0.0f;

    // 四个轮子的实际输出轴角速度
    float Now_Wheel_Omega[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    // 读写变量

    // 底盘控制类型
    Enum_Chassis_Control_Type Chassis_Control_Type = Chassis_Control_Type_DISABLE;
    // 目标车体速度, m/s
    float Target_Velocity_X = 0.0f;
    float Target_Velocity_Y = 0.0f;
    // 目标车体角速度, rad/s
    float Target_Omega = 0.0f;

    // 内部变量

    // 目标轮速,
    float Target_Wheel_Omega[4] = {0.0f};

    void _Kinematics_Inverse_Resolution();
};

/* Exported function declarations --------------------------------------------*/

inline float Class_Chassis::Get_Now_Velocity_X() { return (Now_Velocity_X); }

inline float Class_Chassis::Get_Now_Velocity_Y() { return (Now_Velocity_Y); }

inline float Class_Chassis::Get_Now_Omega() { return (Now_Omega); }

inline float Class_Chassis::Get_Target_Wheel_Omega(int Index) { return (Target_Wheel_Omega[Index]); }

inline float Class_Chassis::Get_Now_Wheel_Omega(int Index) { return (Now_Wheel_Omega[Index]); }

inline Enum_Chassis_Control_Type Class_Chassis::Get_Chassis_Control_Type() { return (Chassis_Control_Type); }

inline void Class_Chassis::Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type)
{
  Chassis_Control_Type = __Chassis_Control_Type;
}

inline void Class_Chassis::Set_Target_Velocity_X(float __Target_Velocity_X)
{
  Target_Velocity_X = __Target_Velocity_X;
}

inline void Class_Chassis::Set_Target_Velocity_Y(float __Target_Velocity_Y)
{
  Target_Velocity_Y = __Target_Velocity_Y;
}

inline void Class_Chassis::Set_Target_Omega(float __Target_Omega) { Target_Omega = __Target_Omega; }

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
