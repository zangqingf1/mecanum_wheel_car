/**
 * @file tsk_config_and_callback.cpp
 * @brief 任务调度与中断回调
 *
 * @note 保留: CAN1(四轮电机) / USART3(DR16) / TIM5(1ms 时基) / IWDG
 *        / 串口绘图
 *
 */

/**
 * @brief 注意, 每个类的对象分为专属对象Specialized, 同类可复用对象Reusable以及通用对象Generic
 *
 * 专属对象:
 * 单对单来独打独
 * 比如交互类的底盘对象, 只需要交互对象调用且全局只有一个, 这样看来, 底盘就是交互类的专属对象
 * 这种对象直接封装在上层类里面, 初始化在上层类里面, 调用在上层类里面
 *
 * 同类可复用对象:
 * 各调各的
 * 比如电机的对象, 底盘可以调用, 云台可以调用, 而两者调用的是不同的对象, 这种就是同类可复用对象
 * 电机的pid对象也算同类可复用对象, 它们都在底盘类里初始化
 * 这种对象直接封装在上层类里面, 初始化在最近的一个上层专属对象的类里面, 调用在上层类里面
 *
 * 通用对象:
 * 多个调用同一个
 * 比如底盘陀螺仪对象, 底盘类要调用它做小陀螺, 云台要调用它做方位感知, 因此底盘陀螺仪是通用对象.
 * 这种对象以指针形式进行指定, 初始化在包含所有调用它的上层的类里面, 调用在上层类里面
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "tsk_config_and_callback.h"

#include "4_Interaction/ita_robot.h"
#include "2_Device/Serialplot/dvc_serialplot.h"
#include "1_Middleware/1_Driver/TIM/drv_tim.h"
#include "1_Middleware/1_Driver/WDG/drv_wdg.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

// 全局初始化完成标志位
bool     init_finished = false;
uint32_t flag          = 0;

// 机器人战车!!!
Class_Robot robot;

// 串口绘图
Class_Serialplot serialplot;
static char      Serialplot_Variable_Assignment_List[][SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH] = {
  // 四个轮子速度环共用同一组参数, 远程调 PID 用
  "kp",
  "ki",
  "kd",
  // 预留, 暂未实现
  "mx",
  "my",
  "mw",
};

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief CAN1回调函数
 *
 * @param CAN_RxMessage CAN1收到的消息
 *
 * @note case 里的 ID 必须和 C610 电调上设定的 ID 一致
 *       数组下标含义: 0=左前 1=右前 2=左后 3=右后
 */
void Device_CAN1_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage)
{
  switch (CAN_RxMessage->Header.StdId)
  {
    case (0x201):
    {
      robot.Chassis.Motor_Wheel[0].CAN_RxCpltCallback(CAN_RxMessage->Data);

      break;
    }
    case (0x202):
    {
      robot.Chassis.Motor_Wheel[1].CAN_RxCpltCallback(CAN_RxMessage->Data);

      break;
    }
    case (0x203):
    {
      robot.Chassis.Motor_Wheel[2].CAN_RxCpltCallback(CAN_RxMessage->Data);

      break;
    }
    case (0x204):
    {
      robot.Chassis.Motor_Wheel[3].CAN_RxCpltCallback(CAN_RxMessage->Data);

      break;
    }
  }
}

/**
 * @brief CAN2回调函数
 *
 * @param CAN_RxMessage CAN2收到的消息
 *
 */
void Device_CAN2_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage) { (void) CAN_RxMessage; }

/**
 * @brief USART3遥控器回调函数
 *
 * @param Buffer 收到的消息
 * @param Length 长度
 */
void DR16_UART3_Callback(uint8_t *Buffer, uint16_t Length) { robot.DR16.UART_RxCpltCallback(Buffer, Length); }

/**
 * @brief USART6串口绘图回调函数
 *
 * @param Buffer 收到的消息
 * @param Length 长度
 */
void Serialplot_UART6_Callback(uint8_t *Buffer, uint16_t Length)
{
  serialplot.UART_RxCpltCallback(Buffer, Length);

  // 远程调四个轮子的速度环参数
  switch (serialplot.Get_Variable_Index())
  {
    case (0):
    {
      for (int i = 0; i < 4; i++) { robot.Chassis.Motor_Wheel[i].PID_Omega.Set_K_P(serialplot.Get_Variable_Value()); }

      break;
    }
    case (1):
    {
      for (int i = 0; i < 4; i++) { robot.Chassis.Motor_Wheel[i].PID_Omega.Set_K_I(serialplot.Get_Variable_Value()); }

      break;
    }
    case (2):
    {
      for (int i = 0; i < 4; i++) { robot.Chassis.Motor_Wheel[i].PID_Omega.Set_K_D(serialplot.Get_Variable_Value()); }

      break;
    }
  }
}

/**
 * @brief TIM4任务回调函数, 100us
 *
 */
void Task100us_TIM4_Callback() {}

/**
 * @brief TIM5任务回调函数, 1ms
 *
 */
void Task1ms_TIM5_Callback()
{
  // 模块保持存活
  static int alive_mod100 = 0;
  alive_mod100++;
  if (alive_mod100 == 100)
  {
    alive_mod100 = 0;

    robot.TIM_100ms_Alive_PeriodElapsedCallback();
    robot.TIM_100ms_Calculate_Callback();
  }

  static int alive_mod1000 = 0;
  alive_mod1000++;
  if (alive_mod1000 == 1000)
  {
    alive_mod1000 = 0;

    robot.TIM_1000ms_Alive_PeriodElapsedCallback();
  }

  // 交互层回调函数
  static int interaction_mod10 = 0;
  interaction_mod10++;
  if (interaction_mod10 == 10)
  {
    interaction_mod10 = 0;

    robot.TIM_10ms_Calculate_PeriodElapsedCallback();
  }

  // 串口绘图波形, 5ms
  static int plot_mod5 = 0;
  plot_mod5++;
  if (plot_mod5 == 5)
  {
    plot_mod5 = 0;

    const float tmp_dir = robot.Chassis.Get_Wheel_Direction(0);

    float tmp_target_omega = robot.Chassis.Get_Target_Wheel_Omega(0) * tmp_dir;
    float tmp_now_omega    = robot.Chassis.Get_Now_Wheel_Omega(0);
    float tmp_target_cur   = robot.Chassis.Motor_Wheel[0].Get_Target_Current() * tmp_dir;
    float tmp_now_cur      = robot.Chassis.Motor_Wheel[0].Get_Now_Current() * tmp_dir;
    serialplot.Set_Data(4, &tmp_target_omega, &tmp_now_omega, &tmp_target_cur, &tmp_now_cur);
    serialplot.TIM_1ms_Write_PeriodElapsedCallback();
  }

  static int interaction_mod2 = 0;
  interaction_mod2++;
  if (interaction_mod2 == 2)
  {
    interaction_mod2 = 0;

    robot.TIM_2ms_Calculate_PeriodElapsedCallback();
  }

  robot.TIM_1ms_Calculate_Callback();

  // 设备层回调函数

  // 驱动层回调函数

  TIM_1ms_CAN_PeriodElapsedCallback();
  TIM_1ms_UART_PeriodElapsedCallback();
  TIM_1ms_IWDG_PeriodElapsedCallback();
  flag++;
}

/**
 * @brief 初始化任务
 *
 */
void Task_Init()
{
  // 驱动层初始化

  // CAN总线初始化
  CAN_Init(&hcan1, Device_CAN1_Callback);
  CAN_Init(&hcan2, Device_CAN2_Callback);

  // UART初始化, 36 是 DMA 接收缓冲区上限(DBUS 一帧 18 字节), 不是固定帧长
  UART_Init(&huart3, DR16_UART3_Callback, 36);

  // 串口绘图
  UART_Init(&huart6, Serialplot_UART6_Callback, SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH);
  serialplot.Init(&huart6, Serialplot_Checksum_8_DISABLE, 6, (char **) Serialplot_Variable_Assignment_List);

  // 定时器初始化
  TIM_Init(&htim5, Task1ms_TIM5_Callback);

  // 喂狗
  IWDG_Independent_Feed();

  // 机器人战车初始化
  robot.Init();

  // 使能调度时钟, 必须在 robot.Init() 之后
  HAL_TIM_Base_Start_IT(&htim5);

  // 标记初始化完成
  init_finished = true;

  // 等待系统, 这期间 1ms 中断里的喂狗会继续工作, 不会触发复位
  HAL_Delay(2000);
}

/**
 * @brief 前台循环任务
 *
 */
void Task_Loop() { robot.Loop(); }

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
