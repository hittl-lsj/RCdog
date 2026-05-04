#ifndef STWMOTOR_H
#define STWMOTOR_H
#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"

#define STW_MOTOR_CNT 12

#define STW_P_MIN  (-12.5f)
#define STW_P_MAX  12.5f
#define STW_V_MIN  (-65.0f)
#define STW_V_MAX  65.0f
#define STW_T_MIN  (-50.0f)
#define STW_T_MAX   50.0f

typedef struct
{
    uint8_t id;          //can_id 
    double last_position;  
    double position;     //当前角度（rad）
    double velocity;        // 转速（rad/s）
    double torque;        // 转矩（N/m）
    double angle_single_round; // 输出轴单圈角度  

    double first_position;
    uint8_t first_flag;
} STW_Motor_Measure_s;

typedef enum
{
    STW_MOTOR_MODE_MIT = 1,
    STW_MOTOR_MODE_POS_VEL,
    STW_MOROR_MODE_MITPOS
} STW_Motor_WorkMode_e;

typedef struct
{
    struct
    {
        uint16_t position_des;
        uint16_t velocity_des;
        uint16_t torque_des;
        uint16_t Kp;
        uint16_t Kd;
    }MIT; //CMD ID: 0x008
    struct
    {
        float position_des; //目标位置   单位：rev
        int16_t velocity_des; //速度前馈 单位：0.001rev/s
        int16_t torque; //力矩前馈 单位：0.001·m
    }POS_VEL;  // CMD ID：0x00C
} STW_Motor_Send_s;

//伺泰威电机命令码
typedef enum 
{
  STW_CMD_Set_Axis_State = 0x00B,       //设置状态 //上电之后需要设置为闭环状态  8：闭环
  STW_CMD_Set_Controller_Mode = 0x008,  //设置控制模式和输入模式   MIT模式为3/9
  STW_CMD_Mit_Control = 0X08            //MIT运动控制模式
}STW_Motor_Cmd_code;

typedef enum
{
    STW_CONTROL_MODE_VOLTAGE = 0, //电压控制
    STW_CONTROL_MODE_TORQUE,      //力矩控制
    STW_CONTROL_MODE_SPEED,       //速度控制
    STW_CONTROL_MODE_POSITION      //位置控制
}STW_control_mode;
typedef enum 
{
    STW_INPUT_MODE_IDLE = 0, //闲置
    STW_INPUT_MODE_DIRECT_CONTROL, //直接控制
    STW_INPUT_MODE_SPEED_RAMP, //速度斜坡
    STW_INPUT_MODE_POSITION_FILTER, //位置滤波
    STW_INPUT_MODE_TRAPEZOIDAL_CURVE, //梯形曲线
    STW_INPUT_MODE_TORQUE_RAMP, //力矩斜坡
    STW_INPUT_MODE_MIT_CONTROL = 9 //运动控制（MIT）
}STW_input_mode;

typedef enum 
{
    STW_STATUS_UNDEFINED = 0, //未定义
    STW_STATUS_IDLE = 1, //空闲
    STW_STATUS_CALIBRATION = 3, //校准
    STW_STATUS_MOTOR_CALIBRATION = 4, //电机校准
    STW_STATUS_ENCODER_CALIBRATION = 7, //编码器校准
    STW_STATUS_CLOSED_LOOP = 8 //闭环
}STW_Status;

typedef struct
{
    STW_Motor_WorkMode_e work_mode;
    STW_Motor_Send_s stw_send;       // 发送数据缓存区
    STW_Motor_Measure_s measure;
    Motor_Control_Setting_s motor_settings;
    Motor_Controller_s motor_controller;    // 电机控制器

    Motor_Working_Type_e stop_flag;
    CANInstance *motor_can_instace;
    DaemonInstance* motor_daemon;
    __uint32_t lost_cnt;
} STW_Motor_Instance;

STW_Motor_Instance *STWMotorInit(Motor_Init_Config_s *config,STW_Motor_WorkMode_e work_mode);
void STWMotorSetRef(STW_Motor_Instance *motor, float ref);
void STWMotorEnable(STW_Motor_Instance *motor);
void STWMotorStop(STW_Motor_Instance *motor);//不使用使能模式是因为需要收到反馈
void STWMotorControlInit();
STW_Motor_Instance ** Get_STW_Instance(void);
void STWMotorMITControl(STW_Motor_Instance *motor);
void STWMotorSend(STW_Motor_Instance* motor);
void STWMotorSetPos_MIT(STW_Motor_Instance *motor, double target_pos);
void Set_feedforward(STW_Motor_Instance *motor,double tau);
#endif