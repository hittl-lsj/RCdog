/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include "stw_motor.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "Leg_control.h"
#include "Observer.h"
#include "remote_control.h"
#include "servo_motor.h"
/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static STW_Motor_Instance *hip_lf, *hip_rf, *hip_lb, *hip_rb, // 髋关节电机
                          *thigh_lf, *thigh_rf, *thigh_lb, *thigh_rb,// 大腿电机
                          *calf_lf, *calf_rf, *calf_lb, *calf_rb;// 小腿电机

                          static ServoInstance *servo_instance;
static LegTarget target_lf, target_rf, target_lb, target_rb;// 逆解得到的四条腿的目标关节角度

float test_motor_tau=0;
float test_angle_hip=0;
float test_angle_thigh=0;
float test_angle_calf=0;

//计数变量
int current_time=0;
uint8_t init_flag=0;

double test_pos=0;

#define SERVO_OPEN_ANGLE 0.08f
#define SERVO_CLOSE_ANGLE 0.04f

void Offset_sign_init(void)
{
    target_lf.hip_offset_sign = 1;
    target_lf.thigh_offset_sign = 1;

    target_rf.hip_offset_sign = 1;
    target_rf.thigh_offset_sign = -1;

    target_lb.hip_offset_sign = -1;
    target_lb.thigh_offset_sign = 1;

    target_rb.hip_offset_sign = -1;
    target_rb.thigh_offset_sign = -1;
}

void ChassisInit()
{
    rc_data = RemoteControlInit(&huart5);   
    Leg_Control_Init();
    Observer_Init();
    Offset_sign_init();
    Dog_data *dog_data = Get_Dog_Data();
    Servo_Init_Config_s servo_init_config=
    {
    .servo_id = 1,
        .servo_type = PWM_Servo,
        .pwm_init_config = {
            .id = NULL,
            .htim = &htim2,
            .channel = TIM_CHANNEL_3,
            .period = 0.02f,        // 20ms周期，对应50Hz标准舵机信号
            .dutyratio = 0.075f,    // 1.5ms脉冲，对应舵机中位
        },
        ._handle = NULL,
    };
    servo_instance = ServoInit(&servo_init_config);

    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s Leg_motor_config_can1 = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 0,//0.8 // 4.5
                .Ki = 0,  // 0
                .Kd = 0,  // 0
                .IntegralLimit = 30,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 50,
            },
            .angle_PID = {
                .Kp = 0, //30 // 0.4
                .Ki = 0,  //10 // 0
                .Kd = 0,
                .IntegralLimit = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 20,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD
        },
        .motor_type = STW6010_8,
    };
      Motor_Init_Config_s Leg_motor_config_can2 = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 0,//-0.8 // 4.5
                .Ki = 0,  // 0
                .Kd = 0,  // 0
                .IntegralLimit = 30,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 50,
            },
            .angle_PID = {
                .Kp = 0,//-28 // 0.4
                .Ki = 0,//-10   // 0
                .Kd = 0,
                .IntegralLimit = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 20,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD
        },
        .motor_type = STW6010_8,
    };
      Motor_Init_Config_s Leg_motor_config_can3 = {
        .can_init_config.can_handle = &hcan3,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 0,//0.8, // 4.5
                .Ki = 0,  // 0
                .Kd = 0,  // 0
                .IntegralLimit = 30,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 50,
            },
            .angle_PID = {
                .Kp = 0,//-10, // 0.4
                .Ki = 0,//-15,   // 0
                .Kd = 0,
                .IntegralLimit = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 20,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD, //力矩前馈
        },
        .motor_type = STW6010_8,
    };


    //左前电机
    Leg_motor_config_can1.can_init_config.tx_id = 1;
    Leg_motor_config_can1.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_lf.hip_angle;
    Leg_motor_config_can1.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can1.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Kp = -30;//-30;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Ki = -10;//-10;
    Leg_motor_config_can1.controller_param_init_config.current_feedforward_ptr = &target_lf.feed_forward_tau_hip; //髋关节力矩前馈
    hip_lf=STWMotorInit(&Leg_motor_config_can1,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can2.can_init_config.tx_id = 1;
    Leg_motor_config_can2.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_lf.thigh_angle;
    Leg_motor_config_can2.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can2.controller_param_init_config.speed_PID.Kp = -0.6;//-0.8;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Kp = -40;//-28;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Ki = -10;//-10;
    Leg_motor_config_can2.controller_param_init_config.current_feedforward_ptr = &target_lf.feed_forward_tau_thigh; //大腿力矩前馈
    thigh_lf=STWMotorInit(&Leg_motor_config_can2,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can3.can_init_config.tx_id = 1;
    Leg_motor_config_can3.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_lf.calf_angle;
    Leg_motor_config_can3.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can3.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Kp = -70;//-10;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Ki = -30;//-15;
    Leg_motor_config_can3.controller_param_init_config.current_feedforward_ptr = &target_lf.feed_forward_tau_calf; //小腿力矩前馈
    calf_lf=STWMotorInit(&Leg_motor_config_can3,STW_MOROR_MODE_MITPOS);

    //右前电机
    Leg_motor_config_can1.can_init_config.tx_id = 2;
    Leg_motor_config_can1.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_rf.hip_angle;
    Leg_motor_config_can1.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can1.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Kp = -30;//-30;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Ki = -10;//-10;
    Leg_motor_config_can1.controller_param_init_config.current_feedforward_ptr = &target_rf.feed_forward_tau_hip; //髋关节力矩前馈
    hip_rf=STWMotorInit(&Leg_motor_config_can1,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can2.can_init_config.tx_id = 2;
    Leg_motor_config_can2.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_rf.thigh_angle;
    Leg_motor_config_can2.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can2.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Kp = 40;//28;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Ki = 10;//10;
    Leg_motor_config_can2.controller_param_init_config.current_feedforward_ptr = &target_rf.feed_forward_tau_thigh; //大腿力矩前馈
    thigh_rf=STWMotorInit(&Leg_motor_config_can2,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can3.can_init_config.tx_id = 2;
    Leg_motor_config_can3.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_rf.calf_angle;
    Leg_motor_config_can3.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    Leg_motor_config_can3.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Kp = -70;//-10;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Ki = -30;//-15;
    Leg_motor_config_can3.controller_param_init_config.current_feedforward_ptr = &target_rf.feed_forward_tau_calf; //小腿力矩前馈
    calf_rf=STWMotorInit(&Leg_motor_config_can3,STW_MOROR_MODE_MITPOS);

    //左后电机
    Leg_motor_config_can1.can_init_config.tx_id = 3;
    Leg_motor_config_can1.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_lb.hip_angle;
    Leg_motor_config_can1.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can1.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Kp = 30;//30;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Ki = 10;//10;
    Leg_motor_config_can1.controller_param_init_config.current_feedforward_ptr = &target_lb.feed_forward_tau_hip; //髋关节力矩前馈
    hip_lb=STWMotorInit(&Leg_motor_config_can1,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can2.can_init_config.tx_id = 3;
    Leg_motor_config_can2.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_lb.thigh_angle;
    Leg_motor_config_can2.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can2.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Kp = -40;//-28;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Ki = -10;//-10;
    Leg_motor_config_can2.controller_param_init_config.current_feedforward_ptr = &target_lb.feed_forward_tau_thigh; //大腿力矩前馈
    thigh_lb=STWMotorInit(&Leg_motor_config_can2,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can3.can_init_config.tx_id = 3;
    Leg_motor_config_can3.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_lb.calf_angle;
    Leg_motor_config_can3.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can3.controller_param_init_config.speed_PID.Kp = 0.6;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Kp = -70;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Ki = -30;
    Leg_motor_config_can3.controller_param_init_config.current_feedforward_ptr = &target_lb.feed_forward_tau_calf; //小腿力矩前馈
    calf_lb=STWMotorInit(&Leg_motor_config_can3,STW_MOROR_MODE_MITPOS);

    //右后电机
    Leg_motor_config_can1.can_init_config.tx_id = 4;
    Leg_motor_config_can1.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_rb.hip_angle;
    Leg_motor_config_can1.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can1.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Kp = 30;//30;
    Leg_motor_config_can1.controller_param_init_config.angle_PID.Ki = 10;//10;
    Leg_motor_config_can1.controller_param_init_config.current_feedforward_ptr = &target_rb.feed_forward_tau_hip; //髋关节力矩前馈
    hip_rb=STWMotorInit(&Leg_motor_config_can1,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can2.can_init_config.tx_id = 4;
    Leg_motor_config_can2.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_rb.thigh_angle;
    Leg_motor_config_can2.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    Leg_motor_config_can2.controller_param_init_config.speed_PID.Kp = 0.6;//0.8;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Kp = 40;//28;
    Leg_motor_config_can2.controller_param_init_config.angle_PID.Ki = 10;//10;
    Leg_motor_config_can2.controller_param_init_config.current_feedforward_ptr = &target_rb.feed_forward_tau_thigh; //大腿力矩前馈
    thigh_rb=STWMotorInit(&Leg_motor_config_can2,STW_MOROR_MODE_MITPOS);

    Leg_motor_config_can3.can_init_config.tx_id = 4;
    Leg_motor_config_can3.controller_param_init_config.other_angle_feedback_ptr= &dog_data->Leg_rb.calf_angle;
    Leg_motor_config_can3.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;//反转
    Leg_motor_config_can3.controller_param_init_config.speed_PID.Kp = 0.6;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Kp = -70;
    Leg_motor_config_can3.controller_param_init_config.angle_PID.Ki = -30;
    Leg_motor_config_can3.controller_param_init_config.current_feedforward_ptr = &target_rb.feed_forward_tau_calf; //小腿力矩前馈
    calf_rb=STWMotorInit(&Leg_motor_config_can3,STW_MOROR_MODE_MITPOS);

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

//设置12个电机的目标角度
static void Dog_Motor_control(LegTarget *target_lf,LegTarget *target_rf,LegTarget *target_lb,LegTarget *target_rb)
{
    if(target_lf==NULL || target_rf==NULL || target_lb==NULL || target_rb==NULL) return;

    STWMotorSetRef(hip_lf,   target_lf->hip);
    // STWMotorSetRef(thigh_lf, target_lf->thigh);
    STWMotorSetPos_MIT(thigh_lf,target_lf->thigh);
    STWMotorSetRef(calf_lf,  target_lf->calf);

    STWMotorSetRef(hip_rf,   target_rf->hip);
    STWMotorSetRef(thigh_rf, target_rf->thigh);
    STWMotorSetRef(calf_rf,  target_rf->calf);

    STWMotorSetRef(hip_lb,   target_lb->hip);
    STWMotorSetRef(thigh_lb, target_lb->thigh);
    STWMotorSetRef(calf_lb,  target_lb->calf);

    STWMotorSetRef(hip_rb,   target_rb->hip);
    STWMotorSetRef(thigh_rb, target_rb->thigh);
    STWMotorSetRef(calf_rb,  target_rb->calf);

    
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

Leg_controller_param *leg_controller_param = Get_Leg_Controller_Param();
    //TODO：失控检测待完善
    if(switch_is_down(rc_data->rc.switch_right)||rc_data->rc.switch_right==0)
    {
        chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;
        
    }
    else
    {
        chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
    }

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        STWMotorStop(hip_lb);
        STWMotorStop(hip_lf);
        STWMotorStop(hip_rb);
        STWMotorStop(hip_rf);
        STWMotorStop(calf_lb);
        STWMotorStop(calf_lf);
        STWMotorStop(calf_rb);
        STWMotorStop(calf_rf);
        STWMotorStop(thigh_lb);
        STWMotorStop(thigh_lf);
        STWMotorStop(thigh_rb);
        STWMotorStop(thigh_rf);
    }
    else
    { // 正常工作

        // STWMotorStop(hip_lb);
        // STWMotorStop(hip_lf);
        // STWMotorStop(hip_rb);
        // STWMotorStop(hip_rf);
        // STWMotorStop(calf_lb);
        // STWMotorStop(calf_lf);
        // STWMotorStop(calf_rb);
        // STWMotorStop(calf_rf);
        // STWMotorStop(thigh_lb);
        // STWMotorStop(thigh_lf);
        // STWMotorStop(thigh_rb);
        // STWMotorStop(thigh_rf);

        STWMotorEnable(hip_lb);
        STWMotorEnable(hip_lf);
        STWMotorEnable(hip_rb);
        STWMotorEnable(hip_rf);
        STWMotorEnable(calf_lb);
        STWMotorEnable(calf_lf);
        STWMotorEnable(calf_rb);
        STWMotorEnable(calf_rf);
        STWMotorEnable(thigh_lb);
        STWMotorEnable(thigh_lf);
        STWMotorEnable(thigh_rb);
        STWMotorEnable(thigh_rf);
    }
  

    Observer_Update();
    current_time=DWT_GetTimeline_ms();
    //从0加到周期T,再从0加到周期T,以此类推,所以取模周期T
    // current_time %= leg_controller_param->T;

    Dog_Update_State(current_time);

    // Dog_Update_Stance_Feedforward(&target_lf, &target_rf,&target_lb, &target_rb);

    Step_track(&target_lf, LEG_LF, current_time, 0);
    Step_track(&target_rf, LEG_RF, current_time, leg_controller_param->T/2);
    Step_track(&target_lb, LEG_LB, current_time, leg_controller_param->T/2);
    Step_track(&target_rb, LEG_RB, current_time, 0);

    Leg_Control_InverseKinematics(&target_lf);
    Leg_Control_InverseKinematics(&target_rf);
    Leg_Control_InverseKinematics(&target_lb);
    Leg_Control_InverseKinematics(&target_rb);

    // Dog_Motor_control(&target_lf,&target_rf,&target_lb,&target_rb);

    STWMotorSetPos_MIT(hip_lf,target_lf.hip-HIP_ZERO_OFFSET+hip_lf->measure.first_position);
    STWMotorSetPos_MIT(thigh_lf,-(target_lf.thigh-THIGH_ZERO_OFFSET)+thigh_lf->measure.first_position);
    STWMotorSetPos_MIT(calf_lf,-(target_lf.calf-CALF_ZERO_OFFSET+calf_lf->measure.first_position));

    STWMotorSetPos_MIT(hip_lb,-(target_lb.hip-HIP_ZERO_OFFSET+hip_lb->measure.first_position));
    STWMotorSetPos_MIT(thigh_lb,-(target_lb.thigh-THIGH_ZERO_OFFSET)+thigh_lb->measure.first_position);
    STWMotorSetPos_MIT(calf_lb,-(target_lb.calf-CALF_ZERO_OFFSET+calf_lb->measure.first_position));

    STWMotorSetPos_MIT(hip_rf,target_rf.hip-HIP_ZERO_OFFSET+hip_rf->measure.first_position);
    STWMotorSetPos_MIT(thigh_rf,target_rf.thigh-THIGH_ZERO_OFFSET+thigh_rf->measure.first_position);
    STWMotorSetPos_MIT(calf_rf,target_rf.calf-CALF_ZERO_OFFSET+calf_rf->measure.first_position);

    STWMotorSetPos_MIT(hip_rb,-(target_rb.hip-HIP_ZERO_OFFSET+hip_rb->measure.first_position));
    STWMotorSetPos_MIT(thigh_rb,target_rb.thigh-THIGH_ZERO_OFFSET+thigh_rb->measure.first_position);
    STWMotorSetPos_MIT(calf_rb,target_rb.calf-CALF_ZERO_OFFSET+calf_rb->measure.first_position);

    if(rc_data->rc.dial>=300) ServoSetAngle(servo_instance, SERVO_OPEN_ANGLE);
    else if (rc_data->rc.dial<=-300)ServoSetAngle(servo_instance, SERVO_CLOSE_ANGLE);
    // Set_feedforward(hip_lf,target_lf.feed_forward_tau_hip);
    // Set_feedforward(thigh_lf,target_lf.feed_forward_tau_thigh);
    // Set_feedforward(calf_lf,target_lf.feed_forward_tau_calf);
    
    // Set_feedforward(hip_rf,target_rf.feed_forward_tau_hip);
    // Set_feedforward(thigh_rf,target_rf.feed_forward_tau_thigh);
    // Set_feedforward(calf_rf,target_rf.feed_forward_tau_calf);

    // Set_feedforward(hip_lb,target_lb.feed_forward_tau_hip);
    // Set_feedforward(thigh_lb,target_lb.feed_forward_tau_thigh);
    // Set_feedforward(calf_lb,target_lb.feed_forward_tau_calf);

    // Set_feedforward(hip_rb,target_rb.feed_forward_tau_hip);
    // Set_feedforward(thigh_rb,target_rb.feed_forward_tau_thigh);
    // Set_feedforward(calf_rb,target_rb.feed_forward_tau_calf);

    // STWMotorSetRef(hip_lf,HIP_ZERO_OFFSET+test_angle_hip);
    // // STWMotorSetRef(thigh_lf,THIGH_ZERO_OFFSET+test_angle_thigh);
    // STWMotorSetRef(calf_lf,CALF_ZERO_OFFSET+test_angle_calf);

    // STWMotorSetRef(hip_rf,HIP_ZERO_OFFSET+test_angle_hip);
    // STWMotorSetRef(thigh_rf,THIGH_ZERO_OFFSET+test_angle_thigh);
    // STWMotorSetRef(calf_rf,CALF_ZERO_OFFSET+test_angle_calf);

    // STWMotorSetRef(hip_lb,HIP_ZERO_OFFSET+test_angle_hip);
    // STWMotorSetRef(thigh_lb,THIGH_ZERO_OFFSET+test_angle_thigh);
    // STWMotorSetRef(calf_lb,CALF_ZERO_OFFSET+test_angle_calf);

    // STWMotorSetRef(hip_rb,HIP_ZERO_OFFSET+test_angle_hip);
    // STWMotorSetRef(thigh_rb,THIGH_ZERO_OFFSET+test_angle_thigh);
    // STWMotorSetRef(calf_rb,CALF_ZERO_OFFSET+test_angle_calf);


    // 推送反馈消息 
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
#endif // CHASSIS_BOARD
}


