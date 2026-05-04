#include "stw_motor.h"
#include "memory.h"
#include "general_def.h"
#include "cmsis_os.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"

static uint8_t idx;
STW_Motor_Instance *stw_motor_instance[STW_MOTOR_CNT]={NULL};
static osThreadId stw_task_handle[STW_MOTOR_CNT];

#define MIT_KP 10
#define MIT_KD 0.2

double test_kp=40;
double test_kd=0.9;

STW_Motor_Instance ** Get_STW_Instance(void)
{
   return stw_motor_instance;
}

// 将多圈角度转换为单圈角度（-π到π之间）
static float multi_to_single_angle_pi(float multi_angle_rad) 
{
    const float two_pi = 2.0f * PI;
    float single_angle = fmodf(multi_angle_rad, two_pi);  
    if (single_angle > PI) 
    {
        single_angle -= two_pi;
    } else if (single_angle < -PI) 
    {
        single_angle += two_pi;
    } 
    return single_angle;
}

/**
************************************************************************
* @brief:      	STWMotor_Set_Mode: 设置电机模式函数
* @param[in]:   *motor:指向STW电机实例的指针
* @param[in]:   control_mode:控制模式
* @param[in]:   input_mode:输入模式
* @param[in]:   motor_id:电机id
* @details:    	通过CAN总线向特定电机发送启用特定模式的命令
************************************************************************
**/
static void STWMotor_Set_Mode(STW_Motor_Instance *motor,STW_control_mode control_mode,STW_input_mode input_mode,uint32_t motor_id)
{
    motor->motor_can_instace->txconf.Identifier = (motor_id << 5) | 0x0B;

    //  Set_Filter(motor->motor_can_instace);
    // CANAddFilter(motor->motor_can_instace);
    // fdcan_filter_conf.FilterConfig=(_instance->tx_id & 1) ? FDCAN_FILTER_TO_RXFIFO0 : FDCAN_FILTER_TO_RXFIFO1;//奇数id的模块会被分配到FIFO0,偶数id的模块会被分配到FIFO1
	// fdcan_filter_conf.FilterID1=_instance->rx_id;
	// fdcan_filter_conf.FilterID2=_instance->rx_id;

    motor->motor_can_instace->tx_buff[0] = (uint8_t)(control_mode & 0xFF); 
    motor->motor_can_instace->tx_buff[1] = (uint8_t)((control_mode >> 8) & 0xFF); 
    motor->motor_can_instace->tx_buff[2] = (uint8_t)((control_mode >> 16) & 0xFF); 
    motor->motor_can_instace->tx_buff[3] = (uint8_t)((control_mode >> 24) & 0xFF);  
    motor->motor_can_instace->tx_buff[4] = (uint8_t)(input_mode & 0xFF);
    motor->motor_can_instace->tx_buff[5] = (uint8_t)((input_mode >> 8) & 0xFF);
    motor->motor_can_instace->tx_buff[6] = (uint8_t)((input_mode >> 16) & 0xFF);
    motor->motor_can_instace->tx_buff[7] = (uint8_t)((input_mode >> 24) & 0xFF);

    CANTransmit(motor->motor_can_instace, 1);
}

/**
************************************************************************
* @brief:      	STWMotor_Set_Status: 设置电机状态函数
* @param[in]:   *motor:指向STW电机实例的指针
* @param[in]:   control_mode:控制模式
* @param[in]::     	input_mode：输入模式
* @details:    	通过CAN总线向特定电机发送启用特定模式的命令
************************************************************************
**/
static void STWMotor_Set_Status(STW_Motor_Instance *motor,STW_Status status,uint32_t motor_id)
{
    motor->motor_can_instace->txconf.Identifier = (motor_id << 5) | 0x07;

    // Set_Filter(motor->motor_can_instace);
    // CANAddFilter(motor->motor_can_instace);

    motor->motor_can_instace->tx_buff[0] = (uint8_t)(status & 0xFF); 
    motor->motor_can_instace->tx_buff[1] = (uint8_t)((status >> 8) & 0xFF); 
    motor->motor_can_instace->tx_buff[2] = (uint8_t)((status >> 16) & 0xFF); 
    motor->motor_can_instace->tx_buff[3] = (uint8_t)((status >> 24) & 0xFF);  
    motor->motor_can_instace->tx_buff[4] = (uint8_t)0x00; 
    motor->motor_can_instace->tx_buff[5] = (uint8_t)0x00; 
    motor->motor_can_instace->tx_buff[6] = (uint8_t)0x00; 
    motor->motor_can_instace->tx_buff[7] = (uint8_t)0x00; 

    CANTransmit(motor->motor_can_instace, 1);
}


static void STWMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp; // 用于暂存解析值,稍后转换成double数据,避免多次创建临时变量
    uint8_t *rxbuff = motor_can->rx_buff;
    STW_Motor_Instance *motor = (STW_Motor_Instance *)motor_can->id;
    STW_Motor_Measure_s *measure = &(motor->measure); // 将can实例中保存的id转换成电机实例的指针

    DaemonReload(motor->motor_daemon);

    // can_id
    measure->id=rxbuff[0];
    //上次位置
    measure->last_position = measure->position;

    //当前位置
    tmp = (uint16_t)((rxbuff[1]<<8)|rxbuff[2]);
    measure->position = tmp * 25.0 / 65535 -12.5;

    if(measure->first_flag == 0){
        measure->first_position = measure->position;
        measure->first_flag = 1;
    }
    //当前速度
    tmp=(uint16_t)((rxbuff[3]<<4) | rxbuff[4]>>4);
    measure->velocity = tmp * 130.0 / 4095 - 65;
    //当前转矩
    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = tmp * 100.0 / 4095 - 50.0;

    measure->angle_single_round= multi_to_single_angle_pi(measure->position);
}


static void STWMotorLostCallback(void *motor_ptr)
{
}

STW_Motor_Instance *STWMotorInit(Motor_Init_Config_s *config, STW_Motor_WorkMode_e work_mode)
{
    STW_Motor_Instance *motor = (STW_Motor_Instance *)malloc(sizeof(STW_Motor_Instance));
    memset(motor, 0, sizeof(STW_Motor_Instance));

    motor->work_mode = work_mode;
    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    motor->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.can_module_callback = STWMotorDecode;
    config->can_init_config.id = motor;

    uint32_t tmp_id=config->can_init_config.tx_id;


    Daemon_Init_Config_s conf = {
        .callback = STWMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,  //100ms
    };
    motor->motor_daemon = DaemonRegister(&conf);

    STWMotorEnable(motor);

    config->can_init_config.rx_id = tmp_id << 5 | 0x0B;
    config->can_init_config.tx_id = tmp_id << 5 | 0x0B;
    motor->motor_can_instace = CANRegister(&config->can_init_config);
    //目前阶段只需要设置模式为MIT
    STWMotor_Set_Mode(motor, STW_CONTROL_MODE_POSITION, STW_INPUT_MODE_MIT_CONTROL,tmp_id);
    DWT_Delay(0.1);
    //设置电机状态为闭环状态（使能） 
    config->can_init_config.rx_id = tmp_id << 5 | 0x07;
    config->can_init_config.tx_id = tmp_id << 5 | 0x07;
    motor->motor_can_instace = CANRegister(&config->can_init_config);
    STWMotor_Set_Status(motor, STW_STATUS_CLOSED_LOOP, tmp_id);
    DWT_Delay(0.1);
    switch(work_mode)
    {
        case STW_MOTOR_MODE_MIT:
        config->can_init_config.rx_id = tmp_id << 5 | 0x08;
        config->can_init_config.tx_id = tmp_id << 5 | 0x08;
        break;

        case  STW_MOROR_MODE_MITPOS:
        config->can_init_config.rx_id = tmp_id << 5 | 0x08;
        config->can_init_config.tx_id = tmp_id << 5 | 0x08;
        break;

     default:
        break;
    }
    motor->motor_can_instace = CANRegister(&config->can_init_config);
    DWT_Delay(0.5);
    stw_motor_instance[idx++] = motor;
    return motor;
}


void STWMotorTask(void const *argument)
{

    STW_Motor_Instance *motor = (STW_Motor_Instance *)argument;

    while (1)
    {

     switch (motor->work_mode)
     {
        case STW_MOTOR_MODE_MIT:
        STWMotorMITControl(motor);
        break;

        case STW_MOROR_MODE_MITPOS:
        STWMotorMITControl_POS(motor);

     default:
        break;
     }
     
     STWMotorSend(motor);

     osDelay(2);

    }

}

void STWMotorSend(STW_Motor_Instance* motor)
{
    switch(motor->work_mode)
    {
        //MIT模式
       case STW_MOTOR_MODE_MIT :
       {
        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor->stw_send.MIT.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor->stw_send.MIT.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor->stw_send.MIT.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor->stw_send.MIT.velocity_des & 0xF) << 4) | (motor->stw_send.MIT.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor->stw_send.MIT.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor->stw_send.MIT.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor->stw_send.MIT.Kd & 0xF) << 4) | (motor->stw_send.MIT.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor->stw_send.MIT.torque_des);
       }
        break;

        case STW_MOROR_MODE_MITPOS:
        {
        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor->stw_send.MIT.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor->stw_send.MIT.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor->stw_send.MIT.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor->stw_send.MIT.velocity_des & 0xF) << 4) | (motor->stw_send.MIT.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor->stw_send.MIT.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor->stw_send.MIT.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor->stw_send.MIT.Kd & 0xF) << 4) | (motor->stw_send.MIT.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor->stw_send.MIT.torque_des);
       }

  default:
        break;
    }

     CANTransmit(motor->motor_can_instace, 1);
}

void STWMotorControlInit()
{
    char stw_task_name[5] = "stw";
    // 遍历所有电机实例,创建任务
    if (!idx)
        return;
    for (size_t i = 0; i < idx; i++)
    {
        char stw_id_buff[2] = {0};
        __itoa(i, stw_id_buff, 10);
        strcat(stw_task_name, stw_id_buff);
        osThreadDef(stw_task_name, STWMotorTask, osPriorityNormal, 0, 256);
        stw_task_handle[i] = osThreadCreate(osThread(stw_task_name), stw_motor_instance[i]);
    }
}

void STWMotorSetRef(STW_Motor_Instance *motor, float ref)
{
    motor->motor_controller.pid_ref = ref;
}

void STWMotorSetPos_MIT(STW_Motor_Instance *motor, double target_pos)
{
    motor->motor_controller.target_pos = target_pos;
} 

void STWMotorEnable(STW_Motor_Instance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void STWMotorStop(STW_Motor_Instance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void STWMotorOuterLoop(STW_Motor_Instance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}

void STWMotorMITControl(STW_Motor_Instance *motor)
{

    float pid_measure,pid_ref,set;
    Motor_Control_Setting_s *motor_setting; // 电机控制参数
    Motor_Controller_s *motor_controller;   // 电机控制器
    STW_Motor_Measure_s *measure;           // 电机测量值

    motor_setting = &(motor->motor_settings);
    motor_controller = &motor->motor_controller;
    measure = &motor->measure;
    pid_ref = motor_controller->pid_ref;

    // pid_ref会顺次通过被启用的闭环充当数据的载体

    // 计算位置环,只有启用位置环且外层闭环为位置时会计算速度环输出
    if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP)
    {
        if (motor_setting->angle_feedback_source == OTHER_FEED)
            pid_measure = *motor_controller->other_angle_feedback_ptr;
        else
        {
            pid_measure = measure->position;
            if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
                pid_measure *= -1;
        }
        // 更新pid_ref进入下一个环
        pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
    }

    // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
    if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
    {
        if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
            pid_ref += *motor_controller->speed_feedforward_ptr;

        if (motor_setting->speed_feedback_source == OTHER_FEED)
            pid_measure = *motor_controller->other_speed_feedback_ptr;
        else // MOTOR_FEED
        {
            pid_measure = measure->velocity;
            if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
                pid_measure *= -1;
        }

        // 更新pid_ref进入下一个环
        pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
    }

    if (motor_setting->feedforward_flag & CURRENT_FEEDFORWARD)
        pid_ref += *motor_controller->current_feedforward_ptr; //增加力矩前馈

    set = pid_ref;
    if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
    {
        set *= -1;
    }

        LIMIT_MIN_MAX(set, STW_T_MIN, STW_T_MAX); 
        motor->stw_send.MIT.position_des = (0 + 12.5)*65535 / 25.0;
        motor->stw_send.MIT.velocity_des = (0 + 65) * 4095 / 130.0;
        motor->stw_send.MIT.torque_des   = ((double)set + 50)* 4095 / 100.0 ;
        motor->stw_send.MIT.Kp = 0;
        motor->stw_send.MIT.Kd = 0;
        if(motor->stop_flag == MOTOR_STOP)
      {
         motor->stw_send.MIT.torque_des = (0 + 50)* 4095 / 100.0;
      }
}

void STWMotorMITControl_POS(STW_Motor_Instance *motor)
{
        double target_pos;
        Motor_Controller_s *motor_controller;   // 电机控制器

        motor_controller = &motor->motor_controller;
        target_pos = motor_controller->target_pos;
    
 
        motor->stw_send.MIT.position_des = (target_pos + 12.5)*65535 / 25.0;
        motor->stw_send.MIT.velocity_des = (0 + 65) * 4095 / 130.0;
        motor->stw_send.MIT.torque_des   = (0 + 50)* 4095 / 100.0 ;
        motor->stw_send.MIT.Kp = ((double)test_kp) * 4095 / 500.0f;
        motor->stw_send.MIT.Kd = ((double)test_kd) * 4095 / 5.0f;
        if(motor->stop_flag == MOTOR_STOP)
      {
        motor->stw_send.MIT.Kp = 0;
        motor->stw_send.MIT.Kd = 0;
         motor->stw_send.MIT.torque_des   = (0 + 50)* 4095 / 100.0 ;
      }
}

void Set_feedforward(STW_Motor_Instance *motor,double tau)
{
   motor->motor_controller.ff_tau=tau;
}