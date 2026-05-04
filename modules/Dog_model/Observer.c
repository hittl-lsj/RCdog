#include "Observer.h"
#include "stw_motor.h"
#include "arm_math.h"
#include "ins_task.h"
#include "stw_motor.h"

//观测器
Dog_data Dog_status;

Dog_data *Get_Dog_Data()
{
   return &Dog_status;
}

void Observer_Init(void)
{
   // 初始化观测器
   Dog_status.dt = 0.001f; //假设控制周期为1ms
   // 初始化机体数据，全部置零
   memset(&Dog_status.body_data, 0, sizeof(Dog_status.body_data));
   memset(&Dog_status.Leg_lf, 0, sizeof(Dog_status.Leg_lf));
   memset(&Dog_status.Leg_rf, 0, sizeof(Dog_status.Leg_rf));
   memset(&Dog_status.Leg_lb, 0, sizeof(Dog_status.Leg_lb));
   memset(&Dog_status.Leg_rb, 0, sizeof(Dog_status.Leg_rb));
}


void Observer_Update(void)
{
  const INS_t *ins = Get_INS_Instance();

    // 更新观测器
    INS_t INS=*(Get_INS_Instance()); //获取IMU数据
    STW_Motor_Instance **stw_motor_instance=Get_STW_Instance(); //获取电机数据

    if (&INS == NULL || stw_motor_instance == NULL)
    {
        return;
    }

/************************************************狗身数据************************************************/
   Dog_status.body_data.Pitch = -INS.Pitch*DEG_TO_RAD;  
   Dog_status.body_data.Roll  = INS.Roll*DEG_TO_RAD;   
   Dog_status.body_data.Yaw   = INS.YawTotalAngle*DEG_TO_RAD;

   Dog_status.body_data.d_Pitch = -INS.Gyro[0];   
   Dog_status.body_data.d_Roll  = INS.Gyro[1];
   Dog_status.body_data.d_Yaw   = INS.Gyro[2];

   
/************************************************腿部数据************************************************/

//左前腿
   Dog_status.Leg_lf.hip_angle = -(stw_motor_instance[0]->measure.position-stw_motor_instance[0]->measure.first_position)+HIP_ZERO_OFFSET;//髋关节角度
   Dog_status.Leg_lf.d_hip_angle = stw_motor_instance[0]->measure.velocity;
   Dog_status.Leg_lf.thigh_angle = -(stw_motor_instance[1]->measure.position-stw_motor_instance[1]->measure.first_position)+THIGH_ZERO_OFFSET;//大腿角度
   Dog_status.Leg_lf.d_thigh_angle = stw_motor_instance[1]->measure.velocity;
   Dog_status.Leg_lf.calf_angle = -(stw_motor_instance[2]->measure.position-stw_motor_instance[2]->measure.first_position)+CALF_ZERO_OFFSET;//小腿角度
   Dog_status.Leg_lf.d_calf_angle = stw_motor_instance[2]->measure.velocity;
   
   Dog_status.Leg_lf.hip_offset_x = HIP_OFFSET;
   Dog_status.Leg_lf.thigh_offset_y = THIGH_OFFSET;
   //足端坐标解算
   Observer_LegForwardKinematicsSolution(&Dog_status.Leg_lf);
   Observer_LegJacobianSolution(&Dog_status.Leg_lf);
//右前腿
   Dog_status.Leg_rf.hip_angle = -(stw_motor_instance[3]->measure.position-stw_motor_instance[3]->measure.first_position)+HIP_ZERO_OFFSET;
   Dog_status.Leg_rf.d_hip_angle = stw_motor_instance[3]->measure.velocity;
   Dog_status.Leg_rf.thigh_angle = stw_motor_instance[4]->measure.position-stw_motor_instance[4]->measure.first_position+THIGH_ZERO_OFFSET;
   Dog_status.Leg_rf.d_thigh_angle = stw_motor_instance[4]->measure.velocity;
   Dog_status.Leg_rf.calf_angle = stw_motor_instance[5]->measure.position-stw_motor_instance[5]->measure.first_position+CALF_ZERO_OFFSET;
   Dog_status.Leg_rf.d_calf_angle = stw_motor_instance[5]->measure.velocity;

   Dog_status.Leg_rf.hip_offset_x = HIP_OFFSET;
   Dog_status.Leg_rf.thigh_offset_y = -THIGH_OFFSET;
   Observer_LegForwardKinematicsSolution(&Dog_status.Leg_rf);
   Observer_LegJacobianSolution(&Dog_status.Leg_rf);
//左后腿

   Dog_status.Leg_lb.hip_angle = stw_motor_instance[6]->measure.position-stw_motor_instance[6]->measure.first_position+HIP_ZERO_OFFSET;
   Dog_status.Leg_lb.d_hip_angle = stw_motor_instance[6]->measure.velocity;
   Dog_status.Leg_lb.thigh_angle = -(stw_motor_instance[7]->measure.position-stw_motor_instance[7]->measure.first_position)+THIGH_ZERO_OFFSET;
   Dog_status.Leg_lb.d_thigh_angle = stw_motor_instance[7]->measure.velocity;
   Dog_status.Leg_lb.calf_angle = -(stw_motor_instance[8]->measure.position-stw_motor_instance[8]->measure.first_position)+CALF_ZERO_OFFSET;
   Dog_status.Leg_lb.d_calf_angle = stw_motor_instance[8]->measure.velocity;

   Dog_status.Leg_lb.hip_offset_x = -HIP_OFFSET;
   Dog_status.Leg_lb.thigh_offset_y = THIGH_OFFSET;
   Observer_LegForwardKinematicsSolution(&Dog_status.Leg_lb);
   Observer_LegJacobianSolution(&Dog_status.Leg_lb);

//右后腿
   Dog_status.Leg_rb.hip_angle = stw_motor_instance[9]->measure.position-stw_motor_instance[9]->measure.first_position+HIP_ZERO_OFFSET;
   Dog_status.Leg_rb.d_hip_angle = stw_motor_instance[9]->measure.velocity;
   Dog_status.Leg_rb.thigh_angle = stw_motor_instance[10]->measure.position-stw_motor_instance[10]->measure.first_position+THIGH_ZERO_OFFSET;
   Dog_status.Leg_rb.d_thigh_angle = stw_motor_instance[10]->measure.velocity;
   Dog_status.Leg_rb.calf_angle = stw_motor_instance[11]->measure.position-stw_motor_instance[11]->measure.first_position+CALF_ZERO_OFFSET;
   Dog_status.Leg_rb.d_calf_angle = stw_motor_instance[11]->measure.velocity;

   Dog_status.Leg_rb.hip_offset_x = -HIP_OFFSET;
   Dog_status.Leg_rb.thigh_offset_y = -THIGH_OFFSET;
   Observer_LegForwardKinematicsSolution(&Dog_status.Leg_rb);
   Observer_LegJacobianSolution(&Dog_status.Leg_rb);

}

//腿部正运动学解算
void Observer_LegForwardKinematicsSolution(Leg_data *leg)
{
   float q1 = leg->hip_angle;
   float q2 = leg->thigh_angle;
   float q3 = leg->calf_angle;
   float a = leg->hip_offset_x;
   float b = leg->thigh_offset_y;

   leg->foot_x = a - THIGH_LENGTH*arm_sin_f32(q2) - CALF_LENGTH*arm_sin_f32(q2 + q3);
   leg->foot_y = b * arm_cos_f32(q1) + arm_sin_f32(q1)*(THIGH_LENGTH*arm_cos_f32(q2) + CALF_LENGTH*arm_cos_f32(q2 + q3));
   leg->foot_z = b * arm_sin_f32(q1) - arm_cos_f32(q1)*(THIGH_LENGTH*arm_cos_f32(q2) + CALF_LENGTH*arm_cos_f32(q2 + q3));
}

//求解雅可比矩阵
void Observer_LegJacobianSolution(Leg_data *leg)
{
    float q1 = leg->hip_angle;
    float q2 = leg->thigh_angle;
    float q3 = leg->calf_angle;

    float b  = leg->thigh_offset_y;
    float L1 = THIGH_LENGTH;
    float L2 = CALF_LENGTH;

    float s1  = arm_sin_f32(q1);
    float c1  = arm_cos_f32(q1);
    float s2  = arm_sin_f32(q2);
    float c2  = arm_cos_f32(q2);
    float s23 = arm_sin_f32(q2 + q3);
    float c23 = arm_cos_f32(q2 + q3);

    float R = L1 * c2 + L2 * c23;
    float S = L1 * s2 + L2 * s23;

    // dx/dq
    leg->J.J11 = 0.0f;
    leg->J.J12 = -R;
    leg->J.J13 = -L2 * c23;

    // dy/dq
    leg->J.J21 = -b * s1 + c1 * R;
    leg->J.J22 = -s1 * S;
    leg->J.J23 = -s1 * L2 * s23;

    // dz/dq
    leg->J.J31 =  b * c1 + s1 * R;
    leg->J.J32 =  c1 * S;
    leg->J.J33 =  c1 * L2 * s23;
}