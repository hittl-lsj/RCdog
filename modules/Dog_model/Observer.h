#ifndef OBSERVER_H
#define OBSERVER_H

#include "main.h"
#define DEG_TO_RAD PI/180.0f

#define THIGH_LENGTH 0.175 //大腿长度（单位：m）
#define CALF_LENGTH 0.180 //小腿长度（单位：m）
#define HIP_OFFSET 0.056 //髋外展轴到大腿俯仰轴：前后偏置（单位：m）
#define THIGH_OFFSET 0.0708 //大腿俯仰轴到膝关节轴：左右偏置（单位：m）

#define MIN_Z_HEIGHT 0.115 //趴下时的z轴高度（单位：m）,根据机械设计图纸给出,需要修改
#define MAX_Z_HEIGHT 0.25 //站立时的z轴高度（单位：m）,根据机械设计图纸给出,需要修改

#define HIP_ZERO_OFFSET 0
#define THIGH_ZERO_OFFSET 0.8895 
#define CALF_ZERO_OFFSET -2.4337

#define BODY_X_OFFSET 0.0977f
#define BODY_Y_OFFSET 0.03825f //m

#define INIT_X 0.044f


#define BODY_MASS 1.0f   //TODO：待修改
#define GRAVITY 9.81f
typedef struct 
{
    float J11;
    float J12;
    float J13;
    float J21;
    float J22;
    float J23;
    float J31;
    float J32;
    float J33;
} Jacobian_Element;

typedef struct 
{
    float L0;        //腿长（单位：m）
    float last_dL0;   //上一时刻的腿长（单位：m）
    float d_L0;      //腿长变化率（单位：m/s）
    float dd_L0;     //腿长二阶变化率（单位：m/s2） 

    float hip_angle; //髋关节角度（单位：rad）
    float last_hip_angle; //上一时刻的髋关节角度（单位：rad）
    float d_hip_angle; //髋关节角度变化率（单位：rad/s）
    float dd_hip_angle; //髋关节角度二阶变化率（单位：rad/s2）

    float thigh_angle; //大腿角度（单位：rad）
    float last_thigh_angle; //上一时刻的大腿角度（单位：rad）
    float d_thigh_angle; //大腿角度变化率（单位：rad/s）
    float dd_thigh_angle; //大腿角度二阶变化率（单位：rad/s2）

    float calf_angle;  //小腿角度（单位：rad）
    float last_calf_angle;  //上一时刻的小腿角度（单位：rad）
    float d_calf_angle;  //小腿角度变化率（单位：rad/s）
    float dd_calf_angle;  //小腿角度二阶变化率（单位：rad/s2）

    float foot_x;  //足端x坐标（单位：m）相对髋关节的位置,正前方为x轴正方向
    float foot_y;  //足端y坐标（单位：m）相对髋关节的位置,左侧为y轴正方向
    float foot_z;  //足端z坐标（单位：m）相对髋关节的位置,上方为z轴正方向

    float hip_offset_x; //髋外展轴到大腿俯仰轴：前后偏置（单位：m）
    float thigh_offset_y; //大腿俯仰轴到膝关节轴：左右偏置（单位：m）

    Jacobian_Element J;
}Leg_data;

typedef struct 
{
   float Yaw;
   float Pitch;
   float Roll;
   float d_Yaw;
   float d_Pitch;
   float d_Roll;
}Body_data;

typedef struct 
{
   float dt; //控制周期

   Body_data  body_data; //机体数据

   Leg_data Leg_lf;   //左前腿数据
   Leg_data Leg_lb;   //左后腿数据
   Leg_data Leg_rf;   //右前腿数据
   Leg_data Leg_rb;   //右后腿数据
}Dog_data;

typedef struct
{
      float hip_init_angle; //髋关节初始角度（单位：rad）
      float thigh_init_angle; //大腿关节初始角度（单位：rad）
      float calf_init_angle;  //小腿关节初始角度（单位：rad）
} Joint_init_angle;

typedef enum 
{
    LEG_LF=0,
    LEG_LB,
    LEG_RF,
    LEG_RB
}Leg_id;

void Observer_Init(void);
void Observer_Update(void);
void Observer_LegForwardKinematicsSolution(Leg_data *leg);
Dog_data *Get_Dog_Data();  
void Observer_LegJacobianSolution(Leg_data *leg);
#endif