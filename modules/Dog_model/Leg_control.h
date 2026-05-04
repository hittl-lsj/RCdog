#ifndef LEG_CONTROL_H
#define LEG_CONTROL_H
#include "Observer.h"

#define JUMP_CROUCH_DEPTH    0.04f   // 下蹲加深 4cm
#define JUMP_THRUST_EXT      0.03f   // 快速伸腿 6cm（相对站立）
#define JUMP_FLIGHT_TUCK     0.03f   // 腾空收腿 3cm
#define JUMP_THRUST_Acceleration 0.001f

typedef enum
{
    DOG_STATE_IDLE,  //空闲
    DOG_STATE_STAND, //起立
    DOG_STATE_LIE,   //趴下
    DOG_STATE_WALK,  //行走
    DOG_STATE_CRAWL  //匍匐前进
}Dog_state;


typedef struct 
{
    float dt; //控制周期
    //步态参数
    int T; //周期
    float StepLength_X; //步长
    float StepLength_Y; //侧向步长
    float StepHeight;//步高
    float StandHeight; //站立高度
    float Duty; //支撑相占比
    
}Leg_controller_param;

typedef struct
{
    float hip;
    float thigh;
    float calf;

    float x;
    float y;
    float z;

    float hip_offset_sign;
    float thigh_offset_sign;
//前馈力矩
    float feed_forward_tau_hip; 
    float feed_forward_tau_thigh;
    float feed_forward_tau_calf;
} LegTarget;

typedef struct
{
    float vx;
    float vy;
    float w;
    uint8_t mid_updated;   // 本次支撑相是否已经更新过
} GaitCmdLatch;

typedef struct
{
    float x;
    float y;
} Vec2;
typedef enum {
    JUMP_PHASE_NONE = 0,
    JUMP_PHASE_CROUCH,   // 下蹲蓄力
    JUMP_PHASE_THRUST,   // 快速伸腿起跳
    JUMP_PHASE_FLIGHT,   // 腾空收腿
    JUMP_PHASE_LAND,     // 落地缓冲
    JUMP_PHASE_RECOVER   // 回到站立
} JumpPhase;
static const Vec2 hip_pos_body[4] =
{
    [LEG_LF] = { +BODY_X_OFFSET,  +BODY_Y_OFFSET  },
    [LEG_RF] = { +BODY_X_OFFSET,  -BODY_Y_OFFSET  },
    [LEG_LB] = { -BODY_X_OFFSET,  +BODY_Y_OFFSET  },
    [LEG_RB] = { -BODY_X_OFFSET,  -BODY_Y_OFFSET  },
};

void Leg_Control_Init(void);
int Leg_Control_InverseKinematics(LegTarget *target);
void Step_track(LegTarget *target, Leg_id leg_id,int current_time, int phase_offset);
void Walk_Handle(float *x, float *y, float *z,float vx_cmd,float vy_cmd,float w_cmd,Leg_id leg_id,int Period,int current_time);
void Up_Down_Handle(LegTarget *target,int dir);
void Dog_Update_State(int current_time);
Leg_controller_param *Get_Leg_Controller_Param(void);
void LegForceToTorque(Leg_data *leg,float fx, float fy, float fz,float *tau1, float *tau2, float *tau3);
void Dog_Update_Stance_Feedforward(LegTarget *lf, LegTarget *rf,
                                   LegTarget *lb, LegTarget *rb);
void jump_Handle(LegTarget *target,JumpPhase phase);
void Dog_Update_Stance_State(int current_time);
#endif