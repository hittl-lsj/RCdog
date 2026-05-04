#include "Leg_control.h"
#include "Observer.h"
#include "user_lib.h"
#include "arm_math.h"
#include "remote_control.h"

#define STAND_UP_SPEED 0.05f  //一个控制周期内起立的高度增量
#define CONTROL_FREQUENCY 1000.0f //控制频率
#define TURN_GAIN 0.15f //转向增益
Leg_controller_param leg_controller_param;
static Dog_state g_dog_state = DOG_STATE_IDLE;
static GaitCmdLatch gait_cmd[2];

float test_vx=0;
float test_vy=0;
int turn_dir=0;

static uint8_t stance_lf = 0;
static uint8_t stance_rf = 0;
static uint8_t stance_lb = 0;
static uint8_t stance_rb = 0;
static uint8_t N_stance  = 0;


Leg_controller_param *Get_Leg_Controller_Param(void)
{
    return &leg_controller_param;
}

void Leg_Control_Init(void)
{
    // 初始化腿部控制器
    leg_controller_param.dt=0.001;//控制周期s
    leg_controller_param.T=700; //步态周期ms
    leg_controller_param.Duty =0.65f; //占空比 //需要大于0.5
    leg_controller_param.StepLength_X=0.16;
    leg_controller_param.StepLength_Y=0.04;
    leg_controller_param.StandHeight=0.21;//站立高度
    leg_controller_param.StepHeight=0.09;

     for (int i = 0; i < 2; i++)
    {
        gait_cmd[i].vx = 0.0f;
        gait_cmd[i].vy = 0.0f;
        gait_cmd[i].w  = 0.0f;
        gait_cmd[i].mid_updated = 0;
    }
}

int Leg_Control_InverseKinematics(LegTarget *target)
{
    float a  = HIP_OFFSET   * target->hip_offset_sign;
    float b  = THIGH_OFFSET * target->thigh_offset_sign;
    float L1 = THIGH_LENGTH;
    float L2 = CALF_LENGTH;

    float x = target->x;
    float y = target->y;
    float z = target->z;

    float yz2 = y * y + z * z;
    float b2  = b * b;

    if (yz2 < b2) 
    {
        return -1;
    }

    float l_abs = sqrtf(yz2 - b2);

    target->hip = atan2f(l_abs * y + b * z,b * y - l_abs * z);

    float l = sinf(target->hip) * y - cosf(target->hip) * z;

    float u = x - a;
    float D = (u * u + l * l - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    D = float_constrain(D, -1.0f, 1.0f);

    float s3 = -sqrtf(fmaxf(0.0f, 1.0f - D * D));//注意要选择负分支，cos函数只返回正值，所以通过sin的符号来区分是屈膝还是伸膝，负值对应屈膝，正值对应伸膝
    target->calf = atan2f(s3, D);

    target->thigh = atan2f(a - x, l)- atan2f(L2 * s3,L1 + L2 * D);

    return 0;
}

static uint8_t Leg_Is_Stance(int current_time, int phase_offset)
{
    int t = (current_time + phase_offset) % leg_controller_param.T;
    float tau = (float)t / leg_controller_param.T;
    return (tau < leg_controller_param.Duty);
}

void Dog_Update_State(int current_time)
{
    RC_ctrl_t *rc_data = Get_Rc_data();
    Dog_data *dog_data = Get_Dog_Data();
    const float EPS = 0.02f;

    float lf_z = dog_data->Leg_lf.foot_z;
    float rf_z = dog_data->Leg_rf.foot_z;
    float lb_z = dog_data->Leg_lb.foot_z;
    float rb_z = dog_data->Leg_rb.foot_z;

    int all_lie_done =
        (lf_z >= -MIN_Z_HEIGHT - EPS) &&
        (rf_z >= -MIN_Z_HEIGHT - EPS) &&
        (lb_z >= -MIN_Z_HEIGHT - EPS) &&
        (rb_z >= -MIN_Z_HEIGHT - EPS);

    int all_stand_done =
        (lf_z <= -leg_controller_param.StandHeight + EPS) &&
        (rf_z <= -leg_controller_param.StandHeight + EPS) &&
        (lb_z <= -leg_controller_param.StandHeight + EPS) &&
        (rb_z <= -leg_controller_param.StandHeight + EPS);

    if (switch_is_down(rc_data->rc.switch_left))
    {
        if (g_dog_state == DOG_STATE_IDLE)
        {
            g_dog_state = DOG_STATE_IDLE;
        }
        else
        {
            g_dog_state = all_lie_done ? DOG_STATE_IDLE : DOG_STATE_LIE;
            g_dog_state = DOG_STATE_LIE; //记得改
        }
    }
    else if (switch_is_mid(rc_data->rc.switch_left))
    {
        if (g_dog_state == DOG_STATE_WALK)
        {
            g_dog_state = DOG_STATE_WALK;   // 先保持 WALK
            if(Leg_Is_Stance(current_time, 0) && Leg_Is_Stance(current_time, leg_controller_param.T/2)) // 四条腿都处于支撑相了
            {
                g_dog_state = DOG_STATE_STAND;
            }
        }
        else
        {
            g_dog_state = DOG_STATE_STAND;
        }
    }
    else if (switch_is_up(rc_data->rc.switch_left))
    {
        if (g_dog_state == DOG_STATE_WALK) 
        {
            g_dog_state = DOG_STATE_WALK;
        }
        else
        {
            g_dog_state = all_stand_done ? DOG_STATE_WALK : DOG_STATE_STAND;
            g_dog_state = DOG_STATE_WALK; //记得改
        }
    }

    stance_lf = Leg_Is_Stance(current_time, 0);
    stance_rf = Leg_Is_Stance(current_time, leg_controller_param.T / 2);
    stance_lb = Leg_Is_Stance(current_time, leg_controller_param.T / 2);
    stance_rb = Leg_Is_Stance(current_time, 0);

    N_stance = stance_lf + stance_rf + stance_lb + stance_rb;

}
int jump=0;
//步态规划函数
//暂时写四个模式：空闲，起立 ，趴下，正常行走，匍匐前进
void Step_track(LegTarget *target, Leg_id leg_id,int current_time, int phase_offset)
{
    RC_ctrl_t *rc_data = Get_Rc_data();
    int t = (current_time + phase_offset) % leg_controller_param.T;
    float tau = (float)t / leg_controller_param.T;
    float x0 = HIP_OFFSET   * target->hip_offset_sign;
    float y0 = THIGH_OFFSET * target->thigh_offset_sign;

    switch (g_dog_state)
    {
        case DOG_STATE_IDLE:
        {
            target->x = x0+INIT_X;
            target->y = y0;
            target->z = -MIN_Z_HEIGHT;
            break;
        }


        case DOG_STATE_STAND:
        {
            target->y = y0;
            Up_Down_Handle(target, 1);
        }
         
            break;

        case DOG_STATE_LIE:
        {
            target->y = y0;
            Up_Down_Handle(target,-1);
        }
            break;

        case DOG_STATE_WALK:
        {
            float dx, dy, z_tmp;
            float D = leg_controller_param.Duty;
            int group_id = (phase_offset == 0) ? 0 : 1;

            if (tau < D)
            {
                if (!gait_cmd[group_id].mid_updated && (tau >= 0.5f * D))
                {
                    gait_cmd[group_id].vx = rc_data->rc.rocker_l1 / 660.0f;
                    gait_cmd[group_id].vy = rc_data->rc.rocker_l_ / 660.0f;
                    gait_cmd[group_id].w  = rc_data->rc.rocker_r_ / 660.0f;
                    gait_cmd[group_id].mid_updated = 1;
                }
            }
            else
            {
                // 进入摆动相，等待下一个支撑相中点再更新,避免在摆动相中途更新导致步态不连贯
                gait_cmd[group_id].mid_updated = 0;
            }

            Walk_Handle(&dx, &dy, &z_tmp,gait_cmd[group_id].vx,gait_cmd[group_id].vy,gait_cmd[group_id].w,leg_id,leg_controller_param.T,t);

            target->x = x0 + dx;
            target->y = y0 + dy;
            target->z = z_tmp;    
            
            break;
        }
          
            
        default:
        {
            target->x = x0+INIT_X;
            target->y = y0;
            target->z = -MIN_Z_HEIGHT;
        }
            break;
    }
    //jump_Handle(target,jump);
    target->z = float_constrain(target->z, -leg_controller_param.StandHeight, -MIN_Z_HEIGHT);
    target->x = float_constrain(target->x, x0-0.1, x0+0.1);
    target->y = float_constrain(target->y, y0-0.05, y0+0.05);
}

//将腿部坐标转换到机体坐标系下
//规定了转向时候的起始位置
static Vec2 Cal_turn_track(Leg_id leg_id)
{
    Vec2 track= {0.0f, 0.0f};
    // 计算转向时的XY

    if(leg_id == LEG_LF)
    {
        // 左前腿
        track.x = -(BODY_Y_OFFSET+THIGH_OFFSET);
        track.y = BODY_X_OFFSET +HIP_OFFSET;
    }
    else if(leg_id == LEG_RB)
    {
        // 右后腿
        track.x = (BODY_Y_OFFSET+THIGH_OFFSET);
        track.y = -(BODY_X_OFFSET +HIP_OFFSET);
    }
    else if(leg_id == LEG_RF)
    {
        // 右前腿
        track.x =  -(BODY_Y_OFFSET-THIGH_OFFSET); 
        track.y = BODY_X_OFFSET-HIP_OFFSET;
    }
    else if(leg_id == LEG_LB)
    {
        // 左后腿
        track.x =  (BODY_Y_OFFSET-THIGH_OFFSET);
        track.y = -(BODY_X_OFFSET-HIP_OFFSET);
    }

    return track;
}

void Walk_Handle(float *x, float *y, float *z,float vx_cmd,float vy_cmd,float w_cmd,Leg_id leg_id,int Period,int current_time)
{
    //判断方向
    float S_x=leg_controller_param.StepLength_X;
    float S_y=leg_controller_param.StepLength_Y;
    float Lift=leg_controller_param.StepHeight;
    float D=leg_controller_param.Duty;
    D = float_constrain(D, 0.05f, 0.95f);//放置除0
    float Z0=-leg_controller_param.StandHeight;//负号

    float start_x = vx_cmd  * (S_x/2);
    float end_x = -vx_cmd  * (S_x/2);
    float start_y = vy_cmd  * (S_y/2) ;  
    float end_y = -vy_cmd  * (S_y/2) ;

    float tau = (float)current_time / Period;

    tau=float_constrain(tau,0,1);

    Vec2 leg_track = Cal_turn_track(leg_id);

    #define CMD_DEADBAND 0.03f

    if (fabsf(vx_cmd) < CMD_DEADBAND &&
    fabsf(vy_cmd) < CMD_DEADBAND &&
    fabsf(w_cmd)  > CMD_DEADBAND)
    {  
        start_x = -leg_track.x*w_cmd*TURN_GAIN;
        end_x = leg_track.x*w_cmd*TURN_GAIN;
        start_y = leg_track.y*w_cmd*TURN_GAIN;
        end_y = -leg_track.y*w_cmd*TURN_GAIN;
    }
    else
    {
        start_x = vx_cmd  * (S_x/2);
        end_x = -vx_cmd  * (S_x/2);
        start_y = vy_cmd  * (S_y/2) ;   
        end_y = -vy_cmd  * (S_y/2) ;
    }


    if(tau < D)//支撑相
    {
       float u = tau / D; //局部归一化
       *z = Z0;
       *y = start_y + (end_y - start_y) * u;
       *x = start_x + (end_x - start_x) * u;
    }
    else //摆动相
    {
        float u = (tau-D) / (1-D); //局部归一化
       *z = Z0 + Lift*(0.5-0.5*arm_cos_f32(2*PI*u));
       *y = end_y + (start_y-end_y)*(u-(1.0f / (2.0f * PI))*arm_sin_f32(u*2*PI));
       *x = end_x + (start_x-end_x)*(u-(1.0f / (2.0f * PI))*arm_sin_f32(u*2*PI));
    }

}

void Up_Down_Handle(LegTarget *target,int dir)
{
    float x0 = HIP_OFFSET   * target->hip_offset_sign;
    float speed_z = STAND_UP_SPEED;
    float min_z = -leg_controller_param.StandHeight;
    float max_z = -MIN_Z_HEIGHT;
    float min_x = x0;
    float max_x = INIT_X;
    float speed_x = STAND_UP_SPEED;
    float frequency = CONTROL_FREQUENCY; //控制频率


    if(dir == 1)
    {
        target->z -= speed_z / frequency;
        target->x -= speed_x / frequency;
    }
    else if(dir == -1)
    {
        target->z += speed_z / frequency;
        target->x += speed_x / frequency;
    }

    target->z = float_constrain(target->z, -leg_controller_param.StandHeight,-MIN_Z_HEIGHT);
    target->x = float_constrain(target->x, x0, x0+INIT_X);
}

//fx表示地面对足端的力 ,注意方向，足端需要给予一个向上的力来抵消重力，所以fz应该是正值
void LegForceToTorque(Leg_data *leg,float fx, float fy, float fz,float *tau1, float *tau2, float *tau3)
{
    *tau1 = leg->J.J11 * fx + leg->J.J21 * fy + leg->J.J31 * fz;
    *tau2 = leg->J.J12 * fx + leg->J.J22 * fy + leg->J.J32 * fz;
    *tau3 = leg->J.J13 * fx + leg->J.J23 * fy + leg->J.J33 * fz;
}

static void Dog_Clear_All_Feedforward(LegTarget *lf, LegTarget *rf, LegTarget *lb, LegTarget *rb)
{
    lf->feed_forward_tau_hip   = 0.0f;
    lf->feed_forward_tau_thigh = 0.0f;
    lf->feed_forward_tau_calf  = 0.0f;

    rf->feed_forward_tau_hip   = 0.0f;
    rf->feed_forward_tau_thigh = 0.0f;
    rf->feed_forward_tau_calf  = 0.0f;

    lb->feed_forward_tau_hip   = 0.0f;
    lb->feed_forward_tau_thigh = 0.0f;
    lb->feed_forward_tau_calf  = 0.0f;

    rb->feed_forward_tau_hip   = 0.0f;
    rb->feed_forward_tau_thigh = 0.0f;
    rb->feed_forward_tau_calf  = 0.0f;
}

static void Dog_Apply_Leg_FF(uint8_t stance, Leg_data *leg, LegTarget *target, float fz)
{
    if (!stance) return; //只有在支撑相才施加前馈

    LegForceToTorque(leg, 0.0f, 0.0f, fz,
                     &target->feed_forward_tau_hip,
                     &target->feed_forward_tau_thigh,
                     &target->feed_forward_tau_calf);
}

//根据当前的支撑腿情况计算力矩前馈
void Dog_Update_Stance_Feedforward(LegTarget *lf, LegTarget *rf, LegTarget *lb, LegTarget *rb)
{
    Dog_data *dog_data = Get_Dog_Data();

    Dog_Clear_All_Feedforward(lf, rf, lb, rb);//先清零，防止上次的前馈影响这次的计算

    if (N_stance == 0)
        return;

    float fz = BODY_MASS * GRAVITY / N_stance;

    Dog_Apply_Leg_FF(stance_lf, &dog_data->Leg_lf, lf, fz);
    Dog_Apply_Leg_FF(stance_rf, &dog_data->Leg_rf, rf, fz);
    Dog_Apply_Leg_FF(stance_lb, &dog_data->Leg_lb, lb, fz);
    Dog_Apply_Leg_FF(stance_rb, &dog_data->Leg_rb, rb, fz);
}
void jump_Handle(LegTarget *target,JumpPhase phase)
{
    float x0 = HIP_OFFSET   * target->hip_offset_sign;
    float speed_z = STAND_UP_SPEED;
    float min_z = -leg_controller_param.StandHeight;
    float max_z = -MIN_Z_HEIGHT;
    float min_x = x0;
    float max_x = INIT_X;
    float speed_x = STAND_UP_SPEED;
    float frequency = CONTROL_FREQUENCY; //控制频率
    switch (phase){
        case JUMP_PHASE_CROUCH://下蹲蓄力
        speed_z = JUMP_CROUCH_DEPTH;
        speed_x = JUMP_CROUCH_DEPTH;
            target->z += speed_z / frequency;
            target->x += speed_x / frequency;
            break;
        case JUMP_PHASE_THRUST://快速伸腿起跳
        
        speed_z = JUMP_THRUST_EXT;
        speed_x = JUMP_THRUST_EXT;
        target->z -= speed_z / frequency;
        target->x -= speed_x / frequency;
        
            break;
        case JUMP_PHASE_FLIGHT://腾空收腿
        
        speed_z = JUMP_FLIGHT_TUCK;
        speed_x = JUMP_FLIGHT_TUCK;
        target->z += speed_z / frequency;
        target->x += speed_x / frequency;
            break;
        case JUMP_PHASE_LAND://落地缓冲
            break;
        case JUMP_PHASE_RECOVER://回到站立
        speed_z = STAND_UP_SPEED;
        speed_x = STAND_UP_SPEED;
            target->z -= speed_z / frequency;
            target->x -= speed_x / frequency;
            break;
        default:
            break;
    }

    target->z = float_constrain(target->z, -leg_controller_param.StandHeight,-MIN_Z_HEIGHT);
    target->x = float_constrain(target->x, x0, x0+INIT_X);

}