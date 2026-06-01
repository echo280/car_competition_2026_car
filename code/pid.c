/*
 * ]pid.c
 *
 *  Created on: 2026年4月11日
 *      Author: 86197
 */


#include "pid.h"
#include "motor.h"
#include "encoder.h"
#include "math.h"

//电机1 pid参数
motor_pid motor_pid_1;
//电机2 pid参数
motor_pid motor_pid_2;
//电机3 pid参数
motor_pid motor_pid_3;
//电机4 pid参数
motor_pid motor_pid_4;
//角速度环 pid参数
pid1 angle_speed_pid;
// 角度环 pid参数    初始化Kp=3, Ki=0, Kd=1.5, 输出限幅=100
pid2 angle_pid={3,0,1.5,0,0,0,0,100};

// 循迹位置环 pid参数
pid2 weizhi_err={-4.2,0,-1.7,0,0,0,0,120};

// 定位位置环x方向 pid参数
pid2 dingwei_pid_x={0,0,0,0,0,0,0,0};
pid2 dingwei_pid_y={0,0,0,0,0,0,0,0};

pid2 dingwei_pid_ku_x={1,0,1,0,0,0,0,400};
pid2 dingwei_pid_ku_y={1,0,1,0,0,0,0,400};

pid2 dingwei_pid_angle={3,0,0.5,0,0,0,0,500};








float X_speed;
float Y_speed;

int show_pwm[5]={0};

//int类型的限幅函数
int xianfu_int(int date,int max)
{
    if(date>max)
        date=max;
    else if(date<-max)
        date=-max;
    return date;
}

//float类型限幅函数
float xianfu_float(float date,float max)
{
    if(date>max)
        date=max;
    else if(date<-max)
        date=-max;
    return date;
}

//绝对值函数
float my_abs(float x)
{
    if(x<=0)
    {
        x=-x;
    }

    return x;
}


//电机1 调速
void speed_c_1(int target,int encoder)
{
    //计算当前误差
    motor_pid_1.err=target-encoder;

    //误差死区，如果误差小于3就直接归零防止震荡
    if(abs(motor_pid_1.err)<3)
    {
        motor_pid_1.err=0;
    }

    //增量式PID
    motor_pid_1.out=motor_pid_1.kp*(motor_pid_1.err-motor_pid_1.last_err)+motor_pid_1.ki*motor_pid_1.err+motor_pid_1.kd*(motor_pid_1.err-2*motor_pid_1.last_err+motor_pid_1.prev_err);
    motor_pid_1.prev_err=motor_pid_1.last_err;
    motor_pid_1.last_err=motor_pid_1.err;

    //增量式累积
    motor_pid_1.pwm_out+=motor_pid_1.out;

    //输出限幅
    motor_pid_1.pwm_out=xianfu_int(motor_pid_1.pwm_out,1000);

    //最终PWM输出
    go_motor_1(motor_pid_1.pwm_out);
}
//电机2 调速 以下三个函数类似第一个
void speed_c_2(int target,int encoder)
{
    motor_pid_2.err=target-encoder;

    if(abs(motor_pid_2.err)<3)
    {
        motor_pid_2.err=0;
    }
    motor_pid_2.out=motor_pid_2.kp*(motor_pid_2.err-motor_pid_2.last_err)+motor_pid_2.ki*motor_pid_2.err+motor_pid_2.kd*(motor_pid_2.err-2*motor_pid_2.last_err+motor_pid_2.prev_err);
    motor_pid_2.prev_err=motor_pid_2.last_err;
    motor_pid_2.last_err=motor_pid_2.err;

    motor_pid_2.pwm_out+=motor_pid_2.out;
    motor_pid_2.pwm_out=xianfu_int(motor_pid_2.pwm_out,1000);

    go_motor_2(-motor_pid_2.pwm_out);
}
//电机3 调速
void speed_c_3(int target,int encoder)
{
    motor_pid_3.err=target-encoder;

    if(abs(motor_pid_3.err)<3)
    {
        motor_pid_3.err=0;
    }
    motor_pid_3.out=motor_pid_3.kp*(motor_pid_3.err-motor_pid_3.last_err)+motor_pid_3.ki*motor_pid_3.err+motor_pid_3.kd*(motor_pid_3.err-2*motor_pid_3.last_err+motor_pid_3.prev_err);
    motor_pid_3.prev_err=motor_pid_3.last_err;
    motor_pid_3.last_err=motor_pid_3.err;

    motor_pid_3.pwm_out+=motor_pid_3.out;

    motor_pid_3.pwm_out=xianfu_int(motor_pid_3.pwm_out,1000);

    go_motor_3(-motor_pid_3.pwm_out);
}
//电机4 调速
void speed_c_4(int target,int encoder)
{
    motor_pid_4.err=target-encoder;
    if(abs(motor_pid_4.err)<3)
    {
        motor_pid_4.err=0;
    }

    motor_pid_4.out=motor_pid_4.kp*(motor_pid_4.err-motor_pid_4.last_err)+motor_pid_4.ki*motor_pid_4.err+motor_pid_4.kd*(motor_pid_4.err-2*motor_pid_4.last_err+motor_pid_4.prev_err);
    motor_pid_4.prev_err=motor_pid_4.last_err;
    motor_pid_4.last_err=motor_pid_4.err;

    motor_pid_4.pwm_out+=motor_pid_4.out;

    motor_pid_4.pwm_out=xianfu_int(motor_pid_4.pwm_out,1000);

    go_motor_4(motor_pid_4.pwm_out);
}

//角速度环实现，增量式pid
float angle_speed(float target,float r_speed)
{
    //计算角度误差
    angle_speed_pid.err=target-r_speed;

    //死区设置防止震荡
    if(fabs(angle_speed_pid.err)<2)
        angle_speed_pid.err=0;

    //增量式PID
    angle_speed_pid.out=angle_speed_pid.kp*(angle_speed_pid.err-angle_speed_pid.last_err)+
                        angle_speed_pid.ki*angle_speed_pid.err+angle_speed_pid.kd*(angle_speed_pid.err-2*angle_speed_pid.last_err+angle_speed_pid.prev_err);
    //上上次误差
    angle_speed_pid.prev_err=angle_speed_pid.last_err;
    //上次误差
    angle_speed_pid.last_err=angle_speed_pid.err;
    //输出累加
    angle_speed_pid.pwm_out+=angle_speed_pid.out;
    //输出限幅
    angle_speed_pid.pwm_out=xianfu_float(angle_speed_pid.pwm_out,angle_speed_pid.xianfu);

    return angle_speed_pid.pwm_out;
}

//角度环
int angle(float target,float r_angle)
{
    //误差计算
    angle_pid.err=target-r_angle;

    //误差积分
    angle_pid.err_itg+=angle_pid.err;

    //位置式PID
    angle_pid.out=angle_pid.kp*angle_pid.err+angle_pid.ki*angle_pid.err_itg+angle_pid.kd*(angle_pid.err-angle_pid.last_err);

    //更新误差
    angle_pid.last_err=angle_pid.err;

    //积分限幅
    angle_pid.err_itg=xianfu_float(angle_pid.err_itg,1500);

    //输出限幅
    angle_pid.out=xianfu_float(angle_pid.out,300);

    //输出死区，防止抖动
    if(my_abs(angle_pid.out)<0.1)
    {
        angle_pid.out=0;
    }
    return angle_pid.out;
}


//位置环PID
int err_pid(float target,float err)
{
    //误差计算
    weizhi_err.err=target-err;

    //误差累积
    weizhi_err.err_itg+=weizhi_err.err;

    //位置式PID
    weizhi_err.out=weizhi_err.kp*weizhi_err.err+weizhi_err.ki*weizhi_err.err_itg+weizhi_err.kd*(weizhi_err.err-weizhi_err.last_err);

    //更新误差
    weizhi_err.last_err=weizhi_err.err;

    //积分限幅
    weizhi_err.err_itg=xianfu_float(weizhi_err.err_itg,1500);

    //输出限幅
    weizhi_err.out=xianfu_float(weizhi_err.out,(int)weizhi_err.xianfu);

    //返回输出
    return weizhi_err.out;
}




void PID_Init(void)
{
    /********电机PID初始化*********/
    motor_pid_1.kp = -12;
    motor_pid_1.ki = -0.6;
    motor_pid_1.kd = 0;

    motor_pid_2.kp = -1;
    motor_pid_2.ki = -1;
    motor_pid_2.kd = 0;

    motor_pid_3.kp = -1;
    motor_pid_3.ki = -1;
    motor_pid_3.kd = 0;

    motor_pid_4.kp = -12;
    motor_pid_4.ki = -0.6;
    motor_pid_4.kd = 0;



}
///**  @brief 定位PID，
//  *  @param PID结构体，期望值，当前值
//  *  @note
//  *  @retval
//  */
//void location_pid(PIDTypeDef_t *p, int tar, int now)
//{
//    float StaticDif_Err = 1.0; // 静差、积分死区
//    float StaticDif_Out = 2.0; // 输出静差

//    // 计算误差部分
//    p->Err_Now = (float)tar - (float)now;
//    // 计算误差绝对值
//    p->Err_ABS = fabsf(p->Err_Now);

//    if (p->Err_ABS < StaticDif_Err)
//    {
//        p->Err_Now = 0;
//        p->Err_Sum = 0; // 抑制积分飘移
//    }
//    else
//    {
//        p->Err_Sum += p->Err_Now; // 计算累加误差
//    }

//    /*PID计算部分*/
//    p->Output = p->Kp * p->Err_Now +                   // 比例环节
//                p->Ki * p->Err_Sum +                   // 积分环节
//                p->Kd * (p->Err_Now - p->Err_Last);    // 微分环节

//    // 输出限幅控制 //
//    if (p->Output > (float)p->Out_Max)
//        p->Output = (float)p->Out_Max;
//    else if (p->Output < (float)-p->Out_Max)
//        p->Output = (float)-p->Out_Max;

//    // 输出静差控制 //
//    if (fabs(p->Output) < StaticDif_Out)
//        p->Output = 0;

//    // 更新上次误差和输出 //
//    p->Err_Last = p->Err_Now;
//    p->Out_Last = p->Output;

//}

/**********************************************************************************/
/********************************git测试使用****************************************/
/**********************************************************************************/
// 1234567

// 测试小金睡吧睡吧12345

// 你在干什么？？？1


