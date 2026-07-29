#include "pid.h"

RS_Incremental_PID pid_L;
RS_Incremental_PID pid_R;
RS_Incremental_PID turn_pid;   // 循迹转向
RS_Incremental_PID yaw_pid;    // 回放转向

RS_Incremental_PID angle_pid;


void PID_init(void)
{
    pid_L.Kp = 6.0;    
    pid_L.Ki = 5.0;   
    pid_L.Kd = 0;   
    pid_L.Target = 0; 

    pid_R.Kp =6.0;
    pid_R.Ki = 5.0;
    pid_R.Kd = 0;
    pid_R.Target = 0;

    turn_pid.Kp = 0.1;
    turn_pid.Kp2 = 0.28;
    turn_pid.Kd = 0.12;
    turn_pid.Kd2 = 0.0;
	
		angle_pid.Kp = 0;
		angle_pid.Kd = 0;

    // 回放转向：航向角误差范围 ±180，Kp 要小很多
    yaw_pid.Kp = 1.0;
    yaw_pid.Kp2 = 0.0;
    yaw_pid.Kd = 0.0;
    yaw_pid.Kd2 = 0.0;
}

float IncrementalPID_L (RS_Incremental_PID *pid, int16 target_speed, int16 measured_value)
{
    pid->Err = target_speed - measured_value;

    pid->p_out = pid->Kp * (pid->Err - pid->Last_Err);
    pid->i_out = pid->Ki * pid->Err;

    pid->d_out = pid->Kd * (pid->Err - 2 * pid->Last_Err + pid->Previous_Err);


    pid->Output =pid->Output + (pid->p_out + pid->i_out + pid->d_out);

    if (pid->Output > 6000)
    {
        pid->Output = 6000;
    }
    if (pid->Output < -6000)
    {
        pid->Output = -6000;
    }

    pid->Previous_Err = pid->Last_Err;
    pid->Last_Err = pid->Err;

    return pid->Output;

}

float IncrementalPID_R (RS_Incremental_PID *pid, int16 target_speed, int16 measured_value)
{
    pid->Err = target_speed - measured_value;

    pid->p_out = pid->Kp * (pid->Err - pid->Last_Err);

    pid->i_out = pid->Ki * pid->Err;

    pid->d_out = pid->Kd * (pid->Err - 2 * pid->Last_Err + pid->Previous_Err);

    pid->Output = pid->Output + (pid->p_out + pid->i_out + pid->d_out);

    if (pid->Output > 6000)
    {
        pid->Output = 6000;
    }
    if (pid->Output < -6000)
    {
        pid->Output = -6000;
    }

    pid->Previous_Err = pid->Last_Err;
    pid->Last_Err = pid->Err;

    return pid->Output;
}


int Abs(int x)
{
  if(x < 0) x = -x;
  
  return x;
}

float Position_PID (RS_Incremental_PID *pid , int16 error , int16 gyro_z)
{
  pid->Err = error;
  pid->p_out = pid->Kp * pid->Err + Abs((int)(pid->Err)) * pid->Err * pid->Kp2;
  pid->d_out = pid->Kd * (pid->Err - pid->Last_Err) ;
  pid->d2_out = (pid->Kd2 * gyro_z)/100;
  pid->Output = pid->p_out + pid->d_out + pid->d2_out; 
  pid->Last_Err =  pid->Err;
  
  if (pid->Output > 6000)
    {
        pid->Output = 6000;
    }
    if (pid->Output < -6000)
    {
        pid->Output = -6000;
    }

  return pid->Output;
}


float angle_PID (RS_Incremental_PID *pid , int16 measure , int16 target)
{
  pid->Err = target - measure;
  pid->p_out = pid->Kp * pid->Err + Abs((int)(pid->Err)) * pid->Err * pid->Kp2;
  pid->d_out = pid->Kd * (pid->Err - pid->Last_Err) ;

  pid->Output = pid->p_out + pid->d_out; 
  pid->Last_Err =  pid->Err;
  
//  if (pid->Output > 6000)
//    {
//        pid->Output = 6000;
//    }
//    if (pid->Output < -6000)
//    {
//        pid->Output = -6000;
//    }

  return pid->Output;
}



