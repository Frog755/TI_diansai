#include "pid.h"

RS_Incremental_PID pid_L;
RS_Incremental_PID pid_R;
RS_Incremental_PID turn_pid;   // 寰抗杞悜
RS_Incremental_PID yaw_pid;    // 鍥炴斁杞悜

RS_Incremental_PID angle_pid;


void PID_init(void)
{
    pid_L.Kp = 40.0;    
    pid_L.Ki = 2.8;   
    pid_L.Kd = 0;   
    pid_L.Target = 0; 

    pid_R.Kp =40.0;
    pid_R.Ki = 2.8;
    pid_R.Kd = 0;
    pid_R.Target = 0;
														//45			//70
    turn_pid.Kp = 0.10;    //0.15			
    turn_pid.Kp2 = 0.30;		//0.30		//0.50
    turn_pid.Kd = 0.18;		 //0.18			//0.24
    turn_pid.Kd2 = 0.0;	
	
		angle_pid.Kp = 2.0f;
		angle_pid.Kd = 0;
}

void PID_reset_runtime(RS_Incremental_PID *pid)
{
    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;
    pid->d2_out = 0.0f;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Previous_Err = 0.0f;
    pid->Output = 0.0f;
    pid->Target = 0.0f;
    pid->Measure = 0.0f;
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


float angle_PID (RS_Incremental_PID *pid , float error)
{
  pid->Err = error;
  pid->p_out = pid->Kp * pid->Err;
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



