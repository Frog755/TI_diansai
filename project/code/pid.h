#ifndef __PID_H
#define __PID_H

#include "zf_common_headfile.h"

typedef struct{
  float Kp;
  float Ki;
  float Kd;
  float Kp2;
  float Kd2;
  float p_out;
  float i_out;
  float d_out;
  float d2_out;
  float Err;
  float Last_Err;      
  float Previous_Err;
  float Output;
  float Target;
  float Measure;    
}RS_Incremental_PID;

extern RS_Incremental_PID pid_L;
extern RS_Incremental_PID pid_R;
extern RS_Incremental_PID turn_pid;   // 循迹转向（光电管误差）
extern RS_Incremental_PID yaw_pid;    // 回放转向（航向角误差）

extern RS_Incremental_PID angle_pid;

void PID_init(void);
float IncrementalPID_L(RS_Incremental_PID *pid ,int16 target_speed, int16 measured_value );
float IncrementalPID_R(RS_Incremental_PID *pid ,int16 target_speed, int16 measured_value );
float Position_PID (RS_Incremental_PID *pid , int16 error , int16 gyro_z);
int Abs(int x);
void control(void);

float angle_PID (RS_Incremental_PID *pid , int16 measure , int16 target);


#endif
