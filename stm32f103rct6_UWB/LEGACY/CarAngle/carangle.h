#ifndef __CARANGLE_H__
#define __CARANGLE_H__

float ANGLE(float t_x,float t_y,float n_x,float n_y);
void go_to_target(float t_x,float t_y);
int pid_turn(float kp,float ki,float target,float present,int pwm);
//float ANGLE(float t_x,float t_y,float n_x,float n_y);
void Target_First(float t_x,float t_y,float n_x,float n_y);
int DIS(float t_x,float t_y,float n_x,float n_y);
#endif
