#include "carangle.h"

#include "math.h"



float Now_x,Now_y;

extern float Yaw_now,Yaw_now_180;





float ANGLE(float t_x,float t_y,float n_x,float n_y)

{

	

	float Angle,Cos;

	float A,B; 

	float Pi =3.1415926;

	A = (Now_x-t_x)*(Now_x-t_x);

	B = (Now_y-t_y)*(Now_y-t_y);

	Cos = sqrt(A)/sqrt(A+B);	//A+B开根号算斜边

	Angle = acos(Cos)*180/Pi;//算角度

	return Angle;

}



extern int as,bs,cs,ds;

int flag_1=0;

/*

以小车为坐标原点建系，目标点在小车的第一象限	

*/

float Target_angle;

int flag_go=0;

float dis;

extern float Dis;

void Target_First(float t_x,float t_y,float n_x,float n_y)

{

	

	int right=0;

	Target_angle=ANGLE(t_x,t_y,n_x,n_y);



}





/*

以小车为坐标原点建系，目标点在小车的第二象限	

*/

void Target_Second(float t_x,float t_y,float n_x,float n_y)

{

	float Target_angle,Yaw_target;

	Target_angle=ANGLE(t_x,t_y,n_x,n_y);

	Yaw_target=Target_angle;



}





/*

以小车为坐标原点建系，目标点在小车的第三象限	

*/

void Target_Third(float t_x,float t_y,float n_x,float n_y)

{

	float Target_angle,Yaw_target;

	Target_angle=ANGLE(t_x,t_y,n_x,n_y);

	Yaw_target=180-Target_angle;



}







/*

以小车为坐标原点建系，目标点在小车的第四象限	

*/

void Target_Fourth(float t_x,float t_y,float n_x,float n_y)

{

	float Target_angle,Yaw_target;

	Target_angle=ANGLE(t_x,t_y,n_x,n_y);

	Yaw_target=180+Target_angle;



}









void go_to_target(float t_x,float t_y)

{





}





