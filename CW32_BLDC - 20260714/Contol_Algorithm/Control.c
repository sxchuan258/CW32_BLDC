#include "Control.h"
#include "global.h"

extern Motor_Type Motor;

unsigned int PID_Control(unsigned int FeedBack_Value)
{
	unsigned int 				OutPut_Value;
	double 				Error;
	static double ErrorSum = 0;
	
	Error 	 		 = 20500 - FeedBack_Value*1.0;
	ErrorSum 		 = ErrorSum + Error;
	OutPut_Value = 0.001*Error + 0.0001*ErrorSum;
	
	if(OutPut_Value < 200)
	{
		OutPut_Value = 200;
	}
	else if(OutPut_Value > 2850)
	{
		OutPut_Value = 2850;
	}
	
	return OutPut_Value;
}
