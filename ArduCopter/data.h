
#include <stdio.h>
#include <string.h>
#include <stdint.h>



typedef struct{
    //Position NED
    float pos_Nor;
    float pos_Eas;
    float pos_Dow;

    //Velocity NED
    float vel_Nor;
    float vel_Eas;
    float vel_Dow;


    //Accecl NED
    float acc_Nor;
    float acc_Eas;
    float acc_Dow;

}Data_t_NED;

#define MAX_TRAJ_POINTS 2000

extern Data_t_NED trial[MAX_TRAJ_POINTS];

extern uint16_t trial_size;

void load_data(const char* filename);
