#include "data.h"

Data_t_NED trial[MAX_TRAJ_POINTS];
uint16_t trial_size = 0;

void load_data(const char* filename)
{
    FILE *file = fopen(filename,"r");

    if(file == NULL)
    {
        printf("Cannot open %s\n", filename);
        return;
    }

    char line[120];

    // bỏ header
    if (fgets(line, sizeof(line), file) == NULL) {
        fclose(file);
        return;
    }

    while (fgets(line, sizeof(line), file) != NULL)
    {
        if (trial_size >= MAX_TRAJ_POINTS)
            break;

        Data_t_NED *p = &trial[trial_size];

        sscanf(line,"%f,%f,%f,%f,%f,%f,%f,%f,%f",
               &p->pos_Nor,
               &p->pos_Eas,
               &p->pos_Dow,
               &p->acc_Nor,
               &p->acc_Eas,
               &p->acc_Dow,
               &p->vel_Nor,
               &p->vel_Eas,
               &p->vel_Dow);

        trial_size++;
    }

    fclose(file);
}