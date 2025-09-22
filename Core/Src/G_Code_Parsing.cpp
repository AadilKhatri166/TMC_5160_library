#include "G_Code_Parsing.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <TMC5160.h>
#include <math.h>

extern TMC5160 motorX;
extern TMC5160 motorY;
extern TMC5160 motorZ;


//#define F_CLK 16000000.0f
#define STEPS_PER_MM ((float)((1.0f * (1 << 24) * 51200.0f) / (F_CLK * 32.4f)))

int32_t mmToSteps(float mm) {
    return (int32_t)(mm * STEPS_PER_MM);
}



void parseGCodeAndMove(const char* gcode) {
    char cmd = 0;
    float x = 0.0f, y = 0.0f, f = 0.0f;
    int hasX = 0, hasY = 0, hasF = 0;

    const char* p = gcode;
    char* end;

    while (*p) {
        if (*p == 'G') {
            p++;
            cmd = (char)strtol(p, &end, 10);
            p = end;
        } else if (*p == 'X') {
            p++;
            x = strtof(p, &end);
            hasX = 1;
            p = end;
        } else if (*p == 'Y') {
            p++;
            y = strtof(p, &end);
            hasY = 1;
            p = end;
        } else if (*p == 'F') {
            p++;
            f = strtof(p, &end);
            hasF = 1;
            p = end;
        } else {
            p++;
        }
    }

    if (cmd == 1) {
        if (hasX) {
            printf("x = %f\r\n", x);
            motorX.moveTo(mmToSteps(x));
        }
        if (hasY) {
            printf("y = %f\r\n", y);
            motorY.moveTo(mmToSteps(y));
        }
        if (hasF) {
            printf("Feedrate: %.2f mm/min\r\n", f);
        }
    } else {
        printf("Unsupported G-code: %s\r\n", gcode);
    }
}




void z_axis_movement(float step_size, const char* direction){
    float current_mm = stepsToMm(motorZ.getXActual());
    printf("Z: current = %.2f mm, step size = %.2f mm, direction = %s\r\n", current_mm, step_size, direction);

    if (strncmp(direction, "up", 2) == 0){
        current_mm += step_size;
    } else if (strncmp(direction, "down", 4) == 0){
        current_mm -= step_size;
    }

    printf("Z: moving to %.2f mm -> %ld steps\r\n", current_mm, mmToSteps(current_mm));
    motorZ.moveTo(mmToSteps(current_mm));
}


void y_axis_movement(float step_size, const char* direction){
    float current_mm = stepsToMm(motorY.getXActual());
    printf("Y: current = %.2f mm, step size = %.2f mm, direction = %s\r\n", current_mm, step_size, direction);

    if (strncmp(direction, "positive_y", 10) == 0){
        current_mm += step_size;
    } else if (strncmp(direction, "negative_y", 10) == 0){
        current_mm -= step_size;
    }

    printf("Y: moving to %.2f mm -> %ld steps\r\n", current_mm, mmToSteps(current_mm));
    motorY.setMaxSpeed(50000);
    motorY.setAccelerations(5000,700,1000,1400);
    motorY.moveTo(mmToSteps(current_mm));
}

//void x_axis_movement(int step_size, const char* direction){
//	current_x_position = stepsToMm(motorX.getXActual());
//	printf("current_x_position = % d step size = %d, direction = %s\r\n", current_x_position, step_size, direction );
//	if (strncmp(direction, "positive_x", 10) == 0){
//		current_x_position += (step_size * mmToSteps(step_size) );
//		printf("positive_x steps = %ld",(step_size * mmToSteps(step_size) ));
//        motorX.setMaxSpeed(50000);
//        motorX.setAccelerations(5000,700,1000,1400);
//		motorX.moveTo(current_x_position);
//	}
//
//	else if (strncmp(direction, "negative_x", 10) == 0){
//		current_x_position -= (step_size * mmToSteps(step_size) );
//		printf("negative_x steps = %ld",-(step_size * mmToSteps(step_size)));
//        motorX.setMaxSpeed(50000);
//        motorX.setAccelerations(5000,700,1000,1400);
//		motorX.moveTo(current_x_position);
//	}
//	printf("current_X_position = %d", current_x_position );
//
//}

void x_axis_movement(float step_size, const char* direction){
    float current_mm = stepsToMm(motorX.getXActual());
    printf("X: current = %.2f mm, step size = %.2f mm, direction = %s\r\n", current_mm, step_size, direction);

    if (strncmp(direction, "positive_x", 10) == 0){
        current_mm += step_size;
    } else if (strncmp(direction, "negative_x", 10) == 0){
        current_mm -= step_size;
    }

    printf("X: moving to %.2f mm -> %ld steps\r\n", current_mm, mmToSteps(current_mm));
    motorX.setMaxSpeed(50000);
    motorX.setAccelerations(5000,700,1000,1400);
    motorX.moveTo(mmToSteps(current_mm));
}

