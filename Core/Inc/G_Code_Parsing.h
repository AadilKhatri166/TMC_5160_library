/*
 * G_Code_Parsing.h
 *
 *  Created on: Jul 10, 2025
 *      Author: aadil
 */

#ifndef INC_G_CODE_PARSING_H_
#define INC_G_CODE_PARSING_H_

#include <stdint.h>
#include <string>

//#define F_CLK 12000000.0f
#define F_CLK 16000000.0f
#define STEPS_PER_MM ((float)((1.0f * (1 << 24) * 51200.0f) / (F_CLK * 32.4f)))


int32_t mmToSteps(float mm);
//void parseGCodeAndMove(const std::string& gcode);
void parseGCodeAndMove(const char* gcode);  //

void z_axis_movement(float step_size, const char* direction);
void y_axis_movement(float step_size, const char* direction);
void x_axis_movement(float step_size, const char* direction);




#endif /* INC_G_CODE_PARSING_H_ */
