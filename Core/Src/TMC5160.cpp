/*
 * TMC5160.cpp
 *
 *  Created on: Jul 8, 2025
 *      Author: aadil
 */
#include <TMC5160.h>
#include <TMC5160.h>
#include <cstdio>
#include <cstring>
#include "G_Code_Parsing.h"
#include "TMC5160_registers.h"
#include <cmath>
#include <algorithm>

#define bitRead(value, bit) (((value) >> (bit)) & 0x01)

//using std::min;
//#include "TMC5160_registers.h"



//extern float STEPS_PER_MM(int32_t steps);


float stepsToMm(int32_t steps){
    return (float)steps / STEPS_PER_MM;
}

//extern float stepsToMm(int32_t steps);

//float G_Code_Parsing::stepsToMm(int32_t steps);

TMC5160::TMC5160(SPI_HandleTypeDef* spi, GPIO_TypeDef* csPort, uint16_t csPin)
    : _spi(spi), _csPort(csPort), _csPin(csPin) {}

void TMC5160::csLow() {
    HAL_GPIO_WritePin(_csPort, _csPin, GPIO_PIN_RESET);
//    HAL_Delay(1);
}

void TMC5160::csHigh() {
    HAL_GPIO_WritePin(_csPort, _csPin, GPIO_PIN_SET);
//    HAL_Delay(1);
}

bool TMC5160::writeRegister(uint8_t address, uint32_t data) {
    uint8_t tx[5] = { (uint8_t)(0x80 | address),
                      (uint8_t)(data >> 24),
                      (uint8_t)(data >> 16),
                      (uint8_t)(data >> 8),
                      (uint8_t)(data) };

    csLow();
    bool success = HAL_SPI_Transmit(_spi, tx, 5, HAL_MAX_DELAY) == HAL_OK;
    csHigh();
    return success;
}

uint32_t TMC5160::readRegister(uint8_t address) {
	/*
	 * Reads the register to aquire infromation about the motor motion
	 */
    uint8_t tx[5] = { (uint8_t)(address & 0x7F), 0, 0, 0, 0 };
    uint8_t rx[5] = {0};

    csLow();
    HAL_SPI_Transmit(_spi, tx, 5, HAL_MAX_DELAY);
    csHigh();

    csLow();
    HAL_SPI_TransmitReceive(_spi, tx, rx, 5, HAL_MAX_DELAY);
    csHigh();

    return ((uint32_t)rx[1] << 24) | ((uint32_t)rx[2] << 16) |
           ((uint32_t)rx[3] << 8) | rx[4];
}

bool TMC5160::isLastReadSuccessful()
{
	return _lastRegisterReadSuccess;
}
//bool TMC5160::begin() {
//    bool ok = true;
//    ok &= writeRegister(0x0B, 50); // Sets current scaling to ~49% (for IRUN=31 → ~1.5 A)
//    ok &= writeRegister(0x01, 0x07); //reset all registers
//    ok &= writeRegister(0x6C, 0x000100C3); // IHOLD_IRUN: IHOLD=10, IRUN=31 (max. current), IHOLDDELAY=6
//    ok &= writeRegister(0x10, 0x00061F0A); // IHOLD_IRUN: IHOLD=10, IRUN=31 (max. current), IHOLDDELAY=6
//    ok &= writeRegister(0x11, 0x0000000A);  // TPOWERDOWN=10: Delay before power down in stand still
//    ok &= writeRegister(0x00, 0x00000004);  // EN_PWM_MODE=1 enables StealthChop (with default PWMCONF)
//    ok &= writeRegister(0x13, 0x000001F4); // TPWM_THRS=500 yields a switching velocity about 35000 = ca. 30RPM
//    ok &= writeRegister(0x24, 10); // A1  = 1 000 First acceleration
//    ok &= writeRegister(0x25, 500);   //  V1  = 50 000 Acceleration threshold velocity V1
//    ok &= writeRegister(0x26, 50);   // AMAX = 500 Acceleration
//    ok &= writeRegister(0x27, 2000);	// VMAX = 200 000
//    ok &= writeRegister(0x28, 7);	  // DMAX = 700 Deceleration above V1
//    ok &= writeRegister(0x2A, 14);	  // D1 = 1400 Deceleration below V1
//    ok &= writeRegister(0x2B, 1);	// VSTOP = 10 Stop velocity (Near to zero)
//    ok &= writeRegister(0x20, 0x00000000); // RAMPMODE = 0 (Target position move)
//    ok &= writeRegister(0x21, 0); 	// XACTUAL = 0
//    ok &= writeRegister(0x70, (1 << 18) | (1 << 19)); 	 // autoscale + autograd
//    return ok;
//}

bool TMC5160::begin() {
    bool ok = true;
    ok &= writeRegister(TMC5160_Reg::GLOBAL_SCALER, 50); // Sets current scaling to ~49% (for IRUN=31 → ~1.5 A)
    ok &= writeRegister(TMC5160_Reg::GSTAT, 0x07); //reset all registers
    ok &= writeRegister(TMC5160_Reg::CHOPCONF, 0x000100C3); // IHOLD_IRUN: IHOLD=10, IRUN=31 (max. current), IHOLDDELAY=6
    ok &= writeRegister(TMC5160_Reg::IHOLD_IRUN, 0x00061F0A); // IHOLD_IRUN: IHOLD=10, IRUN=31 (max. current), IHOLDDELAY=6
    ok &= writeRegister(TMC5160_Reg::TPOWERDOWN, 0x0000000A);  // TPOWERDOWN=10: Delay before power down in stand still
    ok &= writeRegister(TMC5160_Reg::GCONF, 0x00000004);  // EN_PWM_MODE=1 enables StealthChop (with default PWMCONF)
    ok &= writeRegister(TMC5160_Reg::TPWMTHRS, 0x000001F4); // TPWM_THRS=500 yields a switching velocity about 35000 = ca. 30RPM
//    ok &= writeRegister(TMC5160_Reg::A_1, 10); // A1  = 1 000 First acceleration
//    ok &= writeRegister(TMC5160_Reg::V_1, 500);   //  V1  = 50 000 Acceleration threshold velocity V1
//    ok &= writeRegister(TMC5160_Reg::AMAX, 50);   // AMAX = 500 Acceleration
//    ok &= writeRegister(TMC5160_Reg::VMAX, 2000);	// VMAX = 200 000
//    ok &= writeRegister(TMC5160_Reg::DMAX, 7);	  // DMAX = 700 Deceleration above V1
//    ok &= writeRegister(TMC5160_Reg::D_1, 14);	  // D1 = 1400 Deceleration below V1
//    ok &= writeRegister(TMC5160_Reg::VSTOP, 1);	// VSTOP = 10 Stop velocity (Near to zero)
//    ok &= writeRegister(TMC5160_Reg::RAMPMODE, 0x00000000); // RAMPMODE = 0 (Target position move)
    ok &= writeRegister(0x2D, 0);
    ok &= writeRegister(TMC5160_Reg::XACTUAL, 0); 	// XACTUAL = 0
    ok &= writeRegister(TMC5160_Reg::PWMCONF, (1 << 18) | (1 << 19)); 	 // autoscale + autograd
    return ok;
}

void TMC5160::setRampMode(TMC5160::RampMode mode)
{
	switch (mode)
	{
		case POSITIONING_MODE:
		writeRegister(TMC5160_Reg::RAMPMODE, TMC5160_Reg::POSITIONING_MODE);
		break;

		case VELOCITY_MODE:
		setMaxSpeed(0); // There is no way to know if we should move in the positive or negative direction => set speed to 0.
		writeRegister(TMC5160_Reg::RAMPMODE, TMC5160_Reg::VELOCITY_MODE_POS);
		break;

		case HOLD_MODE:
		writeRegister(TMC5160_Reg::RAMPMODE, TMC5160_Reg::HOLD_MODE);
		break;
	}

	_currentRampMode = mode;
}

uint32_t TMC5160::getCurrentPosition()
{
	int32_t uStepPos = readRegister(TMC5160_Reg::XACTUAL);

	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return NAN;
	else
		return (uint32_t)uStepPos;
}

float TMC5160::getEncoderPosition()
{
	int32_t uStepPos = readRegister(TMC5160_Reg::X_ENC);

	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return NAN;
	else
		return (float)uStepPos;
}

float TMC5160::getLatchedPosition()
{
	int32_t uStepPos = readRegister(TMC5160_Reg::XLATCH);

	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return NAN;
	else
		return (float)uStepPos;
}

float TMC5160::getLatchedEncoderPosition()
{
	int32_t uStepPos = readRegister(TMC5160_Reg::ENC_LATCH);

	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return NAN;
	else
		return (float)uStepPos;
}

uint32_t TMC5160::getTargetPosition()
{
	int32_t uStepPos = readRegister(TMC5160_Reg::XTARGET);

	if ((uint32_t)(uStepPos) == 0xFFFFFFFF)
		return NAN;
	else
		return (uint32_t)uStepPos;
}


float TMC5160::getCurrentSpeed()
{
	uint32_t data = readRegister(TMC5160_Reg::VACTUAL);

	if (data == 0xFFFFFFFF)
		return NAN;

	// Returned data is 24-bits, signed => convert to 32-bits, signed.
	if (bitRead(data, 23)) // highest bit set => negative value
		data |= 0xFF000000;

	return (float)((int32_t)data);
}

void TMC5160::setCurrentPosition(float position, bool updateEncoderPos)
{
	writeRegister(TMC5160_Reg::XACTUAL, (int32_t)(position));

	if (updateEncoderPos)
	{
		writeRegister(TMC5160_Reg::X_ENC, (int32_t)(position));
		clearEncoderDeviationFlag();
	}
}

//void TMC5160::setTargetPosition(float position)
//{
//	writeRegister(TMC5160_Reg::XTARGET, (int32_t)(position * (float)_uStepCount));
//}

void TMC5160::setMaxSpeed(float speed)
{
	writeRegister(TMC5160_Reg::VMAX, std::min<int32_t>(0x7FFFFF, fabs(speed))); // VMAX : 23 bits

	if (_currentRampMode == VELOCITY_MODE)
	{
		writeRegister(TMC5160_Reg::RAMPMODE, speed < 0.0f ? TMC5160_Reg::VELOCITY_MODE_NEG : TMC5160_Reg::VELOCITY_MODE_POS);
	}
}

void TMC5160::setRampSpeeds(float startSpeed, float stopSpeed, float transitionSpeed)
{
	writeRegister(TMC5160_Reg::VSTART, std::min<int32_t>(0x3FFFF, fabs(startSpeed))); // VSTART : 18 bits
	writeRegister(TMC5160_Reg::VSTOP, std::min<int32_t>(0x3FFFF, fabs(stopSpeed))); // VSTOP : 18 bits
	writeRegister(TMC5160_Reg::V_1, std::min<int32_t>(0xFFFFF, fabs(transitionSpeed))); // V1 : 20 bits
}

void TMC5160::setAcceleration(float maxAccel)
{
	writeRegister(TMC5160_Reg::AMAX, std::min<int32_t>(0xFFFF, fabs(maxAccel))); // AMAX, DMAX: 16 bits
	writeRegister(TMC5160_Reg::DMAX, std::min<int32_t>(0xFFFF, fabs(maxAccel)));
}

void TMC5160::setAccelerations(float maxAccel, float maxDecel, float startAccel, float finalDecel)
{
	writeRegister(TMC5160_Reg::AMAX, std::min<int32_t>(0xFFFF, fabs(maxAccel))); // AMAX, DMAX, A1, D1 : 16 bits
	writeRegister(TMC5160_Reg::DMAX, std::min<int32_t>(0xFFFF, fabs(maxDecel)));
	writeRegister(TMC5160_Reg::A_1, std::min<int32_t>(0xFFFF, fabs(startAccel)));
	writeRegister(TMC5160_Reg::D_1, std::min<int32_t>(0xFFFF, fabs(finalDecel)));
}

bool TMC5160::moveTo(int32_t position) {
    return writeRegister(0x2D, position);  // XTARGET
}

int32_t TMC5160::getXActual() {
    return (int32_t)readRegister(0x21);
}

float TMC5160::readVelocity_mm_per_s() {
    int32_t v_actual_raw = (int32_t)readRegister(TMC5160_Reg::VACTUAL);
    // Sign extend from 24 bits
    if (v_actual_raw & (1 << 23)) {
        v_actual_raw |= 0xFF000000;
    }

    float velocity_microsteps_per_sec = (v_actual_raw * F_CLK) / 16777216.0f;  // 2^24 = 16777216
    float velocity_mm_per_s = velocity_microsteps_per_sec / STEPS_PER_MM;

    return velocity_mm_per_s;
}

float TMC5160::readAcceleration_mm_per_s2() {
    uint32_t amax_raw = readRegister(TMC5160_Reg::AMAX);
    float accel_microsteps_per_s2 = (amax_raw * (F_CLK * F_CLK)) / 1.099511627776e12f;  // 2^40 = 1.0995e12
    float accel_mm_per_s2 = accel_microsteps_per_s2 / STEPS_PER_MM;

    return accel_mm_per_s2;
}

int32_t mm_per_s_to_V_steps(float mmps) {
    float microsteps_per_s = mmps * STEPS_PER_MM;
    return (int32_t)((microsteps_per_s * pow(2, 24)) / F_CLK);
}

int32_t mm_per_s2_to_A_steps(float mmps2) {
    float microsteps_per_s2 = mmps2 * STEPS_PER_MM;
    return (int32_t)((microsteps_per_s2 * pow(2, 41)) / (F_CLK * F_CLK));
}


//int32_t TMC5160::getXTarget() {
//    return (int32_t)readRegister(0x2D);
//}

void TMC5160::clearEncoderDeviationFlag()
{
	TMC5160_Reg::ENC_STATUS_Register encStatus = {0};
	encStatus.deviation_warn = true;
	writeRegister(TMC5160_Reg::ENC_STATUS, encStatus.value);
}

void TMC5160::printStatus() {
    printf("XACTUAL_Steps_ar     = %ld\r\n", (uint32_t)getCurrentPosition());
    float mm_ar = stepsToMm(getCurrentPosition());
    if (mm_ar != mm_ar)  // NaN check
        printf("XACTUAL_mm_ar    = [Invalid]\r\n");
    else
        printf("XACTUAL_mm_ar   = %.3f\r\n", mm_ar);

    printf("XACTUAL_Steps     = %ld\r\n", getXActual());
    float mm = stepsToMm(getXActual());
    if (mm != mm)  // NaN check
        printf("XACTUAL_mm_   = [Invalid]\r\n");
    else
        printf("XACTUAL_mm_   = %.3f\r\n", mm);

    printf("XTARGET     = %ld\r\n", (uint32_t)getTargetPosition());
    printf("XTARGET_mm     = %.3f\r\n", (float)stepsToMm(getTargetPosition()));
    printf("GSTAT       = 0x%08lX\r\n", readRegister(0x01));
    printf("DRV_STATUS  = 0x%08lX\r\n", readRegister(0x6F));
//    printf("IFCNT       = %ld\r\n", readRegister(0x02));
    printf("INPUT       = 0x%08lX\r\n", readRegister(0x04));
    printf("MSCNT       = 0x%08lX\r\n", readRegister(0x6A));
    printf("VACTUAL_hex     = 0x%08lX\r\n", readRegister(0x22));
    printf("VACTUAL     = %ld\r\n", (int32_t)getCurrentSpeed());
    printf("VACTUAL__MM/S     = %.3f\r\n", (float)stepsToMm(getCurrentSpeed()));

    printf("---------------------------------\r\n");
}


