#ifndef TMC5160_H
#define TMC5160_H

#include "stm32f0xx_hal.h"
#include <cstdint>
#include <cstdio>


float stepsToMm(int32_t steps);
int32_t mm_per_s_to_V_steps(float mmps);
int32_t mm_per_s2_to_A_steps(float mmps2);

class TMC5160 {
public:
    TMC5160(SPI_HandleTypeDef* spi, GPIO_TypeDef* csPort, uint16_t csPin);
    bool begin();
    bool moveTo(int32_t position);
    int32_t getXActual();
//    int32_t getXTarget();
    void printStatus();
    float readVelocity_mm_per_s();
    float readAcceleration_mm_per_s2();

protected:
//	static constexpr uint8_t WRITE_ACCESS = 0x80;	//Register write access for spi / uart communication

	bool _lastRegisterReadSuccess = false;
//	const uint32_t _fclk;

public:

	static constexpr uint8_t IC_VERSION = 0x30;

	enum RampMode { POSITIONING_MODE, VELOCITY_MODE, HOLD_MODE };

	enum DriverStatus {
		OK, // No error condition
		CP_UV, // Charge pump undervoltage
		S2VSA, // Short to supply phase A
		S2VSB, // Short to supply phase B
		S2GA, // Short to ground phase A
		S2GB, // Short to ground phase B
		OT, // Overtemperature (error)
		OTHER_ERR, // GSTAT drv_err is set but none of the above conditions is found.
		OTPW // Overtemperature pre warning
	};

//	virtual bool begin(const PowerStageParameters &powerParams, const MotorParameters &motorParams, MotorDirection stepperDirection/*=NORMAL_MOTOR_DIRECTION*/);

	/* Check if the last register read was successful. This should be checked whenever
	 a register read is used to take a decision.
	 Reasons for failure can be : data bus disconnected, transmission error (bad CRC), etc
	 This is mostly useful in UART mode.
	 */
	bool isLastReadSuccessful();

	/* Ramp mode selection :
		- Positioning mode : autonomous move to XTARGET using all A, D and V parameters.
		- Velocity mode : follows VMAX and AMAX. Call setMaxSpeed() AFTER switching to velocity mode.
		- Hold mode : Keep current velocity until a stop event occurs.
	*/
	void setRampMode(RampMode mode);

	uint32_t getCurrentPosition(); // Return the current internal position (steps)
	float getEncoderPosition(); // Return the current position according to the encoder counter (steps)
	float getLatchedPosition(); // Return the position that was latched on the last ref switch / encoder event (steps)
	float getLatchedEncoderPosition(); // Return the encoder position that was latched on the last encoder event (steps)
	uint32_t getTargetPosition(); // Get the target position (steps)
	float getCurrentSpeed(); // Return the current speed (steps / second)

//	float TMC5160::getCurrentSpeed_mm();
	void setCurrentPosition(float position, bool updateEncoderPos = false); // Set the current internal position (steps) and optionally update the encoder counter as well to keep them in sync.
	void setTargetPosition(float position); // Set the target position /!\ Set all other motion profile parameters before
	void setMaxSpeed(float speed); // Set the max speed VMAX (steps/second)
	void setRampSpeeds(float startSpeed, float stopSpeed, float transitionSpeed); // Set the ramp start speed VSTART, ramp stop speed VSTOP, acceleration transition speed V1 (steps / second). /!\ Set VSTOP >= VSTART, VSTOP >= 0.1
	void setAcceleration(float maxAccel); // Set the ramp acceleration / deceleration (steps / second^2)
	void setAccelerations(float maxAccel, float maxDecel, float startAccel, float finalDecel); // Set the ramp accelerations AMAX, DMAX, A1, D1 (steps / second^2) /!\ Do not set finalDecel to 0 even if transitionSpeed = 0
	/* Clear encoder deviation flag (deviation condition must be handled before) */
	void clearEncoderDeviationFlag();

    bool writeRegister(uint8_t address, uint32_t data);
    uint32_t readRegister(uint8_t address);
    void csLow();
    void csHigh();


    SPI_HandleTypeDef* _spi;
    GPIO_TypeDef* _csPort;
    uint16_t _csPin;

private:
	RampMode _currentRampMode;
};

#endif // TMC5160_H

