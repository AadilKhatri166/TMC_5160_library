/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include <TMC5160.h>
#include "main.h"
#include <cstdio>
#include <cstring>
#include "G_Code_Parsing.h"
#include <math.h>
#include "TMC5160_registers.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#define CS_X_PORT GPIOC
#define CS_X_PIN  GPIO_PIN_0

#define CS_Y_PORT GPIOC
#define CS_Y_PIN  GPIO_PIN_1

#define CS_Z_PORT GPIOC
#define CS_Z_PIN  GPIO_PIN_3

#define RS485_DE_PIN GPIO_PIN_6
#define RS485_RE_PIN GPIO_PIN_8
#define RS485_GPIO_PORT GPIOC

#define EN_X_PORT GPIOC //driver enable x
#define EN_X_PIN  GPIO_PIN_10

#define EN_Y_PORT GPIOC //driver enable y
#define EN_Y_PIN  GPIO_PIN_11

#define EN_Z_PORT GPIOC //driver enable z
#define EN_Z_PIN  GPIO_PIN_12

#define LIM_X_PORT GPIOB // limitswitch x
#define LIM_X_PIN  GPIO_PIN_0

#define LIM_Y_PORT GPIOB // limit switch y
#define LIM_Y_PIN  GPIO_PIN_1

#define LIM_Z_PORT GPIOB // limit switch z
#define LIM_Z_PIN  GPIO_PIN_2

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

TMC5160 motorX(&hspi1, CS_X_PORT, CS_X_PIN);
TMC5160 motorY(&hspi1, CS_Y_PORT, CS_Y_PIN);
TMC5160 motorZ(&hspi1, CS_Z_PORT, CS_Z_PIN);

#define GCODE_QUEUE_SIZE 30
#define GCODE_LINE_MAX_LENGTH 24

char gcodeQueue[GCODE_QUEUE_SIZE][GCODE_LINE_MAX_LENGTH];
volatile int queueHead = 0;  // Dequeue from head
volatile int queueTail = 0;  // Enqueue at tail
volatile int gcodeInProgress = 0;  // Set to 1 when motion is ongoing



int enqueueGcode(const char* line) {
    int nextTail = (queueTail + 1) % GCODE_QUEUE_SIZE;
    if (nextTail == queueHead) {
        printf("G-code Queue Overflow!\r\n");
        return -1; // Queue full
    }

    strncpy(gcodeQueue[queueTail], line, GCODE_LINE_MAX_LENGTH - 1);
    gcodeQueue[queueTail][GCODE_LINE_MAX_LENGTH - 1] = '\0'; // Ensure null-terminated
    queueTail = nextTail;
    return 0;
}

const char* dequeueGcode() {
    if (queueHead == queueTail) {
        return NULL; // Queue empty
    }

    const char* nextLine = gcodeQueue[queueHead];
    queueHead = (queueHead + 1) % GCODE_QUEUE_SIZE;
    return nextLine;
}


/* USER CODE END 0 */

#define RX_BUFFER_SIZE 500
char commandBuffer[RX_BUFFER_SIZE];
uint8_t rxByte;
uint16_t bufIndex = 0;

float step_size = 1;

char rs485RxBuffer[RX_BUFFER_SIZE];
uint8_t rs485Byte;
uint16_t rs485Index = 0;
volatile uint8_t rs485ResponseReady = 0;


volatile uint8_t commandReady = 0;

volatile uint8_t executionPaused = 0;
volatile uint8_t executionRunning = 0;
volatile uint8_t limitswitch_avtivated = 0;
volatile uint8_t driver_enable = 0;
volatile uint8_t syringe_automatic_control = 0;

// Global flags
volatile uint8_t xLimitLatched = 0;
volatile uint8_t yLimitLatched = 0;
volatile uint8_t zLimitLatched = 0;

float flow_rate;

float syringe_flow_rate = 0.5f;   // default uL/sec

float H = 0.0f;
float W = 0.0f;
float K = 0.0f;
float Qmax = 0.0f;
float C = 0.0f;
float Vmax = 0.0f;
float Amax = 0.0f;




void setTransmitMode() {
    HAL_GPIO_WritePin(RS485_GPIO_PORT, RS485_DE_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RS485_GPIO_PORT, RS485_RE_PIN, GPIO_PIN_SET);
}

void setReceiveMode() {
    HAL_GPIO_WritePin(RS485_GPIO_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RS485_GPIO_PORT, RS485_RE_PIN, GPIO_PIN_RESET);
}

void sendToRS485(const char *msg) {
    setTransmitMode();
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET);
    setReceiveMode();
}



void handle_gui_command(const char* command) {
    printf("Received command: [%s]\r\n", command);

    if (strncmp(command, "CMD_RUN", 7) == 0) {
    	syringe_automatic_control = 1;
        executionRunning = 1;
        executionPaused = 0;
        gcodeInProgress = 0;
		sendToRS485("1 irate 0.1 ul/min\r");
        HAL_Delay(1000);
        sendToRS485("1 irun\r");

        sendToRS485("crate\r");

        printf("Starting RUN\r\n");
    }
    else if (strncmp(command, "CMD_PAUSE", 9) == 0) {
        executionPaused = 1;
        printf("Paused\r\n");
    }
    else if (strncmp(command, "CMD_RESUME", 10) == 0) {
        executionPaused = 0;
        printf("Resumed\r\n");
    }
    else if (strncmp(command, "CMD_STOP", 8) == 0) {
        executionRunning = 0;
        gcodeInProgress = 0;
        queueHead = queueTail; // Clear queue
        printf("Stopped & queue cleared\r\n");
    }
    else if (command[0] == 'G') {

    	enqueueGcode(command);
    }
    else if (command[0] == 'M') {
    	enqueueGcode(command);

    }

    else if (strncmp(command, "step size:", 10) == 0) {
            float newStepSize = atof(&command[10]);
            if (newStepSize > 0) {
                step_size = newStepSize;
                printf("Step size updated to: %f mm\r\n", step_size);
            } else {
                printf("Invalid step size received: %s\r\n", &command[10]);
            }
    }
    else if (strncmp(command, "up", 2) == 0) {
    	syringe_automatic_control = 1;
    	printf("up command received\n");
    	z_axis_movement(step_size, command);
    }
    else if (strncmp(command, "down", 4) == 0) {
    	syringe_automatic_control = 1;
    	printf("down command received");
    	z_axis_movement(step_size, command);
    }
    else if (strncmp(command, "positive_y", 10) == 0) {
    		syringe_automatic_control = 1;
        	printf("Positive Y command received\n");
        	y_axis_movement(step_size, command);
        }
    else if (strncmp(command, "negative_y", 10) == 0) {
    		syringe_automatic_control = 1;
        	printf("Negative Y command received\n");
        	y_axis_movement(step_size, command);
        }
    else if (strncmp(command, "positive_x", 10) == 0) {
    		syringe_automatic_control = 1;
        	printf("Positive X command received\n");
        	x_axis_movement(step_size, command);
        }
    else if (strncmp(command, "negative_x", 10) == 0) {
    		syringe_automatic_control = 1;
        	printf("Negative X command received\n");
        	x_axis_movement(step_size, command);
        }
    else if (strncmp(command, "home_all", 8) == 0) {
    	syringe_automatic_control = 1;
        	motorX.moveTo(mmToSteps(0));
        	motorY.moveTo(mmToSteps(0));


            printf("Machine zero set: X=0, Y=0, Z=0\r\n");

        }
    else if (strncmp(command, "set_current_position_as_zero", 28) == 0) {
    	syringe_automatic_control = 1;
    		motorX.begin();
    		motorY.begin();
    		motorZ.begin();

        }
    else if (strncmp(command, "pusher_move_forward", 19) == 0) {
    	sendToRS485("1 irate 1 ml/min\r");
    	sendToRS485("1 irun\r");
    	HAL_Delay(100);
    	sendToRS485("1 stop\r");

        }
    else if (strncmp(command, "pusher_move_back", 16) == 0) {
    	sendToRS485("1 wrate 1 ml/min\r");
    	sendToRS485("1 wrun\r");
    	HAL_Delay(100);
    	sendToRS485("1 stop\r");
        }
    else if (strncmp(command, "pusher_move_back", 16) == 0) {
    	sendToRS485("1 wrate 1 ml/min\r");
    	sendToRS485("1 wrun\r");
    	HAL_Delay(100);
    	sendToRS485("1 stop\r");
        }

    else if (strncmp(command, "move_z_lim", 10) == 0) {

    	motorZ.moveTo(mmToSteps(-10));
    	printf("trying to move z in opposite dir");
    	HAL_Delay(100);
    	zLimitLatched = 0;
    }


    else if (strncmp(command, "move_x_lim", 10) == 0) {

    	motorX.moveTo(mmToSteps(10));
    	printf("trying to move x in opposite dir");
    	HAL_Delay(100);
    	xLimitLatched = 0;
    }

    else if (strncmp(command, "move_y_lim", 10) == 0) {

    	motorY.moveTo(mmToSteps(10));
    	printf("trying to move y in opposite dir");
    	HAL_Delay(100);
    	yLimitLatched = 0;
    }


    else if (strncmp(command, "SET_PARAMS", 10) == 0) {
        // Example format: SET_PARAMS H=0.1 W=0.2 K=1.5 MAX_FLOW=2.5
    	syringe_automatic_control = 1;
        sscanf(command, "SET_PARAMS H=%f W=%f K=%f MAX_FLOW=%f", &H, &W, &K, &Qmax);
        C = H * W * K;
        if (C > 0.0f) {
            Vmax = Qmax / C;
            Amax = Vmax;
        } else {
            Vmax = 0.0f;
        }
        motorY.setMaxSpeed(mm_per_s_to_V_steps(Vmax));
        motorY.setAccelerations(mm_per_s2_to_A_steps(Amax),mm_per_s2_to_A_steps(Amax),mm_per_s2_to_A_steps(Amax),mm_per_s2_to_A_steps(Amax));
		motorX.setMaxSpeed(mm_per_s_to_V_steps(Vmax));
		motorX.setAccelerations(mm_per_s2_to_A_steps(Amax),mm_per_s2_to_A_steps(Amax),mm_per_s2_to_A_steps(Amax),mm_per_s2_to_A_steps(Amax));


        printf("[PARAM] H=%.3f W=%.3f K=%.3f Qmax=%.3f -> C=%.6f Vmax=%.3f\n", H, W, K, Qmax, C, Vmax);
    }

    else if (strncmp(command, "Begin", 5) == 0) {
    	syringe_automatic_control = 1;
    	xLimitLatched = 0;
    	yLimitLatched = 0;
    	zLimitLatched = 0;
        if (motorX.begin()) {
            printf("Successful to initialize motor X\n");
            motorX.setRampMode(TMC5160::POSITIONING_MODE);
            motorX.setMaxSpeed(mmToSteps(50000));
            motorX.setAccelerations(500,500,500,500);
            motorX.setRampSpeeds(0, 1, 0);

        }
        if (motorY.begin()) {
            printf("Successful to initialize motor Y\n");
            motorY.setRampMode(TMC5160::POSITIONING_MODE);
            motorY.setMaxSpeed(mmToSteps(50000));
            motorY.setAccelerations(500,500,500,500);
            motorY.setRampSpeeds(0, 1, 0);

        }
        if (motorZ.begin()) {
            printf("Successful to initialize motor Z\n");
            motorZ.setRampMode(TMC5160::POSITIONING_MODE);
            motorZ.setMaxSpeed(50000);
            motorZ.setAccelerations(5000,700,1000,1400);
            motorZ.setRampSpeeds(10, 10, 50000);

        }
    }

    // ---------------- Flow rate ----------------
//    else if (strncmp(command, "set_flow_rate", 13) == 0) {
//        float newRate = 0.0f;
//        sscanf(command, "set_flow_rate %f", &newRate);
//        if (newRate > 0.0f) {
//            syringe_flow_rate = newRate;
//            char cmd[64];
//            sprintf(cmd, "1 irate %.3f ml/min\r", syringe_flow_rate);
//            sendToRS485(cmd);
//            printf("Flow rate set: %.3f\r\n", syringe_flow_rate);
//        }
//    }


    else if (strncmp(command, "set_flow_rate", 13) == 0) {
        float newRate_ul_per_sec = 0.0f;  // incoming unit = uL/sec
        if (sscanf(command, "set_flow_rate %f", &newRate_ul_per_sec) == 1 && newRate_ul_per_sec > 0.0f) {
            // Convert: (uL/sec) → (mL/min)
            syringe_flow_rate = newRate_ul_per_sec;

            char cmd[64];
            sprintf(cmd, "1 wrate %.3f ml/min\r", syringe_flow_rate);
            sendToRS485(cmd);

//            printf("Flow rate set: %.3f uL/sec -> %.3f ml/min\r\n",
//                   newRate_ul_per_sec, syringe_flow_rate);
        } else {
            printf("[ERROR] Invalid flow rate command: %s\r\n", command);
        }
    }

    else if (strncmp(command, "fill_syringe", 12) == 0) {
    	syringe_automatic_control = 0;
        float volume = 0.0f;
        sendToRS485("1 cvolume\r");
        sscanf(command, "fill_syringe VOLUME=%f", &volume);

        printf("Filling syringe with %.3f mL\r\n", volume);

        char cmd[64];


        sprintf(cmd, "1 wrate %.3f ml/min\r", syringe_flow_rate);
        sendToRS485(cmd);
        HAL_Delay(50);

        // 2. Set target volume
        sprintf(cmd, "1 tvolume %.3f ml\r", volume);
        sendToRS485(cmd);
        HAL_Delay(50);

        // 3. Start withdrawal
        sendToRS485("1 wrun\r");
    }

    else if (strncmp(command, "prime_system", 12) == 0) {
    	syringe_automatic_control = 0;
        float volume = 0.0f;
        sendToRS485("1 cvolume\r");
        sscanf(command, "prime_system VOLUME=%f", &volume);

        printf("Priming system with %.3f mL \r\n", volume);

        char cmd[64];


        sprintf(cmd, "1 wrate %.3f ml/min\r", syringe_flow_rate);
        sendToRS485(cmd);
        HAL_Delay(50);

        // 2. Set target volume
        sprintf(cmd, "1 tvolume %.3f ml\r", volume);
        sendToRS485(cmd);
        HAL_Delay(50);

        // 3. Start withdrawal
        sendToRS485("1 wrun\r");
    }

    else if (strncmp(command, "start_pump", 10) == 0) {
        syringe_automatic_control = 0;

        // Reset current volume counter
        sendToRS485("1 cvolume\r");
        HAL_Delay(50);

        // Apply infusion flow rate (use global syringe_flow_rate previously set from GUI)
        char cmd[64];
        sprintf(cmd, "1 irate %.3f ml/min\r", syringe_flow_rate);
        sendToRS485(cmd);
        HAL_Delay(50);

        // Optional: unlimited run (large volume) so it won’t stop automatically
        sprintf(cmd, "1 tvolume %.3f ml\r", 9999.0f);  // set huge target
        sendToRS485(cmd);
        HAL_Delay(50);

        // Start infusion
        sendToRS485("1 irun\r");
        printf("Pump started at %.3f ml/min\r\n", syringe_flow_rate);
    }

    else if (strncmp(command, "stop_pump", 9) == 0) {
        sendToRS485("1 stop\r");   // Stop any ongoing infusion or withdrawal
        printf("Pump stopped.\r\n");
    }


    else {
        printf("Unknown command\r\n");
    }
}

float extractFlowRate(const char* response) {
    // Handle idle or corrupted response
    if (strlen(response) < 5) {
//        printf("[DEBUG] Idle or corrupted response.\n");
        return flow_rate;
    }

	const char* stp = strstr(response, "T*");
	if (stp != NULL) return 0.0f;

    const char* ptr = NULL;
    int isWithdrawal = 0;
    int keywordLen = 0;

    // Match known keywords
    if ((ptr = strstr(response, "ithdrawing at")) != NULL) {
        isWithdrawal = 1;
        keywordLen = strlen("ithdrawing at");
    }
    else if ((ptr = strstr(response, "using at")) != NULL) {
        isWithdrawal = 0;
        keywordLen = strlen("using at");
    }
    else if ((ptr = strstr(response, "nfusing at")) != NULL) {
        isWithdrawal = 0;
        keywordLen = strlen("nfusing at");
    }
    else {
        printf("[DEBUG] No matching keyword found.\n");
        return 0.0f;
    }

    // Move to start of number
    ptr += keywordLen;

    // Parse float value
    char* endptr;
    float rate = strtof(ptr, &endptr);

    // Convert unit if needed
    float finalRate = rate;
    if (endptr != NULL) {
        if (strstr(endptr, "ul/sec") != NULL) {
            finalRate = rate;
        } else if (strstr(endptr, "ml/sec") != NULL) {
            finalRate = rate*1000.0f;	// Convert ml/sec to ul/sec
        }
        else if (strstr(endptr, "ul/min") != NULL) {
            finalRate = rate / 60.0f;  // Convert ul/min to ul/sec
        }
        else if (strstr(endptr, "ml/min") != NULL) {
            finalRate = (rate*1000) / (60.0f);  // Convert ml/min to ul/sec
        }
        else if (strstr(endptr, "nl/min") != NULL) {
                    finalRate = (rate) / (60*1000);  // Convert nl/min to ul/sec
                }
        else if (strstr(endptr, "nl/sec") != NULL) {
                    finalRate = (rate/1000);  // Convert nl/sec to ul/se
                }
        else {
            printf("[DEBUG] Unknown unit after rate.\n");
        }
    }

    // Apply negative sign for withdrawal
    if (isWithdrawal) finalRate = -finalRate;

//    printf("[DEBUG] Parsed Flow Rate = %.3f ml/min\n", finalRate);
    return finalRate;
}

void controlFlowRate(float x_vel, float y_vel) {
    if (C <= 0.0f) return;

    float velocity = sqrtf(x_vel * x_vel + y_vel * y_vel);
    float targetFlowRate = C * velocity;

    // Clamp to Qmax
    if (targetFlowRate > Qmax) targetFlowRate = Qmax;

    char flowCmd[64];
    snprintf(flowCmd, sizeof(flowCmd), "1 irate %.4f ul/sec\r", targetFlowRate);
    printf("flow command = %s\n", flowCmd);
    sendToRS485(flowCmd);

    printf("[CTRL] V=%.3f mm/s -> Q=%.3f ul/sec\n", velocity, targetFlowRate);
}

void sendTelemetry(float x_pos, float y_pos, float z_pos,
                   float x_vel, float y_vel, float flow_rate,
                   float v_vector, float v_pred) {
    float q_by_v = (v_vector > 0.001f) ? (flow_rate / v_vector) : 0.0f;

    printf("$%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.6f,%.3f\r\n",
        x_pos, y_pos, z_pos,
        x_vel, y_vel, flow_rate,
        H, W, K,
        v_vector,v_pred, q_by_v);
}

//static void set_driver_enable(GPIO_TypeDef* port, uint16_t pin, GPIO_PinState enable_low_active)
//{
//    // enable_low_active == RESET means "ground the EN pin" (enable driver)
//    // enable_low_active == SET   means "release (HIGH) EN pin" (disable driver)
//    HAL_GPIO_WritePin(port, pin, enable_low_active);
//}

//static void updateDriverEnablesFromLimits(void)
//{
//    // Read limit inputs: HIGH (SET) means switch is ACTIVE → disable corresponding driver
//    GPIO_PinState lim_x = HAL_GPIO_ReadPin(LIM_X_PORT, LIM_X_PIN);
//    GPIO_PinState lim_y = HAL_GPIO_ReadPin(LIM_Y_PORT, LIM_Y_PIN);
//    GPIO_PinState lim_z = HAL_GPIO_ReadPin(LIM_Z_PORT, LIM_Z_PIN);
//
////    // ENN is active-LOW: write SET to DISABLE, RESET to ENABLE (i.e., ground)
////    set_driver_enable(EN_X_PORT, EN_X_PIN, (lim_x == GPIO_PIN_SET) ? GPIO_PIN_SET : GPIO_PIN_RESET);
////    set_driver_enable(EN_Y_PORT, EN_Y_PIN, (lim_y == GPIO_PIN_SET) ? GPIO_PIN_SET : GPIO_PIN_RESET);
////    set_driver_enable(, EN_Z_PIN, (lim_z == GPIO_PIN_SET) ? GPIO_PIN_SET : GPIO_PIN_RESET);
//    printf("lim_z = %s\r\n", (lim_z == GPIO_PIN_SET) ? "SET" : "RESET");
////    printf("lim_y = %s\r\n", (lim_y == GPIO_PIN_SET) ? "SET" : "RESET");
////    printf("lim_x = %s\r\n", (lim_x == GPIO_PIN_SET) ? "SET" : "RESET");
//
//    if(lim_z== GPIO_PIN_RESET){
//        if (motorZ.begin()) {
////            printf("z motion stop because reached limit");
//            printf("z limit\r\n");
////            motorZ.moveTo(mmToSteps(-10));
//
//        }
//    }
//
////    //	if limit switch is enable then stop the pattern, empyt the queue and stop the syringe pump
////    static uint8_t last_mask = 0xFFU;
////    uint8_t mask = ((lim_x == GPIO_PIN_SET) ? 0x01U : 0x00U)
////                 | ((lim_y == GPIO_PIN_SET) ? 0x02U : 0x00U)
////                 | ((lim_z == GPIO_PIN_SET) ? 0x04U : 0x00U);
//
//
//}



static void updateDriverEnablesFromLimits(void)
{
    GPIO_PinState lim_x = HAL_GPIO_ReadPin(LIM_X_PORT, LIM_X_PIN);
    GPIO_PinState lim_y = HAL_GPIO_ReadPin(LIM_Y_PORT, LIM_Y_PIN);
    GPIO_PinState lim_z = HAL_GPIO_ReadPin(LIM_Z_PORT, LIM_Z_PIN);

    // --- Z LIMIT ---
    if (lim_z == GPIO_PIN_RESET) {
        if (!zLimitLatched) {   // only report once
            printf("z limit\r\n");   // send to GUI
            zLimitLatched = 1;      // latch
        }
    }

    // --- X LIMIT ---
    if (lim_x == GPIO_PIN_RESET) {
        if (!xLimitLatched) {
            printf("x limit\r\n");
            xLimitLatched = 1;
        }
    }

    // --- Y LIMIT ---
    if (lim_y == GPIO_PIN_RESET) {
        if (!yLimitLatched) {
            printf("y limit\r\n");
            yLimitLatched = 1;
        }
    }
}


// Used for velocity prediction
static float x_vel_prev = 0.0f;
static float y_vel_prev = 0.0f;


#define FLOW_LOOKAHEAD_MS 10
#define DT_S (FLOW_LOOKAHEAD_MS / 1000.0f)


void controlFlowRate_PredictiveVelocityVector(float x_vel, float y_vel, float v_max) {
    float x_acc = (x_vel - x_vel_prev) / DT_S;
    float y_acc = (y_vel - y_vel_prev) / DT_S;

    float x_pred = x_vel + x_acc * DT_S;
    float y_pred = y_vel + y_acc * DT_S;

//    x_pred = fminf(fmaxf(x_pred, 0.0f), v_max);
//    y_pred = fminf(fmaxf(y_pred, 0.0f), v_max);

    float v_pred_mag = sqrtf(((x_pred) * (x_pred)) + (y_pred * y_pred));
    float Q_pred = C * v_pred_mag;
//    if (Q_pred > Qmax) Q_pred = Qmax;

    // Send command using original flow control logic
    char flowCmd[64];
    snprintf(flowCmd, sizeof(flowCmd), "1 irate %.4f ul/sec\r", Q_pred);
    sendToRS485(flowCmd);

    // Actual positions and velocities
    float x_pos = stepsToMm(motorX.getXActual());
    float y_pos = stepsToMm(motorY.getXActual());
    float z_pos = stepsToMm(motorZ.getXActual());

    float v_vector = sqrtf((x_vel) * (x_vel) + y_vel * y_vel);

    // Send original flow rate but both velocities
    sendTelemetry(x_pos, y_pos, z_pos, x_vel, y_vel, flow_rate, v_vector, v_pred_mag);

    x_vel_prev = x_vel;
    y_vel_prev = y_vel;
}




/**
 *
 * @brief  The application entry point.
 * @retval int
 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
     HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(1000);  // Let everything stabilize
  setReceiveMode();
  printf("************* Starting Motors *************\r\n");
  printf("Vmax = %f",Vmax);

    if (motorX.begin()) {
        printf("Successful to initialize motor X\n");
        motorX.setRampMode(TMC5160::POSITIONING_MODE);
        motorX.setMaxSpeed(mmToSteps(50000));
        motorX.setAccelerations(500,500,500,500);
        motorX.setRampSpeeds(0, 1, 0);

    }
    if (motorY.begin()) {
        printf("Successful to initialize motor Y\n");
        motorY.setRampMode(TMC5160::POSITIONING_MODE);
        motorY.setMaxSpeed(mmToSteps(50000));
        motorY.setAccelerations(500,500,500,500);
        motorY.setRampSpeeds(0, 1, 0);

    }
    if (motorZ.begin()) {
        printf("Successful to initialize motor Z\n");
        motorZ.setRampMode(TMC5160::POSITIONING_MODE);
        motorZ.setMaxSpeed(50000);
        motorZ.setAccelerations(5000,700,1000,1400);
        motorZ.setRampSpeeds(10, 10, 50000);

    }


	HAL_UART_Receive_IT(&huart2, &rxByte, 1);
	HAL_UART_Receive_IT(&huart1, &rs485Byte, 1);

  /* USER CODE END 2 */


  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
//	  updateDriverEnablesFromLimits();
	    // --- 1 second periodic task (driver enables) ---
	    static uint32_t lastDriverUpdateTime = 0;
	    if (HAL_GetTick() - lastDriverUpdateTime >= 1000) {
	        updateDriverEnablesFromLimits();
	        lastDriverUpdateTime = HAL_GetTick();
	    }
//	  updateDriverEnablesFromLimits();
	  /* USER CODE END WHILE */

	  static uint32_t lastCrateTime = 0;
	  if (HAL_GetTick() - lastCrateTime >= 10) {  // every 1 second
	      sendToRS485("1 crate\r");
	      lastCrateTime = HAL_GetTick();
	  }

	  if (rs485ResponseReady && syringe_automatic_control) {
	      rs485ResponseReady = 0;
	      printf("Pump Response: %s\r\n", rs485RxBuffer);
	      flow_rate = extractFlowRate(rs485RxBuffer);
	      float x_vel = motorX.readVelocity_mm_per_s();
	      float y_vel = motorY.readVelocity_mm_per_s();
	      printf("Vmax = %f\n",Vmax);
	      controlFlowRate_PredictiveVelocityVector(x_vel, y_vel, Vmax);
	  }



		if (commandReady) {
		    commandReady = 0;
//		    printf("From GUI: %s\r\n", commandBuffer);
		    handle_gui_command(commandBuffer);
		}
		// Check motion complete
		if (gcodeInProgress && motorX.getCurrentPosition() == motorX.getTargetPosition() && motorY.getCurrentPosition() == motorY.getTargetPosition())
		{
		    gcodeInProgress = 0;
		}

		// Dequeue and start next line
		if (!gcodeInProgress && executionRunning && !executionPaused) {
		    const char* line = dequeueGcode();
		    if ((line != NULL) && (line[0] == 'G')) {
//		        printf("Executing: %s\r\n", line);
		        parseGCodeAndMove(line);

		        gcodeInProgress = 1;
		    } else if ((line != NULL) && (line[0] == 'M')){
		        sendToRS485("1 stop\r");
		    }

		    else {

		        executionRunning = 0;
		    }
		}
    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart2) {
        if (rxByte == '\r' || rxByte == '\n') {
            commandBuffer[bufIndex] = '\0';
            commandReady = 1;
            bufIndex = 0;
        } else if (bufIndex < RX_BUFFER_SIZE - 1) {
            commandBuffer[bufIndex++] = rxByte;
        } else {
            bufIndex = 0;
        }

        HAL_UART_Receive_IT(&huart2, &rxByte, 1);
    }

    else if (huart == &huart1) {
//    	printf("rxsyringbyte = %c\n",rs485Byte);
        if (rs485Byte == '\r' || rs485Byte == '\n') {
            rs485RxBuffer[rs485Index] = '\0';
            rs485ResponseReady = 1;
            rs485Index = 0;
        } else if (rs485Index < RX_BUFFER_SIZE - 1) {
            rs485RxBuffer[rs485Index++] = rs485Byte;
        } else {
            rs485Index = 0;
        }

        HAL_UART_Receive_IT(&huart1, &rs485Byte, 1);
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 38400;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_6
                          |GPIO_PIN_8|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 PC3 PC6
                           PC8 PC10 PC11 PC12 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_6
                          |GPIO_PIN_8|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PF4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
#include "stm32f0xx_hal.h"

extern UART_HandleTypeDef huart2;

extern "C" int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart2, reinterpret_cast<uint8_t *>(ptr), len, HAL_MAX_DELAY);
    return len;
}
/*
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
