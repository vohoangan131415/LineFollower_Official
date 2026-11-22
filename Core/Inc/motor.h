#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

#include "main.h"

/* --- C?U H?NH TIMER & DRIVER TB6612 --- */
#define MOTOR_ARR               799             // ARR c?a TIM4 t?i 15kHz
#define MOTOR_TIM_CH_L          TIM_CHANNEL_3   // PB8 (PWMA - B?nh Tr?i)
#define MOTOR_TIM_CH_R          TIM_CHANNEL_4   // PB9 (PWMB - B?nh Ph?i)

/* --- C?U H?NH CH?N GPIO TB6612 --- */
#define MOTOR_STBY_PORT         GPIOA
#define MOTOR_STBY_PIN          GPIO_PIN_8

#define MOTOR_AIN1_PORT         GPIOB
#define MOTOR_AIN1_PIN          GPIO_PIN_12
#define MOTOR_AIN2_PORT         GPIOB
#define MOTOR_AIN2_PIN          GPIO_PIN_13

#define MOTOR_BIN1_PORT         GPIOB
#define MOTOR_BIN1_PIN          GPIO_PIN_14
#define MOTOR_BIN2_PORT         GPIOB
#define MOTOR_BIN2_PIN          GPIO_PIN_15

/* --- TH?NG S? ??C TUY?N XE C? T?I 2KG --- */
#define MOTOR_DEADBAND          15.0f   // Ngu?ng Duty t?i thi?u th?ng ma s?t tinh (%)
#define MOTOR_MAX_DUTY          80.0f   // Gi?i h?n ga t?i da d? tr?nh tru?t t?i (%)

/* --- ??NH NGHIA TR?NG TH?I V?N H?NH --- */
typedef enum {
    MOTOR_STATE_COAST = 0,  // Th? tr?i t? do
    MOTOR_STATE_FORWARD,    // Quay ti?n
    MOTOR_STATE_REVERSE,    // Quay l?i
    MOTOR_STATE_BRAKE       // Kh?a c?ng (Short Brake)
} MotorWheelState_t;

typedef struct {
    float duty_L;
    float duty_R;
    MotorWheelState_t state_L;
    MotorWheelState_t state_R;
} MotorInfo_t;

/* --- H?M GIAO TI?P NGO?I --- */
/**
 * @brief Kh?i t?o PWM v? k?ch ho?t driver TB6612
 */
void Motor_Init(TIM_HandleTypeDef *htim);

/**
 * @brief ?i?u khi?n d?c l?p Duty 2 b?nh (-100.0% d?n +100.0%)
 */
void Motor_SetDuty(float duty_L, float duty_R);

/**
 * @brief H?m chuy?n bi?t cho D? Line:
 *        T? ph?n ph?i vi sai, b? v?ng ch?t Deadband cho b?nh ph?a trong cua.
 * @param base_duty: T?c d? n?n di th?ng (khuy?n d?ng 24.0f -> 28.0f)
 * @param steer:     Gi? tr? b? l?i t? c?m bi?n/PID (steer > 0: r? ph?i, steer < 0: r? tr?i)
 */
void Motor_DriveLine(float base_duty, float steer);

/**
 * @brief Phanh c?ng b?nh xe t?c th? (Short Brake) khi g?p v?ch d?ch / s? c?
 */
void Motor_Brake(void);

/**
 * @brief Th? tr?i b?nh xe t? do (Coast)
 */
void Motor_Coast(void);

/**
 * @brief L?y th?ng tin Duty v? tr?ng th?i hi?n t?i c?a 2 b?nh
 */
const MotorInfo_t* Motor_GetInfo(void);

#endif /* INC_MOTOR_H_ */