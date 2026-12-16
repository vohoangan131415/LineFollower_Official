/* USER CODE BEGIN Header */
	/**
		******************************************************************************
		* @file           : main.c
		* @brief          : Giam sat dong bo: 5 LED ADC, Sai so Error, RPM 2 banh xe
		******************************************************************************
		* @attention
		*
		* Copyright (c) 2026 STMicroelectronics.
		* All rights reserved.
		*
		******************************************************************************
		*/
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
	#include <stdio.h>
	#include <string.h>
	#include "motor.h"
	#include "rpr220.h"
	#include "hx711.h"
	#include "edge_follow.h"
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

	// Giao ti?p UART l?n MATLAB
volatile uint8_t tx_ready = 0;
char tx_buffer[128];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ============================================================================
 * Block 1: ENCODER & QUANG  UONG
 * ============================================================================ */
#define ENCODER_PPR 								11
#define GEAR_RATIO									35.5f 																							// ti so truyen
#define TOTAL_PULSES_PER_REV				(ENCODER_PPR * 4.0f * GEAR_RATIO) 									// xung tren 1 vong
#define WHEEL_D_MM									67.0f 																							// duong kinh banh xe
#define MM_PER_PULSE 								(3.141569265f * WHEEL_D_MM / TOTAL_PULSES_PER_REV)  // 1 xung th  dc bao nhi u mm
#define RPM_LDF_ALPHA 							0.45f 																							// He so loc thong thap RPM
volatile int32_t enc_acc_L = 0, enc_acc_R = 0; 	// xung cong don tung banh (each)
volatile float dist_dbg = 0.0f; 								// Quang duong hien tai (mm)
volatile float rpm_L = 0.0f; 										// Van toc banh kenh L 
volatile float rpm_R = 0.0f; 										// Van toc banh kenh R
static int16_t enc_last_L = 0, enc_last_R = 0;
static int32_t acc_prev_L = 0, acc_prev_R = 0;
static void Encoder_Reset(void)
{
	enc_acc_L = 0;
	enc_acc_R = 0;
	acc_prev_L = 0;
	acc_prev_R = 0;
	rpm_L = 0.0f;
	rpm_R = 0.0f;
	dist_dbg = 0.0f;
}
static void Encoder_Update_2ms(void) // Tich luy quang duong every 2ms
{
	int16_t cL = (int16_t)__HAL_TIM_GET_COUNTER(&htim2); // doc gia tri Kenh A
	int16_t cR = (int16_t)__HAL_TIM_GET_COUNTER(&htim3); // doc gia tri kenh B
	// 2 bien enc_last_L va enc_last_R duoc dung de tinh denta giua gia tri encoder truoc va sau
	// y nghia la: trong khoang thoi gian 2ms, xe di duoc bao nhieu mm;
	int16_t dL = (int16_t) (cL - enc_last_L); enc_last_L = cL; 
	int16_t dR = (int16_t) (cR - enc_last_R); enc_last_R = cR;
	// tich luy quang duong di duoc cua 2 banh xe
	enc_acc_L += (dL < 0) ? -dL : dL;
	enc_acc_R += (dR < 0)	? -dR : dR;
	// tinh trung binh quang duong tu tonrg cua tich luy 2 banh xe
	dist_dbg = 0.5f * (float)(enc_acc_L + enc_acc_R) * MM_PER_PULSE;
}
static void Encoder_CalcRPM_10ms(void) // Tinh toan RPM cua dong co every 10ms
{
	int32_t pL = enc_acc_L - acc_prev_L; acc_prev_L = enc_acc_L;
	int32_t pR = enc_acc_R - acc_prev_R; acc_prev_R = enc_acc_R;
	// chu ki 10ms = 1/6000 phut => nhan 6000 la ra RPM
	// 1 Vong			Xung 1 Vong 
	// 		?				xung tich luy	(every 2ms cong don vao)		
	float raw_rpm_L = ((float)pL / TOTAL_PULSES_PER_REV) * 6000.0f;
	float raw_rpm_R = ((float)pR / TOTAL_PULSES_PER_REV) * 6000.0f;
	// loc nhieu
	rpm_L += RPM_LDF_ALPHA * (raw_rpm_L - rpm_L);
	rpm_R += RPM_LDF_ALPHA * (raw_rpm_R - rpm_R);
}
static float Encoder_GetDist_mm(void)
{
	return dist_dbg; // gia tri quang duong hien tai 
}
/* ============================================================================
 * Block 2:  IEU KHIEN CHUYEN  ONG (PD BAM LINE + PI  ONG BO TOC DO + RAMP - TANG TOC)
 * ============================================================================ */
// --- Th ng so PD v ng ngo i (t nh do lech RPM l i) ---
#define KP_LINE_RPM 											0.055f
#define KD_LINE_RPM 											0.006f //0.005
#define KD_EDGE_RPM 											0.002f		 // giam Khau D khi bam mep
#define MAX_STEER_RPM 										36.0f
#define	RPM_RAMP_STEP 										0.09f    //buoc tang moi 2ms 
// --- Th ng so PI v ng trong (kh a van toc tung b nh) ---
#define MIN_WHEEL_DUTY										5.0f
#define MAX_WHEEL_DUTY										80.0f
// Banh trai
#define KV_FF_L														0.45f //Quy doi rpm sang %PWM
#define KP_VEL_L													0.04f
#define KI_VEL_L													8.7f
#define DEADBAND_L												14.8f
// Banh phai
#define KV_FF_R														0.45f
#define KP_VEL_R													0.04f
#define KI_VEL_R													8.1f
#define DEADBAND_R												15.0f
// Dong bo cheo 2 banh
#define K_SYNC														0.5f
// Bien dung de gui steer 
volatile float u_steer = 0.0f;
// Parameter Block 2: 
static uint8_t pd_tick =0;
static float pd_filt = 0.0f; // kD Loc (filter)
static int16_t pd_prev = 0;

static float ui_L = 0.0f, ui_R = 0.0f;
static float rpm_cmd = 0.0f;   						// rpm mong muon
static float duty_L = 0.0f, duty_R = 0.0f;

static void Motion_PD_Reset(int16_t e) // input la error
{
	pd_prev = e; 
	pd_filt = 0.0f; 
	pd_tick = 0;
}
static void Motion_PI_Reset(void) // reset khau I tich luy tung banh 
{
	ui_L = 0.0f; 
	ui_R = 0.0f;
}
static float Motion_PD_Steer_2ms(int16_t e, uint8_t is_edge, float kp_scale)
{
	if(++pd_tick >= 5) // Tinh v  loc khau D moi 10ms //5
	{
		pd_tick = 0;
		float d_raw = (float)(e - pd_prev) / 0.01f;
		pd_prev = e;
		pd_filt += 0.25f * (d_raw - pd_filt);
	}
	// tinh khau P, D; u la ket qua cuoi cung cua khau PD
	float kd_now = is_edge ? KD_EDGE_RPM : KD_LINE_RPM;
	float u = (kp_scale * KP_LINE_RPM * (float)(e)) + (kd_now * pd_filt);
	
	if(u > MAX_STEER_RPM) u = MAX_STEER_RPM;
	if(u < -MAX_STEER_RPM) u = -MAX_STEER_RPM;
	return u;
}
static void Motion_VelSync_PI_10ms(uint8_t drive, float steer_rpm) // steer_rpm la u tu PD
{
	if(!drive) return; 
	//rpm_cmdL toc do mong muon
	float tgt_L = rpm_cmd - steer_rpm; // toc do set cho banh Trai rpm
	float tgt_R = rpm_cmd + steer_rpm; // toc do set cho banh Phai rpm
	// KHong cho toc bo banh xe quay nguoc hay dung han khi xe bam cua gat
	if(tgt_L < 2.0f) tgt_L = 2.0f;
	if(tgt_R < 2.0f) tgt_R = 2.0f;
	if(tgt_L <= 0.1f && tgt_R <= 0.1f)
	{
		Motion_PI_Reset();
		duty_L = 0.0f;
		duty_R = 0.0f;
		return;
	}
	// set thoi gian lay mau; 
	const float dt = 0.010f;
	// 1. Tinh sai so tung banh & dong bo cheo
	float err_L = tgt_L - rpm_L;
	float err_R = tgt_R - rpm_R;
	float u_sync = K_SYNC * (err_L - err_R);
	// 2. Feed Forward van toc cho tung banh
	float ff_L = (tgt_L > 0.5f) ? (DEADBAND_L + KV_FF_L  * tgt_L) : 0.0f;
	float ff_R = (tgt_R > 0.5f) ? (DEADBAND_R + KV_FF_R  * tgt_R) : 0.0f;
	// Output 
	float out_L = ff_L + (KP_VEL_L * err_L) + ui_L + u_sync;
	float out_R = ff_R + (KP_VEL_R * err_R) + ui_R - u_sync;
	// Update I va clamping
	if(!((out_L >= MAX_WHEEL_DUTY && err_L > 0.0f)|| (out_L <= MIN_WHEEL_DUTY && err_L < 0.0f)))
	{
		ui_L += KI_VEL_L * err_L * dt;
		if(ui_L > 35.0f) ui_L = 35.0f;
		if(ui_L < -35.0f) ui_L = -35.0f;
	}
	if(!((out_R >= MAX_WHEEL_DUTY && err_R > 0.0f) || (out_R <= MIN_WHEEL_DUTY && err_R < 0.0f)))
    {
        ui_R += KI_VEL_R * err_R * dt;
        if (ui_R >  35.0f) ui_R =  35.0f;
        if (ui_R < -35.0f) ui_R = -35.0f;
    }
		float dL = ff_L + (KP_VEL_L * err_L) + ui_L + u_sync;
		float dR = ff_R + (KP_VEL_R * err_R) + ui_R - u_sync;
		
		if (dL < MIN_WHEEL_DUTY) dL = MIN_WHEEL_DUTY;
    if (dL > MAX_WHEEL_DUTY) dL = MAX_WHEEL_DUTY;
    if (dR < MIN_WHEEL_DUTY) dR = MIN_WHEEL_DUTY;
    if (dR > MAX_WHEEL_DUTY) dR = MAX_WHEEL_DUTY;
	
		duty_L = dL;
    duty_R = dR;
}
static void Motion_RampAndDrive_2ms(uint8_t drive, float rpm_target, float steer_rpm)
{
    if (drive)
    {
        if (rpm_cmd < rpm_target)
        {
            rpm_cmd += RPM_RAMP_STEP;
            if (rpm_cmd > rpm_target) rpm_cmd = rpm_target;
        }
        else if (rpm_cmd > rpm_target)
        {
            rpm_cmd -= RPM_RAMP_STEP;
            if (rpm_cmd < rpm_target) rpm_cmd = rpm_target;
        }

        u_steer = steer_rpm;
        Motor_SetDuty(duty_L, duty_R);
    }
    else
    {
        rpm_cmd = 0.0f;
        duty_L  = 0.0f;
        duty_R  = 0.0f;
        u_steer = 0.0f;
        Motion_PI_Reset();
        Motor_Brake();
    }
		
}

/* ============================================================================
 * KH?I 4: C N KH?I LU?NG (HX711 - 100ms)
 * ============================================================================ */
#define WEIGHT_POLL_MS          100      // Chu k? d?c HX711 (10 Hz)
#define WEIGHT_SETTLE_MS        1200     // Th?i gian ch? tay bu ng & loadcell h?t rung (ms)
#define WEIGHT_RETRY_MS         300      // Gia h?n th m n?u m?u roi ngo i 2 d?i ph n lo?i

#define WEIGHT_TRIG_G           500.0f   // Ngu?ng ph t hi?n c  v?t d?t l n c n
#define WEIGHT_ABORT_G          300.0f   // Ngu?ng h?y n?u nh?c v?t ra l c dang ch? ?n d?nh
#define WEIGHT_UNLOCK_G         200.0f   // Ngu?ng m? kh a khi nh?c h ng ra kh?i c n

#define WEIGHT_1KG_MIN_G        800.0f
#define WEIGHT_1KG_MAX_G        1350.0f
#define WEIGHT_2KG_MIN_G        1650.0f
#define WEIGHT_2KG_MAX_G        2400.0f

typedef enum {
    WEIGHT_STATE_IDLE = 0,     // B n c n tr?ng
    WEIGHT_STATE_SETTLING,     //  ang ch? tay ngu?i bu ng ra ?n d?nh
    WEIGHT_STATE_LOCKED        //    kh a c?ng lo?i h ng (1kg / 2kg)
} WeightState_t;

typedef enum {
    PACKAGE_NONE = 0,
    PACKAGE_1KG  = 1,
    PACKAGE_2KG  = 2
} PackageType_t;

// Bi?n chia s? ra ngo i (Kh?i 3 & Kh?i 5 d?c)
volatile WeightState_t weight_state     = WEIGHT_STATE_IDLE;
volatile PackageType_t detected_package = PACKAGE_NONE;
volatile uint8_t       is_weight_locked = 0;
volatile float         current_weight_g = 0.0f;

// Bi?n n?i b? c?a Kh?i 4
static float    locked_weight_g   = 0.0f;
static uint32_t settle_start_tick = 0;
static uint32_t last_hx711_tick   = 0;

static void Weight_ProcessLogic(float raw_weight)
{
    switch (weight_state)
    {
        case WEIGHT_STATE_IDLE:
            is_weight_locked = 0;
            detected_package = PACKAGE_NONE;
            locked_weight_g  = 0.0f;

            if (raw_weight > WEIGHT_TRIG_G)
            {
                settle_start_tick = HAL_GetTick();
                weight_state = WEIGHT_STATE_SETTLING;
            }
            break;

        case WEIGHT_STATE_SETTLING:
            if (raw_weight < WEIGHT_ABORT_G)
            {
                weight_state = WEIGHT_STATE_IDLE;
                break;
            }

            if (HAL_GetTick() - settle_start_tick >= WEIGHT_SETTLE_MS)
            {
                if (raw_weight >= WEIGHT_1KG_MIN_G && raw_weight <= WEIGHT_1KG_MAX_G)
                {
                    locked_weight_g  = 1000.0f;
                    detected_package = PACKAGE_1KG;
                    is_weight_locked = 1;
                    weight_state     = WEIGHT_STATE_LOCKED;
                }
                else if (raw_weight >= WEIGHT_2KG_MIN_G && raw_weight <= WEIGHT_2KG_MAX_G)
                {
                    locked_weight_g  = 2000.0f;
                    detected_package = PACKAGE_2KG;
                    is_weight_locked = 1;
                    weight_state     = WEIGHT_STATE_LOCKED;
                }
                else
                {
                    // Roi v o v ng l?ng (vd 1.4kg ho?c nhi?u) -> gia h?n th m 300ms c n l?i
                    settle_start_tick = HAL_GetTick() - (WEIGHT_SETTLE_MS - WEIGHT_RETRY_MS);
                }
            }
            break;

        case WEIGHT_STATE_LOCKED:
            if (raw_weight < WEIGHT_UNLOCK_G)
            {
                weight_state = WEIGHT_STATE_IDLE;
            }
            break;
    }
}

//static void Weight_Step_100ms(void)
//{
//    if (HAL_GetTick() - last_hx711_tick < WEIGHT_POLL_MS) return;
//    last_hx711_tick = HAL_GetTick();

//    if (HX711_IsReady())
//    {
//        float raw_val = HX711_GetGram(1);
//        Weight_ProcessLogic(raw_val);
//        current_weight_g = is_weight_locked ? locked_weight_g : raw_val;
//    }
//}
#define TARE_SAMPLES  5   // 5 mẫu x 100ms = 0.5 giây

static float   weight_zero_g = 0.0f;
static float   tare_sum      = 0.0f;
static uint8_t tare_cnt      = 0;
static uint8_t tare_done     = 0;

static void Weight_Step_100ms(uint8_t enable)
{
    if (!enable) return;

    if (HAL_GetTick() - last_hx711_tick < WEIGHT_POLL_MS) return;
    last_hx711_tick = HAL_GetTick();

    if (!HX711_IsReady()) return; // Lỏng dây / chưa có dữ liệu -> thoát ngay, không treo

    float raw_no_tare = HX711_GetGram(1);

    // Tự trừ bì 5 mẫu đầu khi vừa dừng tại trạm cân
    if (!tare_done)
    {
        tare_sum += raw_no_tare;
        if (++tare_cnt >= TARE_SAMPLES)
        {
            weight_zero_g = tare_sum / (float)TARE_SAMPLES;
            tare_done     = 1;
        }
        current_weight_g = 0.0f;
        return;
    }

    float raw_val = raw_no_tare - weight_zero_g;
    Weight_ProcessLogic(raw_val);
    current_weight_g = is_weight_locked ? locked_weight_g : raw_val;
}
/* ============================================================================
 * KH?I 3: NHI?M V? & V NG CUA (STATE MACHINE + FEEDFORWARD)
 * ============================================================================ */
// --- T?c d? m?c ti u theo t?ng khu v?c (RPM) ---
#define BASE_RPM                80.0f    // T?c d? du?ng th?ng (ch?nh l n/xu?ng t?i d y)
#define CURVE_RPM              	60.0f    // T?c d? v o Cua 1 & Cua 2
#define EDGE_RPM                60.0f    // T?c d? b m m p ng  ba
#define CRAWL_RPM               40.4f    // T?c d? b  d?ng tr?m c n / v? d ch

// --- Ngu?ng c?m bi?n & M?c qu ng du?ng (mm) ---
#define WHITE_THRESH            200      // C? 5 m?t < ngu?ng = h?t line
#define LOAD_SLOW_MM            1750.0f  // B?t d?u gi?m t?c tru?c tr?m c n //1900
#define LOAD_ARM_MM             1880.0f  // M?c k ch ho?t d?ng tr?m c n //1980
#define LOAD_STOP_MM            50.0f    //  i th m sau khi qua m?c tr?m c n

#define FORK_MIN_MM             2040.0f  // Ch? qu t ng  ba sau m?c n y (t nh t? tr?m c n)
#define FORK_N_BLACK            3        // S? m?t den t?i thi?u d? nh?n di?n ng  ba
#define FORK_CNT                3        // S? lu?t ng?t li n ti?p (3 x 2ms) l?c nhi?u
#define FORK_FORCE_MM           99999.0f // M?c  p b?t b m m p d? ph ng
#define EDGE_OFF_MM             2265.0f  // T?t b m m p, quay l?i b m t m

#define CURVE1_START_MM        	380.0f   // B?t d?u Cua 1 (t nh t? tr?m c n)
#define CURVE1_END_MM           1940.0f  // K?t th c Cua 1 tru?c ng  ba
#define CURVE2_START_MM         2275.0f  // B?t d?u Cua 2
#define CURVE2_END_MM           3300.0f  // K?t th c Cua 2, ra du?ng th?ng v? d ch
//#define CURVE1_FF_RPM           6.9f     // Feedforward l i cho Cua 1
//#define CURVE2_FF_RPM           7.8f     // Feedforward l i cho Cua 2
// --- Feedforward Cua 1 & Cua 2 tách riêng theo tải ---
#define CURVE1_FF_1KG_RPM      	13.5f   // Giữ nguyên mức 1kg đang chạy ổn 							//6.9 //11.5
#define CURVE1_FF_2KG_RPM       14.0f    // Tăng nhẹ cho tải 2kg (thử 7.8 -> 8.5)				//8.0 //11.5

#define CURVE2_FF_1KG_RPM       12.5f    // Giữ nguyên mức 1kg đang chạy ổn							//7.8
#define CURVE2_FF_2KG_RPM       12.5f    // Tăng nhẹ cho tải 2kg (thử 8.5 -> 9.5)				//8.4

#define END_SLOW_MM             4200.0f  // B?t d?u gi?m t?c v? d ch
#define END_ARM_MM              4300.0f  // B?t d?u cho ph p ph t hi?n h?t line
#define END_STOP_MM             145.0f    //  i th m sau khi h?t line d? d?ng g?n
#define END_PAUSE_TICKS     75      // 75 x 2ms = 150ms phanh đứng trước khi lùi
#define END_BACK_DUTY       -18.0f  // %PWM lùi chậm (đủ thắng ma sát tải 2kg, chỉnh 22-30 tùy thực tế)
#define END_BACK_MAX_MM     150.0f  // Quãng đường lùi tối đa an toàn nếu lỡ không gặp đen (mm)
#define END_BACK_OFFSET_MM   34.0f   // Đoạn encoder nhỏ lùi thêm sau khi chạm mép đen (mm)

#define CALIB_WIGGLE_DUTY       30.0f   // %PWM lắc qua lại (chỉnh 20-26 tùy độ trơn mặt sân)
#define CALIB_WIGGLE_TICKS      500     // 200 x 2ms = 400ms đổi chiều 1 lần
typedef enum {
    ST_RUN_TO_LOAD = 0,   // 0: Ch?y d?n tr?m c n
    ST_BLIND_LOAD,        // 1:  i th m d? t m b n c n n?m d ng v?ch
    ST_WAIT_LOAD,         // 2: D?ng ch? d?t t?i & kh a kh?i lu?ng
    ST_RUN_TO_END,        // 3: B m line +  m cua + r? nh nh v? d ch
    //ST_BLIND_END, 
		ST_END_PAUSE,         // 4: Phanh nghỉ 150ms khi vừa thấy toàn trắng
    ST_END_REV_FIND,      // 5: Lùi chậm tìm lại mép vạch đen
    ST_END_REV_OFFSET,    // 6: Lùi thêm 1 đoạn encoder nhỏ rồi dừng hẳn	// 4: Kh a th?ng l i, di th m d?n d?u m t
    ST_DONE,               // 5: D?ng h?n
		ST_WAIT_START = 8                   // Chờ bấm START ('G') từ MATLAB
} MissionState_t;

// Bi?n tr?ng th i chia s? ra ngo i (Telemetry & Calib)
volatile MissionState_t mission = ST_RUN_TO_LOAD;
volatile uint16_t adc_sensor[NUM_SENSORS];
volatile uint16_t sensor_norm[NUM_SENSORS];
volatile int16_t  line_pos_error  = 0;
volatile uint8_t  calib_completed = 0;
volatile uint8_t  edge_active     = 0;
volatile uint8_t  in_curve        = 0;

// Bi?n n?i b? c?a Kh?i 3
static uint8_t edge_latched = 0, cnt_fork = 0;
static float   d_latch = 0.0f;

static uint8_t Mission_IsAllWhite(void)
{
    for (uint8_t i = 0; i < NUM_SENSORS; i++)
        if (sensor_norm[i] >= WHITE_THRESH) return 0;
    return 1;
}
//#define MARK_BLACK_THRESH   300     // Ngưỡng nhận vạch đen (đồng bộ với cảm biến của bạn)
#define MARK_MIN_SENSORS    4       // Ít nhất 4/5 mắt cùng thấy đen = vạch dừng ngang

static uint8_t Mission_IsBlackMark(void)
{
    uint8_t cnt = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++)
    {
        if (sensor_norm[i] >= EDGE_THRESH) cnt++;
    }
    return (cnt >= MARK_MIN_SENSORS);
}
static void Mission_UpdateCurveAndRamp(float s_from_load, uint8_t drive,
                                       float *rpm_target, float *steer_rpm)
{
    // 1. X c d?nh v ng cua (kh ng bao gi? ch?ng ch o v?i b m m p)
    if (mission == ST_RUN_TO_END && !edge_active &&
        ((s_from_load >= CURVE1_START_MM && s_from_load <= CURVE1_END_MM) ||
         (s_from_load >= CURVE2_START_MM && s_from_load <= CURVE2_END_MM)))
    {
        in_curve = 1;
    }
    else
    {
        in_curve = 0;
    }

    // 2. T nh Feedforward l i theo v ng cua
		// 2. Tính Feedforward lái theo vùng cua & khối lượng tải
    float ff_c1 = (detected_package == PACKAGE_2KG) ? CURVE1_FF_2KG_RPM : CURVE1_FF_1KG_RPM;
    float ff_c2 = (detected_package == PACKAGE_2KG) ? CURVE2_FF_2KG_RPM : CURVE2_FF_1KG_RPM;

    float ff_zone = 0.0f;
    if (s_from_load >= CURVE2_START_MM)
    {
        if (sensor_norm[0] > 300 || sensor_norm[1] > 300)      ff_zone =  ff_c2;
        else if (sensor_norm[3] > 300 || sensor_norm[4] > 300) ff_zone = -ff_c2;
        else                                                   ff_zone =  0.0f;
    }
		else
				{
						// Cua 1: thấy mắt lệch > 300 mới bơm lực theo đúng chiều lệch
						if (sensor_norm[0] > 400 || sensor_norm[1] > 400)      ff_zone =  ff_c1;
						else if (sensor_norm[3] > 400 || sensor_norm[4] > 400) ff_zone = 	0;
						else                                                   ff_zone =  0.75f * ff_c1; // Giữ sẵn 50% lực ôm cua khi đang ở tâm;
				}
		
    float ff_tgt = (drive && in_curve) ? ff_zone : 0.0f;
    static float curve_ff = 0.0f;

    if (!drive || edge_active)
    {
        curve_ff = 0.0f;   // Kh a s?ch FF khi d?ng ho?c dang b m m p
    }
    else
    {
        float alpha_ff;
				if (!in_curve)
						alpha_ff = 0.08f;
				else if (s_from_load >= CURVE2_START_MM)
						alpha_ff = 0.025f;          //0.032                     // Cua 2 giữ nguyên 0.025
				else
						alpha_ff = (ff_zone != 0.0f) ? 0.024f : 0.008f;  // Cua 1: bơm nhanh, nhả chậm
        curve_ff += alpha_ff * (ff_tgt - curve_ff);
        if (!in_curve && curve_ff < 0.05f && curve_ff > -0.05f) curve_ff = 0.0f;
    }

    // 3. Ramp t?c d? mu?t tru?c Cua 1 & sau Cua 2
    if (drive && mission == ST_RUN_TO_END && s_from_load >= 200.0f && s_from_load < CURVE1_START_MM)
    {
        float ratio  = (s_from_load - 200.0f) / (CURVE1_START_MM - 200.0f);
        float v_ramp = BASE_RPM - ratio * (BASE_RPM - CURVE_RPM);
        if (*rpm_target > v_ramp) *rpm_target = v_ramp;
    }
    if (drive && mission == ST_RUN_TO_END &&
        s_from_load > CURVE2_END_MM && s_from_load < (CURVE2_END_MM + 300.0f))
    {
        float ratio  = (s_from_load - CURVE2_END_MM) / 300.0f;
        float v_ramp = CURVE_RPM + ratio * (BASE_RPM - CURVE_RPM);
        if (*rpm_target > v_ramp) *rpm_target = v_ramp;
    }

    // 4. K?p tr?n t?c d? trong cua & b m m p	
//    if (drive && (in_curve || edge_active ||
//        (mission == ST_RUN_TO_END && s_from_load >= CURVE1_START_MM && s_from_load <= CURVE2_END_MM))) //s_from_load <= EDGE_OFF_MM
		if (drive && (in_curve || edge_active ||
        (mission == ST_RUN_TO_END && s_from_load <= CURVE2_END_MM)))
    {
        if (*rpm_target > CURVE_RPM) *rpm_target = CURVE_RPM;
    }
    if (drive && edge_active)
    {
        if (*rpm_target > EDGE_RPM) *rpm_target = EDGE_RPM;
    }

    // 5. C?ng FF v o l?nh l i v  k?p tr?n MAX_STEER_RPM
    if (drive)
    {
        *steer_rpm += curve_ff;
        if (*steer_rpm >  MAX_STEER_RPM) *steer_rpm =  MAX_STEER_RPM;
        if (*steer_rpm < -MAX_STEER_RPM) *steer_rpm = -MAX_STEER_RPM;
    }
}
//static void Mission_UpdateCurveAndRamp(float s_from_load, uint8_t drive,
//                                       float *rpm_target, float *steer_rpm)
//{
//    // 1. Cửa sổ quãng đường chỉ đóng vai trò cho phép (điều kiện áp chót)
//    uint8_t in_c1_win = (mission == ST_RUN_TO_END) && !edge_active &&
//                        (s_from_load >= CURVE1_START_MM) && (s_from_load <= CURVE1_END_MM);

//    uint8_t in_c2_win = (mission == ST_RUN_TO_END) && !edge_active &&
//                        (s_from_load >= CURVE2_START_MM) && (s_from_load <= CURVE2_END_MM);

//    // 2. Lấy cảm hứng từ Cua 2: cảm biến mắt cận biên/biên quyết định kích hoạt & chiều FF
//    float ff_c1 = (detected_package == PACKAGE_2KG) ? CURVE1_FF_2KG_RPM : CURVE1_FF_1KG_RPM;
//    float ff_c2 = (detected_package == PACKAGE_2KG) ? CURVE2_FF_2KG_RPM : CURVE2_FF_1KG_RPM;

//    float   ff_zone    = 0.0f;
//    uint8_t sensor_cue = 0;

//    if (in_c1_win)
//    {
//        if (sensor_norm[0] > 300 || sensor_norm[1] > 300)
//        {
//            ff_zone    =  ff_c1;
//            sensor_cue = 1;
//        }
//        else if (sensor_norm[3] > 300 || sensor_norm[4] > 300)
//        {
//            ff_zone    = -ff_c1;
//            sensor_cue = 1;
//        }
//    }
//    else if (in_c2_win)
//    {
//        if (sensor_norm[0] > 350 || sensor_norm[1] > 350)
//        {
//            ff_zone    =  ff_c2;
//            sensor_cue = 1;
//        }
//        else if (sensor_norm[3] > 350 || sensor_norm[4] > 350)
//        {
//            ff_zone    = -ff_c2;
//            sensor_cue = 1;
//        }
//    }

//    // Giữ in_curve thêm ~160ms (80 nhịp x 2ms) sau khi mắt nhả để tránh nhấp nháy
//    static uint8_t hold_cnt = 0;
//    if (drive && (in_c1_win || in_c2_win) && sensor_cue)
//    {
//        hold_cnt = 80;
//        in_curve = 1;
//    }
//    else if (drive && (in_c1_win || in_c2_win) && hold_cnt > 0)
//    {
//        hold_cnt--;
//        in_curve = 1;
//    }
//    else
//    {
//        hold_cnt = 0;
//        in_curve = 0;
//        ff_zone  = 0.0f;
//    }

//    // --- TỪ ĐÂY TRỞ XUỐNG GIỮ NGUYÊN NHƯ CŨ ---
//    float ff_tgt = (drive && in_curve) ? ff_zone : 0.0f;
//    static float curve_ff = 0.0f;

//    if (!drive || edge_active)
//    {
//        curve_ff = 0.0f;   // Khóa sạch FF khi dừng hoặc đang bám mép
//    }
//    else
//    {
//        float alpha_ff = (!in_curve) ? 0.08f : ((s_from_load >= CURVE2_START_MM) ? 0.025f : 0.004f);
//        curve_ff += alpha_ff * (ff_tgt - curve_ff);
//        if (!in_curve && curve_ff < 0.05f && curve_ff > -0.05f) curve_ff = 0.0f;
//    }

//    // 3. Ramp tốc độ mượt trước Cua 1 & sau Cua 2
//    if (drive && mission == ST_RUN_TO_END && s_from_load >= 200.0f && s_from_load < CURVE1_START_MM)
//    {
//        float ratio  = (s_from_load - 200.0f) / (CURVE1_START_MM - 200.0f);
//        float v_ramp = BASE_RPM - ratio * (BASE_RPM - CURVE_RPM);
//        if (*rpm_target > v_ramp) *rpm_target = v_ramp;
//    }
//    if (drive && mission == ST_RUN_TO_END &&
//        s_from_load > CURVE2_END_MM && s_from_load < (CURVE2_END_MM + 300.0f))
//    {
//        float ratio  = (s_from_load - CURVE2_END_MM) / 300.0f;
//        float v_ramp = CURVE_RPM + ratio * (BASE_RPM - CURVE_RPM);
//        if (*rpm_target > v_ramp) *rpm_target = v_ramp;
//    }

//    // 4. Kẹp trần tốc độ trong cua & bám mép
//    if (drive && (in_curve || edge_active ||
//        (mission == ST_RUN_TO_END && s_from_load >= CURVE1_START_MM && s_from_load <= EDGE_OFF_MM)))
//    {
//        if (*rpm_target > CURVE_RPM) *rpm_target = CURVE_RPM;
//    }
//    if (drive && edge_active)
//    {
//        if (*rpm_target > EDGE_RPM) *rpm_target = EDGE_RPM;
//    }

//    // 5. Cộng FF vào lệnh lái và kẹp trần MAX_STEER_RPM
//    if (drive)
//    {
//        *steer_rpm += curve_ff;
//        if (*steer_rpm >  MAX_STEER_RPM) *steer_rpm =  MAX_STEER_RPM;
//        if (*steer_rpm < -MAX_STEER_RPM) *steer_rpm = -MAX_STEER_RPM;
//    }
//}
volatile uint8_t emergency_stop = 0;
volatile uint8_t start_cmd_received = 0;
static void Mission_Step_2ms(void)
{
    // 1. Giai do?n Calib c?m bi?n
		if (emergency_stop)
		{
				Motion_RampAndDrive_2ms(0, 0.0f, 0.0f);
				
				// Vẫn giữ nhịp 40ms để gửi telemetry về MATLAB biết xe đã dừng
				static uint8_t stop_tx_div = 0;
				if (++stop_tx_div >= 20) // 20 x 2ms = 40ms
				{
						stop_tx_div = 0;
						tx_ready = 1;
				}
				return;
		}

//		if (!calib_completed)
//		{
//				static uint16_t wiggle_cnt = CALIB_WIGGLE_TICKS / 2;
//				static int8_t   wiggle_dir = 1;

//				calib_completed = RPR220_Calibrate_Process(adc_sensor);

//				if (++wiggle_cnt >= CALIB_WIGGLE_TICKS)
//				{
//						wiggle_cnt = 0;
//						wiggle_dir = -wiggle_dir;
//				}
//				Motor_SetDuty(wiggle_dir * CALIB_WIGGLE_DUTY, -wiggle_dir * CALIB_WIGGLE_DUTY);

//				Encoder_Update_2ms();
//				if (calib_completed)
//				{
//						wiggle_cnt = 0;
//						Motor_Brake();
//						Encoder_Reset();
//						mission = ST_WAIT_START;    // Calib xong -> đứng chờ bấm START
//				}
//				return;
//		}
		if (!calib_completed)
			{
					static uint16_t wiggle_cnt = CALIB_WIGGLE_TICKS / 2;
					static int8_t   wiggle_dir = 1;
					static uint8_t  cal_tx_div = 0;

					calib_completed = RPR220_Calibrate_Process(adc_sensor);

					if (++wiggle_cnt >= CALIB_WIGGLE_TICKS)
					{
							wiggle_cnt = 0;
							wiggle_dir = -wiggle_dir;
					}
					Motor_SetDuty(wiggle_dir * CALIB_WIGGLE_DUTY, -wiggle_dir * CALIB_WIGGLE_DUTY);

					Encoder_Update_2ms();

					// Gửi Raw ADC lên MATLAB mỗi 40ms trong lúc calib
					if (++cal_tx_div >= 20)
					{
							cal_tx_div = 0;
							tx_ready = 1;
					}

					if (calib_completed)
					{
							wiggle_cnt = 0;
							cal_tx_div = 0;
							tx_ready   = 0;
							Motor_Brake();
							Encoder_Reset();
							mission = ST_WAIT_START;
					}
					return;
			}

    // 2. C?p nh?t qu ng du?ng & sai s? c?m bi?n
    Encoder_Update_2ms();
    float dist = Encoder_GetDist_mm();
    line_pos_error = RPR220_Get_Error(adc_sensor, sensor_norm);
    int16_t err_01mm = edge_active ? (line_pos_error / 10) : RPR220_Error_To_01mm(line_pos_error);

    // 3. M y tr?ng th i nhi?m v?
    static uint8_t cnt_mark = 0, cnt_end = 0, edge_prev = 0;
    static float   d_mark = 0.0f, d_leave = 0.0f, d_end = 0.0f;

    float   rpm_target = BASE_RPM;
    float   steer_rpm  = 0.0f;
    uint8_t drive      = 1;
		
    switch (mission)
    {	
				case ST_WAIT_START:
				drive = 0;
				if (start_cmd_received)
				{
						start_cmd_received = 0;
						Encoder_Reset();            // Xóa sạch quãng đường nếu bạn vừa chỉnh tay lại xe
						Motion_PD_Reset(err_01mm);
						Motion_PI_Reset();
						mission = ST_RUN_TO_LOAD;
				}
				break;
        case ST_RUN_TO_LOAD:
            steer_rpm = Motion_PD_Steer_2ms(err_01mm, 0, 1.0f);
            if (dist >= LOAD_SLOW_MM) rpm_target = CRAWL_RPM;
            cnt_mark = (dist >= LOAD_ARM_MM) ? cnt_mark + 1 : 0;
            if (cnt_mark >= 3)
						{
							d_mark = dist; 
							mission = ST_BLIND_LOAD; 
						}
            break;

        case ST_BLIND_LOAD:
            steer_rpm  = Motion_PD_Steer_2ms(err_01mm, 0, 1.0f);
            rpm_target = CRAWL_RPM;
						cnt_mark = Mission_IsBlackMark() ? cnt_mark + 1 : 0;
            if (cnt_mark >= 3 && (dist - d_mark >= LOAD_STOP_MM))
						{ 
							mission = ST_WAIT_LOAD; 
							drive = 0; 
						}
            break;

        case ST_WAIT_LOAD:
            drive = 0;
            if (is_weight_locked && detected_package != PACKAGE_NONE)
            {
                d_leave = dist;  cnt_end = 0;  edge_prev = 0;
                edge_latched = 0;  cnt_fork = 0;
                Motion_PD_Reset(err_01mm);
                Motion_PI_Reset();
                mission = ST_RUN_TO_END;
            }
            break;

        case ST_RUN_TO_END:
        {
            int16_t err      = line_pos_error;
            int16_t ctrl_err = err_01mm;
            float   s        = dist - d_leave;

            // Qu t nh?n di?n ng  ba
            if (!edge_latched && s >= FORK_MIN_MM)
            {
                uint8_t n_black = 0;
                for (uint8_t i = 0; i < 5; i++)
                    if (sensor_norm[i] >= EDGE_THRESH) n_black++;

                cnt_fork = (n_black >= FORK_N_BLACK) ? cnt_fork + 1 : 0;
                if (cnt_fork >= FORK_CNT || s >= FORK_FORCE_MM)
                {
                    edge_latched = 1;
                    d_latch = dist;
                }
            }

            // B?t/t?t b m m p v  ch?n h? s? Kp ph? tr?
            uint8_t edge_now = edge_latched && (s < EDGE_OFF_MM);
            edge_active = edge_now;

            float kp_scale = 1.0f;
						if (edge_now)
								kp_scale = (detected_package == PACKAGE_2KG) ? 1.45f : 1.2f;
//						else if (s >= CURVE2_START_MM && s <= 2450.0f)
//								kp_scale = 1.25f;
						else if (s > CURVE1_END_MM && s < FORK_MIN_MM && !edge_latched)
								kp_scale = 1.3f;
						else if (s > CURVE2_END_MM)
								kp_scale = 1.5f;
						
//						else if (s >= EDGE_OFF_MM && s < CURVE2_START_MM)
//                kp_scale = 0.8f;
//						else if (s >= CURVE2_START_MM && s <= CURVE2_END_MM)
//								kp_scale = 1.25f;  // Tăng lực bám cho khúc cong gắt đầu Cua 2
            if (edge_now)
            {
                if (!edge_prev) EdgeFollow_Reset(line_pos_error);
                err = EdgeFollow_GetError(sensor_norm,
                        (detected_package == PACKAGE_1KG) ? EDGE_SIDE_LEFT : EDGE_SIDE_RIGHT);
                ctrl_err = err / 10;
            }

            if (edge_now != edge_prev) { edge_prev = edge_now; Motion_PD_Reset(ctrl_err); }
            line_pos_error = err;
            steer_rpm = Motion_PD_Steer_2ms(ctrl_err, edge_now, kp_scale);
						float max_edge_steer = (detected_package == PACKAGE_2KG) ? 20.0f : 20.0f;
            if (edge_now)
            {
                if (steer_rpm >  max_edge_steer) steer_rpm =  max_edge_steer;
                if (steer_rpm < -max_edge_steer) steer_rpm = -max_edge_steer;
            }

            if (s >= END_SLOW_MM) rpm_target = CRAWL_RPM;
            cnt_end = (s >= END_ARM_MM && Mission_IsAllWhite()) ? cnt_end + 1 : 0;
						//cnt_end = (s >= END_ARM_MM && Mission_IsBlackMark()) ? cnt_end + 1 : 0;
            if (cnt_end >= 5) 
						{ 
							cnt_end = 0;
							d_end = dist; 
							mission =ST_END_PAUSE;
							drive   = 0;
						}
            break;
        }
				case ST_END_PAUSE:
				{
						static uint16_t pause_cnt = 0;
						drive = 0; // Phanh cứng
						if (++pause_cnt >= END_PAUSE_TICKS)
						{
								pause_cnt = 0;
								d_end     = dist;      // Chốt mốc bắt đầu lùi
								mission   = ST_END_REV_OFFSET;
						}
						break;
				}

//				case ST_END_REV_FIND:
//				{
//						drive = 0;
//						Motor_SetDuty(END_BACK_DUTY, END_BACK_DUTY);

//						// Chạm lại vạch đen (không còn toàn trắng nữa) -> chốt mốc lùi thêm
//						if (Mission_IsAllWhite())
//						{
//								d_end   = dist;
//								mission = ST_END_REV_OFFSET;
//						}
//						// Dự phòng: lùi quá giới hạn an toàn vẫn chưa thấy đen -> dừng luôn
//						else if (dist - d_end >= END_BACK_MAX_MM)
//						{
//								Motor_Brake();
//								mission = ST_DONE;
//						}
//						break;
//				}

				case ST_END_REV_OFFSET:
				{
						drive = 0;
						Motor_SetDuty(END_BACK_DUTY, END_BACK_DUTY);

						// Lùi đủ đoạn encoder nhỏ -> phanh cứng và kết thúc
						if (dist - d_end >= END_BACK_OFFSET_MM)
						{
								Motor_Brake();
								mission = ST_DONE;
						}
						break;
				}
//        case ST_BLIND_END:
//            steer_rpm  = 0.0f;
//            rpm_target = CRAWL_RPM;
//            if (dist - d_end >= END_STOP_MM) { mission = ST_DONE; drive = 0; }
//            break;

        case ST_DONE:
        default:
            drive = 0;
            break;
    }

    // 4. X? l  v ng cua, Feedforward v  Ramp theo qu ng du?ng
    Mission_UpdateCurveAndRamp(dist - d_leave, drive, &rpm_target, &steer_rpm);

    // 5. Chia nh?p 10ms (t nh RPM + ch?y PI d?ng t?c) v  40ms (b?t c? Telemetry)
    static uint8_t tick_10ms = 0, tx_div = 0;
    if (++tick_10ms >= 5)
    {
        tick_10ms = 0;
        Encoder_CalcRPM_10ms();
        Motion_VelSync_PI_10ms(drive, steer_rpm);

        if (++tx_div >= 4)
        {
            tx_div = 0;
            tx_ready = 1;
        }
    }

    // 6. Ramp t?c d? & xu?t PWM d?ng co m?i 2ms
    // 6. Ramp tốc độ & xuất PWM động cơ mỗi 2ms
		if (mission != ST_END_REV_FIND && mission != ST_END_REV_OFFSET)
		{
				Motion_RampAndDrive_2ms(drive, rpm_target, steer_rpm);
		}
}

/* ============================================================================
 * KH?I 5: GIAO TI?P MATLAB (TELEMETRY 40ms & L?NH RESET)
 * ============================================================================ */
#define TELEMETRY_BUF_SIZE      128
#define CMD_RESET_CHAR          'R'
#define CMD_STOP_CHAR           'S'
#define CMD_START_CHAR 					'F'


//volatile uint8_t tx_ready = 0;                 // C? do Kh?i 3 b?t m?i 40 ms
//static char      tx_buffer[TELEMETRY_BUF_SIZE];

static void Telemetry_CheckCmd(void)
{
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE))
    {
        __HAL_UART_CLEAR_OREFLAG(&huart1);     // X a c? tr n n?u c  nhi?u tr n ch n RX
    }

    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE))
    {
        uint8_t cmd = (uint8_t)(huart1.Instance->DR & 0xFF);
        if (cmd == CMD_RESET_CHAR)
        {
            Motor_Brake();                     // Phanh d?ng xe ngay l?p t?c
            HAL_Delay(20);                     // Ch? d?ng co d?ng h?n
            NVIC_SystemReset();                // Kh?i d?ng l?i STM32 t? d?u (v o l?i Calib)
					
        }
				else if (cmd == CMD_STOP_CHAR)
        {
            emergency_stop = 1;
            mission = ST_DONE;
            Motion_PI_Reset();
            Motor_Brake();
        }
				else if (cmd == CMD_START_CHAR)
				{
						if (mission == ST_WAIT_START)
						{
								start_cmd_received = 1;
						}
				}
    }
}

static void Telemetry_Send_40ms(void)
{
    if (!tx_ready) return;

    // Phải kiểm tra UART rảnh và xóa cờ tx_ready TRƯỚC nhánh calib
    if (huart1.gState != HAL_UART_STATE_READY) return;
    tx_ready = 0;

    if (!calib_completed)
    {
        int len = sprintf(tx_buffer, "CAL,%u,%u,%u,%u,%u\n",
                          adc_sensor[0], adc_sensor[1], adc_sensor[2],
                          adc_sensor[3], adc_sensor[4]);
        HAL_UART_Transmit_IT(&huart1, (uint8_t *)tx_buffer, len);
        return;
    }

    // 1. Tach phan nguyen & 1 chu so thap phan cua RPM
    int l_int  = (int)rpm_L;
    int l_frac = (int)((rpm_L - l_int) * 10.0f + 0.5f);
    if (l_frac >= 10) { l_int++; l_frac = 0; }

    int r_int  = (int)rpm_R;
    int r_frac = (int)((rpm_R - r_int) * 10.0f + 0.5f);
    if (r_frac >= 10) { r_int++; r_frac = 0; }

    // 2. Tach phan nguyen & thap phan cua lenh lai u_steer
    int st_int  = (int)u_steer;
    int st_frac = (int)((u_steer - (float)st_int) * 10.0f);
    if (st_frac < 0) st_frac = -st_frac;

    int     w_val    = (int)current_weight_g;
    int16_t err_01mm = RPR220_Error_To_01mm(line_pos_error);
    int     b_stat   = (int)mission + 10 * (int)edge_active + 100 * (int)in_curve;

    // 14 cot cu + 5 cot Raw ADC (cot 15..19)
    int len = sprintf(tx_buffer, "%u,%u,%u,%u,%u,%d,%d,%d,%d.%d,%d,%d.%d,%d.%d,%d,%d,%u,%u,%u,%u,%u\n",
                      sensor_norm[0], sensor_norm[1], sensor_norm[2],
                      sensor_norm[3], sensor_norm[4],
                      line_pos_error,
                      detected_package,
                      b_stat,
                      st_int, st_frac,
                      w_val,
                      l_int, l_frac,
                      r_int, r_frac,
                      (int)dist_dbg,
                      err_01mm,
                      adc_sensor[0], adc_sensor[1], adc_sensor[2],
                      adc_sensor[3], adc_sensor[4]);

    HAL_UART_Transmit_IT(&huart1, (uint8_t *)tx_buffer, len);
}
/* ============================================================================
 * NG?T TIMER 1 (CH? B?T C? 2ms, KH NG X? L  T NH TO N)
 * ============================================================================ */
volatile uint8_t flag_2ms = 0;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        flag_2ms = 1;
    }
}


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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
		// 1. Kh?i d?ng driver TB6612 tr?n TIM4
		Motor_Init(&htim4);
		// 2. K?ch ho?t ch? d? d?m Encoder ph?n c?ng tr?n TIM2 v? TIM3
		HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
		HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

		// 3. Kh?i t?o c?m bi?n RPR-220 (Calib 7000ms = 7 gi?y)
		RPR220_Init(10000);
		EdgeFollow_Init(EDGE_SP_LEFT_DEFAULT, EDGE_SP_RIGHT_DEFAULT); // Diem dat bam mep (nen do thuc te)
		HAL_ADCEx_Calibration_Start(&hadc1);
		HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_sensor, NUM_SENSORS);
		HX711_Init(420.0f); // H? s? scale t?m th?i 420.0f
		//HX711_Tare(15);     // L?y 15 m?u trung b?nh d? kh?a m?c 0g
		// 4. X?a c? ng?t v? b?t ng?t d?nh th?i 2ms tr?n TIM1
		__HAL_TIM_CLEAR_IT(&htim1, TIM_IT_UPDATE);
		HAL_TIM_Base_Start_IT(&htim1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
		while (1)
		{
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
			// -------------------------------------------------------------
			// --- NHAN LENH RESET TU MATLAB ('R') ---
			Telemetry_CheckCmd();

    if (flag_2ms)
    {
        flag_2ms = 0;
        Mission_Step_2ms();
    }

    Weight_Step_100ms(mission == ST_WAIT_LOAD);
    Telemetry_Send_40ms();
		}
  /* USER CODE END 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 5;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 5;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 799;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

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
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB11 PB12 PB13 PB14
                           PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
