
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
	// --- TH?NG S? ??NG CO & ENCODER ---
	#define ENCODER_PPR             11      // Xung/v?ng c?a dia t?
	#define GEAR_RATIO              35.5f   // T? s? truy?n h?p s? th?c t?
	#define TOTAL_PULSES_PER_REV    (ENCODER_PPR * 4.0f * GEAR_RATIO) // 11 * 4 * 35.5 = 1562.0 xung/v?ng
	// ===== NHIEM VU: DUNG CHO TAI -> DI TIEP -> DUNG O DICH =====
	#define WHEEL_D_MM       67.0f    // << DO LAI duong kinh banh (mm)
	#define MM_PER_PULSE     (3.14159265f * WHEEL_D_MM / TOTAL_PULSES_PER_REV)
	#define CRAWL_DUTY       24.0f    // Toc do cham (kiem tra RPM: >= 0.1 m/s)
	#define RAMP_STEP        0.1f     // Tang ga moi 2 ms (0.1 = 50%/s)
	#define MARK_THRESH      300      // Mat 0 va mat 4 cung >= nguong = vach tai hang
	#define WHITE_THRESH     100      // Ca 5 mat < nguong = het line

	// --- Moc quang duong (mm), tinh tu luc xe bat dau chay. DO VA CHINH THUC NGHIEM ---
	#define LOAD_ARM_MM      1980.0f  // Chi bat vach tai hang sau khi di qua quang nay
	#define LOAD_SLOW_MM     1900.0f  // Bat dau chay cham
	#define LOAD_STOP_MM     50.0f    // Di them sau khi thay vach (= khoang cach cam bien -> tam ban can)
	#define MARK_CLEAR_MM    1800.0f    // Sau khi roi vach tai hang: 60 mm dau van bam tam
	#define END_SLOW_MM      4200.0f  // (tinh tu luc roi vach tai hang) bat dau chay cham
	#define END_ARM_MM       4500.0f  // (tinh tu luc roi vach tai hang) moi bat phat hien het line
	#define END_STOP_MM      45.0f    // Di them sau khi het line (chinh de dung dung dau mut)
	#define EDGE_OFF_MM  2300.0f   // (t?nh t? l?c r?i ch? t?i) quay l?i b?m t?m, ch?nh theo th?c t? (2300)
	#define FORK_MIN_MM    2040.0f   // chua cho ph?p b?t m?p tru?c m?c n?y (tr?nh b?t nh?m) 1980
	#define FORK_N_BLACK   3         // N = n_don + 1, di?n sau khi do
	#define FORK_CNT       3	      // s? lu?t ng?t li?n ti?p (3 x 2 ms) d? l?c nhi?u
	#define FORK_FORCE_MM  99999.0f   // qu? m?c n?y m? chua th?y th? v?n ?p b?t m?p

	typedef enum {
			ST_RUN_TO_LOAD = 0,   // 0: chay den vach tai hang
			ST_BLIND_LOAD,        // 1: di them de tam ban can nam tren vach
			ST_WAIT_LOAD,         // 2: dung, cho dat tai	
			ST_RUN_TO_END,        // 3: bam mep di den dich
			ST_BLIND_END,         // 4: di them den dau mut
			ST_DONE               // 5: dung han
	} MissionState_t;

	volatile MissionState_t mission = ST_RUN_TO_LOAD;
	volatile int32_t enc_acc_L = 0, enc_acc_R = 0;   // Xung cong don
	volatile float   dist_dbg  = 0.0f;               // Xem bang Live Expressions
	// Bi?n do v?n t?c th?c t?
	volatile float rpm_L = 0.0f;
	volatile float rpm_R = 0.0f;

	// --- D?N C?M BI?N RPR-220 & B?M LINE ---
	volatile uint16_t adc_sensor[NUM_SENSORS];   // Buffer nh?n d? li?u ADC DMA
	volatile uint16_t sensor_norm[NUM_SENSORS];  // M?ng chu?n h?a (0 -> 1000)
	volatile int16_t  line_pos_error = 0;
	volatile int16_t  prev_line_error = 0;
	volatile uint8_t  calib_completed = 0;
	volatile float current_weight_g = 0.0f;
	uint32_t last_hx711_tick = 0;

	/// --- TOC DO MUC TIEU (RPM) & PD VONG NGOAI ---
	#define BASE_RPM                80.0f   // T?c d? du?ng th?ng
	#define CURVE_RPM               35.0f   // T?c d? vào Cua 1 & Cua 2
	#define EDGE_RPM                30.0f   // T?c d? bám mép ngã ba
	#define CRAWL_RPM               28.4f   // T?c d? bò d?ng tr?m cân / v? dích
	#define RPM_RAMP_STEP           0.04f    // H? nh? t? 1.2f xu?ng 0.8f d? 2 bánh tang t?c d?ng d?u

	#define KP_LINE_RPM             0.03f   // Gi? 0.30f khi di th?ng
	#define KD_LINE_RPM             0.005f  // Êm góc cua 0.009
	#define MAX_STEER_RPM           36.0f   // M? t? 22.0f lên 30.0f d? khi nhân 1.5f không b? c?t c?t!
	//#define MIN_WHEEL_DUTY          10.0f   // H? t? 14.0f xu?ng 10.0f d? bánh trong phanh xu?ng du?c 2 RPM
	// --- Vung khuc cua tinh tu luc roi tram can (s = dist - d_leave) ---
	#define CURVE1_START_MM  360.0f   // Bat dau cung cua 1 (Dist ~ 2330 mm)
	#define CURVE1_END_MM    1940.0f  // Ket thuc cung cua 1 truoc nga ba (Dist ~ 4130 mm) 1800
	#define CURVE2_START_MM  2100.0f  // Ngay khi tat bam mep (EDGE_OFF_MM) la vao cua 2 (2400)
	#define CURVE2_END_MM    3300.0f  // Het cua 2, ra duong thang ve dich (Dist ~ 5480 mm) (3300)

	// --- BO PI SO 1: KENH L (htim2 - Banh Phai thuc te) ---
//// --- BO PI SO 1: KENH L (htim2 - Banh Phai thuc te) ---
//	#define KP_VEL_L                0.45f   // Tang t? 0.30f lên 0.45f d? PI dáp ?ng nhanh g?p ru?i
//	#define KI_VEL_L                5.5f
//	#define DEADBAND_L              14.8f

//	// --- BO PI SO 2: KENH R (htim3 - Banh Trai thuc te) ---
//	#define KP_VEL_R                0.48f   // Tang t? 0.32f lên 0.48f
//	#define KI_VEL_R                5.8f
//	#define DEADBAND_R              15.0f
#define MIN_WHEEL_DUTY          5.0f    // Ha tu 10.0f -> 0.0f de banh trong phanh sau hon khi vao cua
#define MAX_WHEEL_DUTY          80.0f

// --- BO PI SO 1: KENH L (htim2 - Banh Phai thuc te) ---
#define KV_FF_L                 0.45f
#define KP_VEL_L                0.045f
#define KI_VEL_L                8.7f
#define DEADBAND_L              14.8f

// --- BO PI SO 2: KENH R (htim3 - Banh Trai thuc te) ---
#define KV_FF_R                 0.45f
#define KP_VEL_R                0.04f
#define KI_VEL_R                8.1f
#define DEADBAND_R              15.0f

// --- DONG BO CHEO (CROSS-COUPLED P) ---
#define K_SYNC                  0.50f

	// Giao ti?p UART l?n MATLAB
	volatile uint8_t tx_ready = 0;
	char tx_buffer[128];
typedef enum {
    WEIGHT_STATE_IDLE = 0,    // B?n c?n tr?ng
    WEIGHT_STATE_SETTLING,    // ?ang ch? tay ngu?i bu?ng ra ?n d?nh
    WEIGHT_STATE_LOCKED       // ?? kh?a c?ng lo?i h?ng
} WeightState_t;

typedef enum {
    PACKAGE_NONE = 0,
    PACKAGE_1KG  = 1,
    PACKAGE_2KG  = 2
} PackageType_t;

volatile WeightState_t weight_state = WEIGHT_STATE_IDLE;
volatile PackageType_t detected_package = PACKAGE_NONE;
volatile float locked_weight_g = 0.0f;
volatile uint8_t is_weight_locked = 0;

static uint32_t settle_start_tick = 0;
static uint8_t edge_latched = 0, cnt_fork = 0;
static float d_latch;                                   // khai b?o c?nh edge_latched

// B? d?m debounce ?n d?nh m?u
static uint8_t stable_count_1kg = 0;
static uint8_t stable_count_2kg = 0;

// C? telemetry (c?t B_Stat): 0 = b?m t?m (chua c? t?i), 1 = dang b?m m?p
volatile uint8_t edge_active = 0;
volatile uint8_t in_curve = 0;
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
	float u_steer;
static int16_t enc_last_L = 0, enc_last_R = 0;

static void Encoder_Update(void)     // Goi moi 2 ms, KHONG xoa bo dem
{
    int16_t cL = (int16_t)__HAL_TIM_GET_COUNTER(&htim2); // TIM3 = Bánh Trái th?t
    int16_t cR = (int16_t)__HAL_TIM_GET_COUNTER(&htim3); // TIM2 = Bánh Ph?i th?t
    int16_t dL = (int16_t)(cL - enc_last_L);  enc_last_L = cL; 
    int16_t dR = (int16_t)(cR - enc_last_R);  enc_last_R = cR; 
    enc_acc_L += (dL < 0) ? -dL : dL; 
    enc_acc_R += (dR < 0) ? -dR : dR; 
}

static float Dist_mm(void) 
{
    return 0.5f * (float)(enc_acc_L + enc_acc_R) * MM_PER_PULSE; 
}

static uint8_t All_White(void) 
{
    for (uint8_t i = 0; i < NUM_SENSORS; i++) 
        if (sensor_norm[i] >= WHITE_THRESH) return 0; 
    return 1; 
}


// --- PD vòng ngoài (tính d? l?ch RPM) & PI vòng trong (khóa t?c d? t?ng bánh) ---
static uint8_t pd_tick = 0; 
static float   pd_filt = 0.0f; 
static int16_t pd_prev = 0; 
static float   ui_L = 0.0f, ui_R = 0.0f;

static void PD_Reset(int16_t e) { pd_prev = e; pd_filt = 0.0f; pd_tick = 0; } 
static void PI_Vel_Reset(void)  { ui_L = 0.0f; ui_R = 0.0f; }
static float pd_kp_scale = 1.0f;       // d?t tru?c PD_Steer_RPM
static float PD_Steer_RPM(int16_t e)
{
    if (++pd_tick >= 5)   // Tính khâu D m?i 10 ms[cite: 6]
    {
        pd_tick = 0;
        float d_raw = (float)(e - pd_prev) / 0.010f;
        pd_prev = e;
        pd_filt += 0.25f * (d_raw - pd_filt);   // L?c nhi?u mu?t hon (0.25f thay vì 0.5f)
    }
		
		float kd_now = edge_active ? 0.002f : KD_LINE_RPM;
		float u = (pd_kp_scale * KP_LINE_RPM * (float)e) + (kd_now * pd_filt);
    //float u = pd_kp_scale * (KP_LINE_RPM * (float)e + KD_LINE_RPM * pd_filt);

    if (u >  MAX_STEER_RPM) u =  MAX_STEER_RPM;
    if (u < -MAX_STEER_RPM) u = -MAX_STEER_RPM;
    return u;
}
static void Vel_Sync_Step(float tgt_L, float tgt_R, float *duty_L, float *duty_R, float dt)
{
    if (tgt_L <= 0.1f && tgt_R <= 0.1f)
    {
        ui_L = 0.0f; ui_R = 0.0f;
        *duty_L = 0.0f; *duty_R = 0.0f;
        return;
    }

    // 1. Sai so tung banh & sai so dong bo cheo
    float err_L  = tgt_L - rpm_L;
    float err_R  = tgt_R - rpm_R;
    float u_sync = K_SYNC * (err_L - err_R);

    // 2. Feedforward tinh RIENG cho tung banh theo tgt_L / tgt_R
    float ff_L = (tgt_L > 0.5f) ? (DEADBAND_L + KV_FF_L * tgt_L) : 0.0f;
    float ff_R = (tgt_R > 0.5f) ? (DEADBAND_R + KV_FF_R * tgt_R) : 0.0f;

    // 3. Dau ra du kien (kiem tra Anti-Windup)
    float out_L = ff_L + (KP_VEL_L * err_L) + ui_L + u_sync;
    float out_R = ff_R + (KP_VEL_R * err_R) + ui_R - u_sync;

    // 4. Cap nhat tich phan I co chong bao hoa (Clamping)
    if (!((out_L >= MAX_WHEEL_DUTY && err_L > 0.0f) || (out_L <= MIN_WHEEL_DUTY && err_L < 0.0f)))
    {
        ui_L += KI_VEL_L * err_L * dt;
        if (ui_L >  30.0f) ui_L =  30.0f;
        if (ui_L < -35.0f) ui_L = -35.0f;
    }
    if (!((out_R >= MAX_WHEEL_DUTY && err_R > 0.0f) || (out_R <= MIN_WHEEL_DUTY && err_R < 0.0f)))
    {
        ui_R += KI_VEL_R * err_R * dt;
        if (ui_R >  30.0f) ui_R =  30.0f;
        if (ui_R < -35.0f) ui_R = -35.0f;
    }

    // 5. Tong hop & kep gioi han
    float dL = ff_L + (KP_VEL_L * err_L) + ui_L + u_sync;
    float dR = ff_R + (KP_VEL_R * err_R) + ui_R - u_sync;

    if (dL < MIN_WHEEL_DUTY) dL = MIN_WHEEL_DUTY;
    if (dL > MAX_WHEEL_DUTY) dL = MAX_WHEEL_DUTY;
    if (dR < MIN_WHEEL_DUTY) dR = MIN_WHEEL_DUTY;
    if (dR > MAX_WHEEL_DUTY) dR = MAX_WHEEL_DUTY;

    *duty_L = dL;
    *duty_R = dR;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM1) return;

    // 1. CALIB: xe dung yen, ban tay re xe. Het calib thi xoa quang duong
    if (!calib_completed)
    {
        calib_completed = RPR220_Calibrate_Process(adc_sensor);
        Motor_Brake();
        Encoder_Update();
        if (calib_completed) { enc_acc_L = 0; enc_acc_R = 0; }
        return;
    }

    // 2. QUANG DUONG + SAI SO BAM TAM
    Encoder_Update();
    float dist = Dist_mm();
    dist_dbg = dist;
    line_pos_error = RPR220_Get_Error(adc_sensor, sensor_norm);
//    int16_t err_01mm = RPR220_Error_To_01mm(line_pos_error);
		int16_t err_01mm = edge_active ? (line_pos_error / 10) : RPR220_Error_To_01mm(line_pos_error);
   // 3. MAY TRANG THAI
    static uint8_t cnt_mark = 0, cnt_end = 0, edge_prev = 0; 
    static float   d_mark = 0.0f, d_leave = 0.0f, d_end = 0.0f, rpm_cmd = 0.0f; 

    float   rpm_target = BASE_RPM;
    float   steer_rpm  = 0.0f;
    uint8_t drive = 1; 

    switch (mission) 
    {
				case ST_RUN_TO_LOAD: 
						steer_rpm = PD_Steer_RPM(err_01mm);   // <-- Ð?I T? line_pos_error SANG err_01mm
						if (dist >= LOAD_SLOW_MM) rpm_target = CRAWL_RPM; 
						cnt_mark = (dist >= LOAD_ARM_MM) ? cnt_mark + 1 : 0; 
						if (cnt_mark >= 3) { d_mark = dist; mission = ST_BLIND_LOAD; } 
						break; 

				case ST_BLIND_LOAD: 
						steer_rpm  = PD_Steer_RPM(err_01mm);  // <-- Ð?I T? line_pos_error SANG err_01mm
						rpm_target = CRAWL_RPM; 
						if (dist - d_mark >= LOAD_STOP_MM) { mission = ST_WAIT_LOAD; drive = 0; } 
						break; 

				case ST_WAIT_LOAD: 
						drive = 0; 
						if (is_weight_locked && detected_package != PACKAGE_NONE) 
						{
								d_leave = dist;  cnt_end = 0;  edge_prev = 0; 
								edge_latched = 0;  cnt_fork = 0; 
								PD_Reset(err_01mm);               // <-- Ð?I T? line_pos_error SANG err_01mm
								PI_Vel_Reset();
								mission = ST_RUN_TO_END; 
						}
						break;
//						case ST_WAIT_LOAD:
//						{
//								drive = 0;
//								static uint16_t wait_cnt = 0;

//								if (++wait_cnt >= 2500)   // 2500 * 2ms = 5 giay, tu chay tiep khong can can
//								{
//										wait_cnt = 0;
//										detected_package = PACKAGE_1KG;   // Doi thanh PACKAGE_2KG de test nhanh phai
//										d_leave = dist;  cnt_end = 0;  edge_prev = 0;
//										edge_latched = 0;  cnt_fork = 0;
//										PD_Reset(err_01mm);
//										PI_Vel_Reset();
//										mission = ST_RUN_TO_END;
//								}
//								break;
//						}

        case ST_RUN_TO_END:
				{
						int16_t err      = line_pos_error;
						int16_t ctrl_err = err_01mm;
						float   s        = dist - d_leave;

						// 1. Quet nhan dien nga ba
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

						// 2. Bat/tat bam mep (nho tang EDGE_OFF_MM len 2360.0f)
						uint8_t edge_now = edge_latched && (s < EDGE_OFF_MM);
						//uint8_t edge_now = edge_latched && ((dist - d_latch) < 240.0f);
						edge_active = edge_now;
//						if (!edge_now && s > CURVE1_END_MM && !edge_latched)
//								pd_kp_scale = 1.4f;   // Keo nhanh xe ve giua line truoc khi cham nga ba
//						else
//								pd_kp_scale = 1.0f;
						if (edge_now)
								pd_kp_scale = 1.2f;       // Be vao nhanh dut khoat hon (van kep tran ±7.0f)
						else if (s > CURVE1_END_MM && !edge_latched)
								pd_kp_scale = 1.3f;
						else
								pd_kp_scale = 1.0f;

						if (edge_now)
						{
								if (!edge_prev) EdgeFollow_Reset(line_pos_error);

								err = EdgeFollow_GetError(sensor_norm,
												(detected_package == PACKAGE_1KG) ? EDGE_SIDE_LEFT : EDGE_SIDE_RIGHT);
								ctrl_err = err / 10;   // Doi sang thang cung don vi voi err_01mm
						}

						if (edge_now != edge_prev) { edge_prev = edge_now; PD_Reset(ctrl_err); }
						line_pos_error = err;
						steer_rpm = PD_Steer_RPM(ctrl_err);

						if (edge_now)
						{
								if (steer_rpm > 10.0f) steer_rpm = 10.0f;
								if (steer_rpm < -10.0f) steer_rpm = -10.0f;
						}

						if (s >= END_SLOW_MM) rpm_target = CRAWL_RPM;
						cnt_end = (s >= END_ARM_MM && All_White()) ? cnt_end + 1 : 0;
						if (cnt_end >= 5) { d_end = dist; mission = ST_BLIND_END; }
						break;
				}

        case ST_BLIND_END: 
            steer_rpm  = 0.0f;
            rpm_target = CRAWL_RPM; 
            if (dist - d_end >= END_STOP_MM) { mission = ST_DONE; drive = 0; } 
            break; 

        case ST_DONE: 
        default: 
            drive = 0; 
            break; 
    }

    // --- DIEU KHIEN VUNG CUA (KHONG BAO GIO CHONG CHEO VOI BAM MEP) ---
    float s_from_load = dist - d_leave;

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

    #define CURVE1_FF_RPM  6.9f // 6
    //#define CURVE2_FF_RPM  0.0f   // Ð?i d?u (+/-) tùy theo chi?u cong th?c t? c?a cua 2
//		#define CURVE1_FF_RPM 0.0f
//    #define CURVE2_FF_RPM  0.0f   

    //float ff_zone = (s_from_load >= CURVE2_START_MM) ? CURVE2_FF_RPM : CURVE1_FF_RPM;
		float ff_zone = CURVE1_FF_RPM;

		if (s_from_load >= CURVE2_START_MM)
		{
				// Tu bat FF theo mat cam bien (S1/S2 -> FF duong, S4/S5 -> FF am, chi S3 -> 0)
				if (sensor_norm[0] > 400 || sensor_norm[1] > 400)
						ff_zone =  7.8f; //4
				else if (sensor_norm[3] > 400 || sensor_norm[4] > 400)
						ff_zone = -7.8f;
				else
						ff_zone =  0.0f;
		}
    float ff_tgt  = (drive && in_curve) ? ff_zone : 0.0f;

    static float curve_ff = 0.0f;
    if (edge_active)
    {
        // Ðang bám mép thì khóa s?ch Feedforward v? 0 d? không giành lái v?i EdgeFollow!
        curve_ff = 0.0f;
    }
//    else
//    {
//        float alpha_ff = (in_curve) ? 0.004f : 0.08f;
//        curve_ff += alpha_ff * (ff_tgt - curve_ff);
//        if (!in_curve && curve_ff < 0.05f && curve_ff > -0.05f) curve_ff = 0.0f;
//    }
		else
		{
				float alpha_ff;
				if (!in_curve)
						alpha_ff = 0.08f;
				else if (s_from_load >= CURVE2_START_MM)
						alpha_ff = 0.025f;
				else
						alpha_ff = 0.004f;

				curve_ff += alpha_ff * (ff_tgt - curve_ff);
				if (!in_curve && curve_ff < 0.05f && curve_ff > -0.05f) curve_ff = 0.0f;
		}
		if (drive && mission == ST_RUN_TO_END && s_from_load >= 200.0f && s_from_load < CURVE1_START_MM)
		{
				float ratio = (s_from_load - 200.0f) / (CURVE1_START_MM - 200.0f); // 0.0 -> 1.0
				float v_ramp = BASE_RPM - ratio * (BASE_RPM - CURVE_RPM);                   // 48.0 -> 35.0 RPM
				if (rpm_target > v_ramp) rpm_target = v_ramp;
		}
		// Tang toc muot tu 35.0f -> BASE_RPM (50.0f) trong 300 mm sau khi thoat Cua 2
		if (drive && mission == ST_RUN_TO_END &&
				s_from_load > CURVE2_END_MM && s_from_load < (CURVE2_END_MM + 300.0f))
		{
				float ratio  = (s_from_load - CURVE2_END_MM) / 300.0f;   // 0.0 -> 1.0
				float v_ramp = CURVE_RPM + ratio * (BASE_RPM - CURVE_RPM);       // 35.0 -> 50.0 RPM
				if (rpm_target > v_ramp) rpm_target = v_ramp;
		}

    if (drive && (in_curve || edge_active ||
    (mission == ST_RUN_TO_END && s_from_load >= CURVE1_START_MM && s_from_load <= EDGE_OFF_MM)))
		{
				if (rpm_target > CURVE_RPM) rpm_target = CURVE_RPM; //27
		}
		if (drive && edge_active)
		{
				if (rpm_target > EDGE_RPM) rpm_target = EDGE_RPM; //25
		}
    if (drive)
    {	
        steer_rpm += curve_ff;
        if (steer_rpm >  MAX_STEER_RPM) steer_rpm =  MAX_STEER_RPM;
        if (steer_rpm < -MAX_STEER_RPM) steer_rpm = -MAX_STEER_RPM;
    }
    else	
    {
        curve_ff = 0.0f;
    }
    // 4. TINH RPM MOI 20 ms & CHAY 2 BO PI DONG TOC 2 BANH
    // 4. TINH RPM MOI 10 ms (100 Hz) & CHAY 2 BO PI DONG TOC 2 BANH
    static uint8_t tick_10ms = 0;
    static int32_t acc_prev_L = 0, acc_prev_R = 0; 
    static float   duty_L = 0.0f, duty_R = 0.0f; 
    static uint8_t tx_div = 0;

    if (++tick_10ms >= 5)   // 5 * 2 ms = 10 ms (100 Hz - nhanh g?p dôi b?n cu)
    {
        tick_10ms = 0;
        int32_t pL = enc_acc_L - acc_prev_L;  acc_prev_L = enc_acc_L;
        int32_t pR = enc_acc_R - acc_prev_R;  acc_prev_R = enc_acc_R;

        // H? s? nhân 6000.0f vì chu k? l?y m?u gi?m m?t n?a (0.010s thay vì 0.020s)
        float raw_rpm_L = ((float)pL / TOTAL_PULSES_PER_REV) * 6000.0f;
        float raw_rpm_R = ((float)pR / TOTAL_PULSES_PER_REV) * 6000.0f;
        rpm_L += 0.45f * (raw_rpm_L - rpm_L);
        rpm_R += 0.45f * (raw_rpm_R - rpm_R);

        if (drive)
				{
						float tgt_L = rpm_cmd - steer_rpm;
						float tgt_R = rpm_cmd + steer_rpm;
						if (tgt_L < 2.0f) tgt_L = 2.0f;
						if (tgt_R < 2.0f) tgt_R = 2.0f;

						Vel_Sync_Step(tgt_L, tgt_R, &duty_L, &duty_R, 0.010f);
				}

        if (++tx_div >= 4)   // 4 * 10 ms = 40 ms g?i MATLAB nhu cu
        {
            tx_div = 0;
            tx_ready = 1;
        }
    }
    // 5. XUAT DONG CO MOI 2 ms (RAMP TOC DO MUOT)
    // 5. XUAT DONG CO MOI 2 ms (RAMP TOC DO MUOT CA KHI TANG VA GIAM)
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
        PI_Vel_Reset();
        Motor_Brake(); 
    }

}
	void Process_Weight_Logic(float raw_weight)
{
    switch (weight_state)
    {
        case WEIGHT_STATE_IDLE:
            // Chua c? h?ng, gi? c?c c? ? m?c 0
            is_weight_locked  = 0;
            detected_package  = PACKAGE_NONE;
            locked_weight_g   = 0.0f;

            // Ph?t hi?n c? t?i d?t l?n b?n c?n (> 500g)
            if (raw_weight > 500.0f)
            {
                settle_start_tick = HAL_GetTick();
                weight_state = WEIGHT_STATE_SETTLING; // Chuy?n sang ch? ?n d?nh
            }
            break;

        case WEIGHT_STATE_SETTLING:
            // N?u ngu?i d?ng nh?c v?t ra ngay l?c dang d?t
            if (raw_weight < 300.0f)
            {
                weight_state = WEIGHT_STATE_IDLE;
                break;
            }

            // Ch? d? 1200ms (1.2 gi?y) d? tay bu?ng ho?n to?n v? l? xo Loadcell h?t rung
            if (HAL_GetTick() - settle_start_tick >= 1200)
            {
                // L?c n?y s? c?n d? ? tr?ng th?i tinh tuy?t d?i, ti?n h?nh ph?n lo?i
                if (raw_weight >= 800.0f && raw_weight <= 1350.0f)
                {
                    locked_weight_g   = 1000.0f;
                    detected_package  = PACKAGE_1KG;
                    is_weight_locked  = 1;
                    weight_state      = WEIGHT_STATE_LOCKED;
                }
                else if (raw_weight >= 1650.0f && raw_weight <= 2400.0f)
                {
                    locked_weight_g   = 2000.0f;
                    detected_package  = PACKAGE_2KG;
                    is_weight_locked  = 1;
                    weight_state      = WEIGHT_STATE_LOCKED;
                }
                else
                {
                    // Tr?ng lu?ng n?m ngo?i 2 d?i cho ph?p (v? d? 1.4kg ho?c nhi?u)
                    // Gia h?n th?m 300ms d? c?n l?i
                    settle_start_tick = HAL_GetTick() - 900;
                }
            }
            break;

        case WEIGHT_STATE_LOCKED:
            // ?ANG KH?A: Khi nh?c h?ng ra kh?i c?n (< 200g)
            // T? d?ng m? kh?a cho lu?t ch?y k? ti?p
            if (raw_weight < 200.0f)
            {
                weight_state      = WEIGHT_STATE_IDLE;
            }
            break;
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
		RPR220_Init(30000);
		EdgeFollow_Init(EDGE_SP_LEFT_DEFAULT, EDGE_SP_RIGHT_DEFAULT); // Diem dat bam mep (nen do thuc te)
		HAL_ADCEx_Calibration_Start(&hadc1);
		HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_sensor, NUM_SENSORS);
		HX711_Init(420.0f); // H? s? scale t?m th?i 420.0f
		HX711_Tare(15);     // L?y 15 m?u trung b?nh d? kh?a m?c 0g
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
			if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE))
			{
					__HAL_UART_CLEAR_OREFLAG(&huart1);   // Xoa co tran neu co nhieu tren chan RX
			}
			if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE))
			{
					uint8_t cmd = (uint8_t)(huart1.Instance->DR & 0xFF);
					if (cmd == 'R')
					{
							Motor_Brake();        // Phanh dung xe ngay lap tuc
							HAL_Delay(20);        // Cho dong co dung han
							NVIC_SystemReset();   // Khoi dong lai STM32 tu dau (vao lai Calib)
					}
			}
    // 1. ??C KH?I LU?NG NON-BLOCKING
    // Module HX711 m?c d?nh xu?t d? li?u ? t?c d? 10 Hz (~100ms/m?u).
    // Khi chip chuy?n d?i xong, ch?n DT (PB10) t? k?o v? 0 -> HX711_IsReady() = 1.
    // L?c n?y h?m d?c 1 m?u ch? m?t kho?ng ~40us r?i nh? CPU ngay.
    // -------------------------------------------------------------
    if (HAL_GetTick() - last_hx711_tick >= 100)
    {
        last_hx711_tick = HAL_GetTick();

        if (HX711_IsReady())
        {
            float raw_val = HX711_GetGram(1);

            // Lu?n n?p raw_val v?o h?m x? l? tr?ng th?i
            Process_Weight_Logic(raw_val);

            // C?p nh?t gi? tr? hi?n th? ra m?n h?nh
            if (is_weight_locked)
            {
                current_weight_g = locked_weight_g; // ?? ch?t: hi?n c? d?nh 1000g ho?c 2000g
            }
            else
            {
                current_weight_g = raw_val;          // Chua ch?t: hi?n gi? tr? th?c
            }
        }
    }
			if (tx_ready)
			{
					tx_ready = 0;

					// 1. T?ch ph?n nguy?n v? 1 ch? s? th?p ph?n c?a RPM
					int l_int  = (int)rpm_L;
					int l_frac = (int)((rpm_L - l_int) * 10.0f + 0.5f);
					if (l_frac >= 10) { l_int++; l_frac = 0; }

					int r_int  = (int)rpm_R;
					int r_frac = (int)((rpm_R - r_int) * 10.0f + 0.5f);
					if (r_frac >= 10) { r_int++; r_frac = 0; }

					// 2. T?ch ph?n nguy?n v? th?p ph?n c?a g?c b? l?i u_steer
					int st_int  = (int)u_steer;
					int st_frac = (int)((u_steer - (float)st_int) * 10.0f);
					if (st_frac < 0) st_frac = -st_frac;

					int w_val = (int)current_weight_g;
					int16_t err_01mm = RPR220_Error_To_01mm(line_pos_error);

					// S1,S2,S3,S4,S5,Err,Pack,B_Stat,Steer,Weight,RPM_L,RPM_R,Dist,Err_01mm\n
					// S1,S2,S3,S4,S5,Err,Pack,B_Stat,Steer,Weight,RPM_L,RPM_R,Dist,Err_01mm\n
					// S1,S2,S3,S4,S5,Err,Pack,B_Stat,Steer,Weight,RPM_L,RPM_R,Dist,Err_01mm\n
					int len = sprintf(tx_buffer, "%u,%u,%u,%u,%u,%d,%d,%d,%d.%d,%d,%d.%d,%d.%d,%d,%d\n",
														sensor_norm[0], sensor_norm[1], sensor_norm[2],
														sensor_norm[3], sensor_norm[4],       // Cot 1..5: 5 mat (0-1000)
														line_pos_error,                       // Cot 6: Sai so tho Err
														detected_package,                     // Cot 7: 0=None, 1=1kg, 2=2kg
														(int)mission + 10 * (int)edge_active + 100 * (int)in_curve, // Cot 8: +100 khi vao cua // Cot 8: 3 = bam tam, 13 = bam mep
														st_int, st_frac,                      // Cot 9: Bu lai u_steer
														w_val,                                // Cot 10: Khoi luong (g)
														l_int, l_frac,                        // Cot 11: Banh Trai (RPM)
														r_int, r_frac,                        // Cot 12: Banh Phai (RPM)
														(int)dist_dbg,                        // Cot 13: Quang duong (mm)
														err_01mm);                            // Cot 14: Sai so vi tri (0.1 mm)                          // Cot 14: Sai so vi tri (0.1 mm)
					HAL_UART_Transmit(&huart1, (uint8_t*)tx_buffer, len, 25);
			}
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
