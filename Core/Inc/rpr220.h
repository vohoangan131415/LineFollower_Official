#ifndef INC_RPR220_H_
#define INC_RPR220_H_

#include "main.h"

#define NUM_SENSORS             5
#define T_CALIB_DEFAULT_MS      30000   // Tang lên 30 giây d? thong th? quét 5 m?t[cite: 3]
#define TIM2_STEP_MS            2       // Chu k? ng?t TIM2 (2 ms/tick)[cite: 3]
#define NOISE_THRESHOLD         180      // Ngu?ng c?t nhi?u n?n tr?ng (thang 0..1000)
#define MIN_SPAN                150     // Ð? tuong ph?n t?i thi?u gi?a v?ch den và n?n tr?ng[cite: 3, 4]

/**
 * @brief  Kh?i t?o c?m bi?n và cài d?t th?i gian T_calib
 * @param  t_calib_ms: Th?i gian l?y m?u calib (ms). Truy?n 0 s? l?y m?c d?nh 30000 ms[cite: 3, 4].
 */
void RPR220_Init(uint32_t t_calib_ms);

/**
 * @brief  Th?c hi?n chu?n hóa min-max theo chu k? ng?t 2 ms
 * @param  raw_adc: M?ng 5 giá tr? ADC thô t? DMA[cite: 3]
 * @return 0: Ðang trong th?i gian T_calib
 *         1: Ðã d? th?i gian T_calib, hoàn t?t quét min-max[cite: 3]
 */
uint8_t RPR220_Calibrate_Process(volatile uint16_t *raw_adc);

/**
 * @brief  Chu?n hóa tín hi?u và tính sai s? v? trí Centroid (-2000 d?n +2000)
 * @param  raw_adc: M?ng giá tr? ADC thô t? DMA[cite: 3]
 * @param  norm_out: M?ng nh?n giá tr? dã chu?n hóa (0 -> 1000) d? truy?n UART lên MATLAB[cite: 3]
 * @return Sai s? v? trí Err (don v? thô)[cite: 3]
 */
int16_t RPR220_Get_Error(volatile uint16_t *raw_adc, volatile uint16_t *norm_out);

/**
 * @brief  Quy d?i sai s? Centroid sang don v? 0.1 mm (ví d?: 30 = +3.0 mm, -30 = -3.0 mm)
 * @param  err_unit: Giá tr? tr? v? t? RPR220_Get_Error()
 * @return Ð? l?ch v? trí th?c t? tính b?ng 0.1 mm
 */
int16_t RPR220_Error_To_01mm(int16_t err_unit);
#endif /* INC_RPR220_H_ */