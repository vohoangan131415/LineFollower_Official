#include "rpr220.h"

static uint16_t sensor_min[NUM_SENSORS];
static uint16_t sensor_max[NUM_SENSORS];

// M?t 0 (Bên Ph?i: +2000) -> M?t 2 (Gi?a: 0) -> M?t 4 (Bên Trái: -2000)[cite: 4]
static const int16_t weights[NUM_SENSORS] = {2000, 1000, 0, -1000, -2000};
static int16_t last_line_error = 0;

static uint32_t target_calib_ticks = 0;
static uint32_t current_calib_ticks = 0;
static uint8_t  is_calibrated = 0;

// =========================================================================
// B?NG CALIB TH?C NGHI?M (5 M?C TRÊN THU?C: -6 mm, -3 mm, 0 mm, +3 mm, +6 mm)
// Sau khi do xong, thay 5 s? trong cal_err_unit[] b?ng giá tr? Err d?c trên MATLAB
// =========================================================================
// B?NG CALIB TH?C NGHI?M TRÍCH XU?T T? LU?T RÊ V?CH 26 MM:
// Các m?c v? trí: -6.0 mm, -3.0 mm, 0.0 mm, +3.0 mm, +6.0 mm
#define CAL_POINTS 9
static const int16_t cal_pos_01mm[CAL_POINTS] = {-260,  -130,  -65,  -32,   0,   32,   65,  130,  260};
static const int16_t cal_err_unit[CAL_POINTS] = {-2000, -1000, -500, -250,  0,  250,  500, 1000, 2000};

void RPR220_Init(uint32_t t_calib_ms)
{
    for (uint8_t i = 0; i < NUM_SENSORS; i++)
    {
        sensor_min[i] = 4095;
        sensor_max[i] = 0;
    }
    last_line_error = 0;
    is_calibrated = 0;
    current_calib_ticks = 0;

    if (t_calib_ms == 0)
    {
        t_calib_ms = T_CALIB_DEFAULT_MS;
    }
    target_calib_ticks = t_calib_ms / TIM2_STEP_MS;
}

uint8_t RPR220_Calibrate_Process(volatile uint16_t *raw_adc)
{
    if (is_calibrated) return 1;

    for (uint8_t i = 0; i < NUM_SENSORS; i++)
    {
        if (raw_adc[i] < sensor_min[i]) sensor_min[i] = raw_adc[i];
        if (raw_adc[i] > sensor_max[i]) sensor_max[i] = raw_adc[i];
    }

    current_calib_ticks++;
    if (current_calib_ticks >= target_calib_ticks)
    {
        is_calibrated = 1;
        return 1;
    }

    return 0;
}

int16_t RPR220_Get_Error(volatile uint16_t *raw_adc, volatile uint16_t *norm_out)
{
    if (!is_calibrated) return 0;

    // 1. Chu?n hóa t?ng m?t v? thang 0 -> 1000[cite: 4]
    for (uint8_t i = 0; i < NUM_SENSORS; i++)
    {
        uint16_t raw = raw_adc[i];
        if (raw < sensor_min[i]) raw = sensor_min[i];
        if (raw > sensor_max[i]) raw = sensor_max[i];

        uint16_t span = sensor_max[i] - sensor_min[i];
        if (span > MIN_SPAN)
        {
            norm_out[i] = (uint16_t)(((uint32_t)(raw - sensor_min[i]) * 1000) / span);
        }
        else
        {
            norm_out[i] = 0;
        }
    }

    // 2. Tính Centroid v?i ngu?ng n?n 25[cite: 4]
    int32_t weighted_sum = 0;
    int32_t sum_norm = 0;

    for (uint8_t i = 0; i < NUM_SENSORS; i++)
    {
        if (norm_out[i] > NOISE_THRESHOLD)
        {
            int32_t val = (int32_t)norm_out[i] - NOISE_THRESHOLD;
            weighted_sum += val * weights[i];
            sum_norm += val;
        }
    }

    // 3. C?p nh?t v? trí sai s?[cite: 4]
    if (sum_norm > 180)
    {
        last_line_error = (int16_t)(weighted_sum / sum_norm);
    }

    return last_line_error;
}

int16_t RPR220_Error_To_01mm(int16_t err_unit)
{
    // T? d?ng x? lý c? 2 chi?u tang d?n ho?c gi?m d?n c?a b?ng cal_err_unit
    if (cal_err_unit[0] < cal_err_unit[CAL_POINTS - 1])
    {
        if (err_unit <= cal_err_unit[0]) return cal_pos_01mm[0];
        if (err_unit >= cal_err_unit[CAL_POINTS - 1]) return cal_pos_01mm[CAL_POINTS - 1];

        for (uint8_t i = 0; i < CAL_POINTS - 1; i++)
        {
            if (err_unit >= cal_err_unit[i] && err_unit <= cal_err_unit[i + 1])
            {
                int32_t de = (int32_t)cal_err_unit[i + 1] - cal_err_unit[i];
                int32_t dx = (int32_t)cal_pos_01mm[i + 1] - cal_pos_01mm[i];
                if (de == 0) return cal_pos_01mm[i];
                return (int16_t)(cal_pos_01mm[i] + ((int32_t)(err_unit - cal_err_unit[i]) * dx) / de);
            }
        }
    }
    else
    {
        if (err_unit >= cal_err_unit[0]) return cal_pos_01mm[0];
        if (err_unit <= cal_err_unit[CAL_POINTS - 1]) return cal_pos_01mm[CAL_POINTS - 1];

        for (uint8_t i = 0; i < CAL_POINTS - 1; i++)
        {
            if (err_unit <= cal_err_unit[i] && err_unit >= cal_err_unit[i + 1])
            {
                int32_t de = (int32_t)cal_err_unit[i + 1] - cal_err_unit[i];
                int32_t dx = (int32_t)cal_pos_01mm[i + 1] - cal_pos_01mm[i];
                if (de == 0) return cal_pos_01mm[i];
                return (int16_t)(cal_pos_01mm[i] + ((int32_t)(err_unit - cal_err_unit[i]) * dx) / de);
            }
        }
    }
    return 0;
}