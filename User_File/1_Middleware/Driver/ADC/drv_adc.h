#ifndef DM02_DRV_ADC_H
#define DM02_DRV_ADC_H

#include "adc.h"
#include <stdbool.h>

#define ADC_BUFFER_SIZE 128u
#define ADC_AVERAGE_TIMEOUT_MS 100u
typedef struct Struct_ADC_Manage_Object {
    ADC_HandleTypeDef *ADC_Handler;
    _Alignas(4) volatile uint16_t ADC_Data[ADC_BUFFER_SIZE];
    uint16_t sample_count;
    uint32_t first_sum;
    bool half_ready;
    volatile uint16_t average;
    volatile uint32_t updated_ms;
    volatile bool valid;
} Struct_ADC_Manage_Object;

extern Struct_ADC_Manage_Object ADC1_Manage_Object;
bool ADC_Init(ADC_HandleTypeDef *hadc, uint16_t samples);
bool ADC_Average(const Struct_ADC_Manage_Object *adc, uint16_t *out);
#endif
