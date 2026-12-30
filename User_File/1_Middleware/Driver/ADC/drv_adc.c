/* Pure 的 ADC1 循环 DMA。只处理已配置的 16 位电池电压通道。 */
#include "drv_adc.h"

Struct_ADC_Manage_Object ADC1_Manage_Object;

bool ADC_Init(ADC_HandleTypeDef *hadc, uint16_t samples)
{
    Struct_ADC_Manage_Object *adc = &ADC1_Manage_Object;
    if (hadc != &hadc1 || !samples || samples > ADC_BUFFER_SIZE || !hadc->DMA_Handle) {
        return false;
    }
    if (adc->ADC_Handler) {
        return adc->sample_count == samples;
    }
    if (HAL_ADCEx_Calibration_Start(hadc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK) {
        return false;
    }
    adc->sample_count = samples;
    adc->ADC_Handler = hadc;
    adc->valid = false;
    if (HAL_ADC_Start_DMA(hadc, (uint32_t *)adc->ADC_Data, samples) != HAL_OK) {
        adc->ADC_Handler = NULL;
        return false;
    }
    return true;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    Struct_ADC_Manage_Object *adc = &ADC1_Manage_Object;
    if (!hadc || hadc != adc->ADC_Handler) return;
    /* 回绕后 DMA 已在写前半段，不能等到整块完成才去读前半段。 */
    uint32_t sum = 0;
    for (uint16_t i = 0; i < adc->sample_count / 2; ++i) sum += adc->ADC_Data[i];
    adc->first_sum = sum;
    adc->half_ready = true;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    Struct_ADC_Manage_Object *adc = &ADC1_Manage_Object;
    if (hadc && hadc == adc->ADC_Handler && (adc->half_ready || adc->sample_count == 1u)) {
        uint32_t sum = adc->first_sum;
        adc->half_ready = false;
        for (uint16_t i = adc->sample_count / 2; i < adc->sample_count; ++i) {
            sum += adc->ADC_Data[i];
        }
        adc->average = (uint16_t)(sum / adc->sample_count);
        adc->updated_ms = HAL_GetTick();
        adc->valid = true;
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == ADC1_Manage_Object.ADC_Handler) {
        ADC1_Manage_Object.valid = false;
        ADC1_Manage_Object.half_ready = false;
    }
}

bool ADC_Average(const Struct_ADC_Manage_Object *adc, uint16_t *out)
{
    if (!adc || !out || !adc->valid) {
        return false;
    }
    /* 停止 DMA 时不一定会有错误回调，不能将旧电压继续用于加热功率补偿。 */
    uint32_t updated = adc->updated_ms;
    uint16_t raw = adc->average;
    if (HAL_GetTick() - updated >= ADC_AVERAGE_TIMEOUT_MS || !adc->valid) return false;
    *out = raw;
    return true;
}
