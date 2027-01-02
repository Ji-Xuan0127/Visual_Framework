/* 移植自 RC_Chassis_11.2 / 2_Device/Remote/dvc_remote.c 和
 * 4_Task/tsk_chassis_action.cpp。原 Remote_callback 的 11 位解包由 dvc_sbus 完成，
 * 不再启动第二套 UART5 DMA。保留原功能顺序、圆形死区和左右杆方向。 */
#include "dvc_remote.h"
#ifdef DM02_GENERATED
#include "app_config.h"
#endif

#include <math.h>

bool remote_read(const remote_config_t *cfg, const sbus_t *sbus, uint32_t now_ms,
                 remote_control_t *out)
{
    if (!out) {
        return false;
    }
    *out = (remote_control_t){0};
    if (!cfg || !sbus || !cfg->swa || cfg->swa > 16 ||
        !cfg->dead_zone || cfg->dead_zone >= cfg->stick_range ||
        !isfinite(cfg->angle_scale) || cfg->angle_scale < 1.0f) {
        return false;
    }
    /* 通道缓存只由有效帧更新。离线时只保留 SWA 刻度供观察，
     * 不计算使能、释放或运动指令，避免把掉线当成一次拨动。 */
    out->swa = sbus->channels[cfg->swa - 1];
    if (!sbus_online(sbus, now_ms) || now_ms - sbus->last_good_ms >= cfg->timeout_ms) {
        return false;
    }
    const uint8_t channels[] = {cfg->right_x, cfg->left_y, cfg->right_y, cfg->left_x,
                                cfg->vra, cfg->vrb, cfg->swa, cfg->swb, cfg->swc, cfg->swd};
    uint32_t used = 0;
    for (unsigned i = 0; i < sizeof channels; ++i) {
        uint8_t ch = channels[i];
        if (!ch || ch > 16 || (used & (1u << ch))) {
            return false;
        }
        used |= 1u << ch;
    }
    const uint16_t *ch = sbus->channels;
    out->right_x = ch[cfg->right_x - 1];
    out->left_y = ch[cfg->left_y - 1];
    out->right_y = ch[cfg->right_y - 1];
    out->left_x = ch[cfg->left_x - 1];
    out->vra = ch[cfg->vra - 1];
    out->vrb = ch[cfg->vrb - 1];
    out->swb = ch[cfg->swb - 1];
    out->swc = ch[cfg->swc - 1];
    out->swd = ch[cfg->swd - 1];

    float dx = (out->left_x - cfg->left_x_mid) * cfg->left_x_dir;
    float dy = (out->left_y - cfg->left_y_mid) * cfg->left_y_dir;
    float mag = sqrtf(dx * dx + dy * dy);
    if (mag >= cfg->dead_zone) {
        /* 原车的平移限幅放在底盘逆解中，保留两轴的比例。 */
#if APP_CHASSIS_DEFAULT
        float scale = cfg->stick_range;
#else
        float scale = fmaxf(mag, cfg->stick_range);
#endif
        out->x = dx / scale;
        out->y = dy / scale;
    }
    /* 右 Y 直接指定目标航向，不按持杆时间累加。 */
    float offset = (out->right_y - cfg->right_y_mid) * cfg->right_y_dir;
#if APP_CHASSIS_DEFAULT
    /* 原车右 Y 没有摇杆死区，航向误差死区由外环处理。 */
    out->heading_rad = offset / 4.3139f * (3.14159265359f / 180.0f);
#else
    if (fabsf(offset) >= cfg->dead_zone) {
        out->heading_rad = offset / cfg->angle_scale;
    }
#endif
    out->neutral = mag < cfg->dead_zone && fabsf(offset) < cfg->dead_zone;
    int enable = (out->swa - cfg->switch_mid) * cfg->swa_dir;
    out->enabled = enable > 0;
#if APP_CHASSIS_DEFAULT
    out->released = !out->enabled;
#else
    out->released = enable < 0;
#endif
    return true;
}
