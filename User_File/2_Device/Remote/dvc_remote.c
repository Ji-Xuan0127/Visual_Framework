/* 移植自 RC_Chassis_11.2 / 2_Device/Remote/dvc_remote.c 和
 * 4_Task/tsk_chassis_action.cpp。原 Remote_callback 的 11 位解包由 dvc_sbus 完成，
 * 不再启动第二套 UART5 DMA。保留原功能顺序、圆形死区和左右杆方向。 */
#include "dvc_remote.h"

#include <math.h>

bool remote_read(const remote_config_t *cfg, const sbus_t *sbus, uint32_t now_ms,
                 remote_control_t *out)
{
    if (!out) {
        return false;
    }
    *out = (remote_control_t){0};
    if (!cfg || !sbus_online(sbus, now_ms) || now_ms - sbus->last_good_ms >= cfg->timeout_ms ||
        !cfg->dead_zone || cfg->dead_zone >= cfg->stick_range ||
        !isfinite(cfg->angle_scale) || cfg->angle_scale < 1.0f) {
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
    out->swa = ch[cfg->swa - 1];
    out->swb = ch[cfg->swb - 1];
    out->swc = ch[cfg->swc - 1];
    out->swd = ch[cfg->swd - 1];

    float dx = (out->left_x - cfg->left_x_mid) * cfg->left_x_dir;
    float dy = (out->left_y - cfg->left_y_mid) * cfg->left_y_dir;
    float turn = (out->right_x - cfg->right_x_mid) * cfg->right_x_dir;
    float mag = sqrtf(dx * dx + dy * dy);
    if (mag >= cfg->dead_zone) {
        float scale = fmaxf(mag, cfg->stick_range);
        out->x = dx / scale;
        out->y = dy / scale;
    }
    if (fabsf(turn) >= cfg->dead_zone) {
        out->turn = turn / fmaxf(fabsf(turn), cfg->stick_range);
    }
    out->neutral = mag < cfg->dead_zone && fabsf(turn) < cfg->dead_zone;
    out->heading_rad = (out->right_y - cfg->right_y_mid) * cfg->right_y_dir / cfg->angle_scale;
    int enable = (out->swa - cfg->switch_mid) * cfg->swa_dir;
    out->enabled = enable > 0;
    out->released = enable < 0;
    out->fixed_heading = (out->swb - cfg->switch_mid) * cfg->swb_dir >= 0;
    return true;
}
