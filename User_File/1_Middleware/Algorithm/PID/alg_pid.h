#ifndef DM02_ALG_PID_H
#define DM02_ALG_PID_H

#include <stdbool.h>

/* 每个控制环使用一个独立实例。用指定成员初始化参数，其余成员置零。
 * 例如速度环的目标与反馈都用 rad/s，输出可用电调的电流指令刻度。 */
typedef struct {
    float kp, ki, kd;
    float integral_limit; /* 积分项的绝对上限，与输出同单位，0 表示关闭积分 */
    float output_limit;   /* 输出的绝对上限，必须大于 0，且不能超过执行器允许值 */

    /* 运行状态，由 alg_pid_step 更新。 */
    float integral;
    float previous_measurement;
    bool has_measurement;
} alg_pid_t;

/* 清空积分和微分历史，保留参数。电机掉线、失能或切换控制模式时调用。 */
void alg_pid_reset(alg_pid_t *pid);

/* dt_s 为两次采样间隔，单位秒。目标和反馈必须同单位，位置环应先处理角度跨圈。
 * 失败时返回 false、清空历史并将可写输出置零，调用者应停止本次闭环控制。 */
bool alg_pid_step(alg_pid_t *pid, float target, float measured, float dt_s, float *out);

/* Pure 的 Class_PID。限幅为 0 表示不限幅，和上面的电机专用接口分别使用。
 * 变速积分从 variable_a 到 variable_b 线性降为零，两者为零时关闭。
 * separate 非零时，误差绝对值达到阈值即清积分。kf 乘以每拍目标增量。 */
typedef struct {
    float kp, ki, kd, kf, integral_limit, output_limit;
    float dead_zone, variable_a, variable_b, separate;
    bool derivative_on_measurement;
    float integral, previous_measurement, previous_error, previous_target;
} alg_pure_pid_t;

void alg_pure_pid_reset(alg_pure_pid_t *pid);
bool alg_pure_pid_step(alg_pure_pid_t *pid, float target, float measured, float dt_s, float *out);

#endif
