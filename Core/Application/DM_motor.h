#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "main.h"
#include "struct_typedef.h"
#include "CAN_receive.h"

/* ==================== 重力补偿标定区 ====================
 * 主手电机：ID1=肘，ID2=肩，ID3=腕，ID4=腰（对应机械臂 raw_ecd 交叉映射）。
 * 腕、腰是回转轴，重力矩为 0，只给阻尼。
 *
 * 大臂和小臂串联，小臂的重力矩取决于“大臂+小臂”的合成角：
 *     η = 肩pos + GRAV_ELBOW_DIR · 肘pos
 * 肘和肩的小臂项都用 η，否则转肩时肘托不住（有的角度掉、有的角度翘）：
 *     肘: τ = −A1 ·cos(η − PHI0_1)
 *     肩: τ = −A2 ·cos(肩pos − PHI0_2) − A22·cos(η − PHI0_22)
 *
 * 实测记录（2026-11-30）：
 *   两姿势 θs/θe = (-4.5703,-2.3550) / (-6.2079,-4.1133)，DIR 拟合 -0.93 → 取 -1；
 *   η = -2.2152 / -2.0947（相差 6.9°，摆水平有误差），取平均 -2.155。
 *   肩的 A2 实测符号为负；A2=0.3 连续顶住会过温，工作值 -0.15。
 *
 * 重新标定：改下面的值 → 重新编译下载。
 * H3510 持续输出别长期超过 0.15，盯 T_Mos ≤70°C、T_Rotor ≤80°C。 */
#define GRAV_KD         0.011f   /* 四关节共用阻尼 */
#define GRAV_A1         0.09f    /* 小臂项幅值（肘用它，肩的 A22 取相近值） */
#define GRAV_PHI0_1     -2.155f  /* 小臂水平时的合成角 η（rad） */
#define GRAV_ELBOW_DIR  -1.0f    /* 合成角里肘的符号：+1 或 -1 */
#define GRAV_A2         -0.15f   /* 肩：大臂项幅值 */
#define GRAV_PHI0_2     -6.2285f /* 肩：大臂水平时的肩 pos（rad） */
#define GRAV_A22        -0.09f   /* 肩：小臂项幅值 */
#define GRAV_PHI0_22    -2.155f  /* 肩：小臂项相位，= PHI0_1 */

void DM_Motor_Request_Feedback(void);
void DM_Motor_MitCtrl(uint16_t motor_id, float kp, float kd, float tor_ff);

#endif /* DM_MOTOR_H */
