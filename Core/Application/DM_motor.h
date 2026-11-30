#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "main.h"
#include "struct_typedef.h"
#include "CAN_receive.h"

/* ==================== 重力补偿标定区（运行时可调） ====================
 * 标定期间在 Keil 调试器 Watch 窗口直接改，改完立即生效，不用重新编译；
 * 断电后恢复 DM_motor.c 里的初值，标定完成后把最终值写回初值即可。
 *
 * 主手电机：ID1=肘，ID2=肩，ID3=腕，ID4=腰（对应机械臂 raw_ecd 交叉映射）。
 * 腕、腰是回转轴，重力矩为 0，只给阻尼。
 *
 * 关键：大臂和小臂串联，小臂的重力矩取决于“大臂+小臂”的合成角：
 *     η = 肩pos + GRAV_ELBOW_DIR · 肘pos
 * 肘和肩的小臂项都用 η，否则转肩时肘就托不住（有的角度掉、有的角度翘）：
 *     肘: τ = −A1 ·cos(η − PHI0_1)
 *     肩: τ = −A2 ·cos(肩pos − PHI0_2) − A22·cos(η − PHI0_22)
 *
 * 标定顺序：
 *   1) A1=A2=A22=0，KD 先给 0.05~0.1；
 *   2) 定 GRAV_ELBOW_DIR 和 PHI0_1：小臂摆水平，在肩的两个不同位置各读一组
 *      (肩pos, 肘pos)，DIR = (肩2−肩1)/(肘1−肘2)，结果应为 +1 或 −1；
 *      PHI0_1 = 肩pos + DIR·肘pos（小臂水平时 η 不变，哪组都一样）；
 *   3) 小臂水平，从小往大加 A1 到不掉；往上翘就把 A1 取负；
 *   4) 大臂水平，加 A2；再把肘弯 90° 加 A22（PHI0_22 填成和 PHI0_1 相同）。
 *      理论上 A22 应接近 A1，分开给是为了留微调余量；
 *   5) 最后调 KD。H3510 持续输出别长期超过 0.15，超了看 T_Rotor 温度。
 * KD 只产生速度阻尼，静止时不出力；托不住是正常的，靠 A 托。 */
extern volatile float GRAV_KD;        /* 四关节共用阻尼，0.05~0.3 之间试 */
extern volatile float GRAV_A1;        /* 小臂项幅值（肘用它，肩的 A22 通常取相近值） */
extern volatile float GRAV_PHI0_1;    /* 小臂水平时的合成角 η（rad） */
extern volatile float GRAV_ELBOW_DIR; /* 合成角里肘的符号：+1.0 或 −1.0 */
extern volatile float GRAV_A2;        /* 肩：大臂项幅值 */
extern volatile float GRAV_PHI0_2;    /* 肩：大臂水平时的肩 pos（rad） */
extern volatile float GRAV_A22;       /* 肩：小臂项幅值（先置 0，最后标） */
extern volatile float GRAV_PHI0_22;   /* 肩：小臂项相位，通常 = PHI0_1 */

void DM_Motor_Request_Feedback(void);
void DM_Motor_MitCtrl(uint16_t motor_id, float kp, float kd, float tor_ff);

#endif /* DM_MOTOR_H */
