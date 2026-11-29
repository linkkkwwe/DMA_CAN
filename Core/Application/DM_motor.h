#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "main.h"
#include "struct_typedef.h"
#include "CAN_receive.h"

/* ==================== 重力补偿标定区（运行时可调） ====================
 * 标定期间在 Keil 调试器 Watch 窗口直接改下面 5 个变量，改完立即生效，
 * 不用重新编译、不用重新下载。断电后恢复 DM_motor.c 里的初值；
 * 标定完成后把最终值写回 DM_motor.c 的初值即可（想彻底固定就改回 #define）。
 *
 * J1(肘)/J2(肩) 用 τ_ff = −A·cos(pos − PHI0) 前馈；J3(腕)/J4(腰) 回转轴只给阻尼。
 * PHI0 = 连杆摆到水平时读到的 DMMotor_jointN.pos；
 * A 从 0 起逐步加大，直到水平位置松手不下垂；方向反了就把 A 取负。
 * H3510 持续输出留余量，A 建议不超过 0.15，超了会发热。
 * KD 只产生速度阻尼，静止时不出力；托不住是正常的，靠 A 托。 */
extern volatile float GRAV_KD;        /* 四关节共用阻尼，0.05~0.3 之间试 */
extern volatile float GRAV_A2;        /* 肩（ID2）重力补偿幅值 */
extern volatile float GRAV_PHI0_2;    /* 肩（ID2）连杆水平时的 pos（rad） */
extern volatile float GRAV_A1;        /* 肘（ID1）重力补偿幅值 */
extern volatile float GRAV_PHI0_1;    /* 肘（ID1）连杆水平时的 pos（rad） */

void DM_Motor_Request_Feedback(void);
void DM_Motor_MitCtrl(uint16_t motor_id, float kp, float kd, float tor_ff);

#endif /* DM_MOTOR_H */
