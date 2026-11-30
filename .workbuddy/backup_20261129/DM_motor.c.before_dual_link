#include "DM_motor.h"
#include "can.h"
#include <string.h>
#include "CAN_receive.h"
#include <math.h>

static void DM_Motor_SendMitFrame(uint16_t motor_id, const uint8_t data[8]);
static int float_to_uint(float x, float x_min, float x_max, int bits);
void DM_Motor_Request_Feedback(void);
void DM_Motor_MitCtrl(uint16_t motor_id, float kp, float kd, float tor_ff);

/* 重力补偿标定初值（保守起步）：调试时在 Watch 窗口直接改，立即生效；标定完把最终值写回这里。
   KD=0.10 中等阻尼；肩 A=0.08、肘 A=0.05，都远低于 0.15 上限，
   即使 PHI0 有偏差，上电也不会突然甩一下。标定时按 0.02 一档往上加。 */
volatile float GRAV_KD     = 0.0f;
volatile float GRAV_A2     = 0.0f;
volatile float GRAV_PHI0_2 = -6.2285f;
volatile float GRAV_A1     = 0.0949999988f;
volatile float GRAV_PHI0_1 = -2.3744f;


static int float_to_uint(float x, float x_min, float x_max, int bits) {
    float span = x_max - x_min;
    float offset = x_min;
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

void DM_Motor_Request_Feedback(void)
{
    static const uint8_t enable[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    static uint16_t id = 1u;
    const DMMotor_measure_t *m;

    /* 每次只处理一个电机：bxCAN 只有 3 个发送邮箱，4 个电机在同一轮连发时，
       后面的帧会被丢弃，ID 4 永远排不上队。轮转后每个电机 4 个周期服务一次。 */
    switch (id)
    {
        case 1u: m = get_DM_joint1_motor_measure_point(); break;
        case 2u: m = get_DM_joint2_motor_measure_point(); break;
        case 3u: m = get_DM_joint3_motor_measure_point(); break;
        default: m = get_DM_joint4_motor_measure_point(); break;
    }

    /* 失能的电机补发使能帧；随后按关节发“阻尼 + 重力补偿”MIT 帧。
       ID1 肘 / ID2 肩：τ_ff = −A·cos(pos − PHI0) 前馈；ID3 腕 / ID4 腰：只给阻尼。 */
    if (m->err != 1u)
    {
        DM_Motor_SendMitFrame(id, enable);
    }

    if (id == 2u)   // J2：肩关节
    {
        DM_Motor_MitCtrl(id, 0.0f, GRAV_KD, -GRAV_A2 * cosf(m->pos - GRAV_PHI0_2));
    }
    else if (id == 1u)  // J1：肘关节
    {
        DM_Motor_MitCtrl(id, 0.0f, GRAV_KD, -GRAV_A1 * cosf(m->pos - GRAV_PHI0_1));
    }
    else    /* ID3 腕 / ID4 腰：回转轴无重力矩 */
    {
        DM_Motor_MitCtrl(id, 0.0f, GRAV_KD, 0.0f);
    }

    id++;
    if (id > 4u) id = 1u;
}

/* MIT 帧（kp=0 纯力矩用法）：只发 kd 阻尼 + t_ff 前馈，pos/vel 填中值无意义。
   重力补偿就走这里，每周期算出 τ_ff 传进来，量程自动查本关节参数表。 */
void DM_Motor_MitCtrl(uint16_t motor_id, float kp, float kd, float tor_ff)
{
    const DMMotor_Params_t *p = get_motor_params((uint8_t)motor_id);
    if (p == 0) return;

    uint8_t data[8];
    uint16_t pos  = 32767;                                        /* 16bit 中值 */
    uint16_t vel  = 2047;                                         /* 12bit 中值 */
    uint16_t kp_i = (uint16_t)float_to_uint(kp,     p->KP_MIN, p->KP_MAX, 12);
    uint16_t kd_i = (uint16_t)float_to_uint(kd,     p->KD_MIN, p->KD_MAX, 12);
    uint16_t t_i  = (uint16_t)float_to_uint(tor_ff, p->T_MIN,  p->T_MAX,  12);

    data[0] = (uint8_t)(pos >> 8);
    data[1] = (uint8_t)(pos & 0xFF);
    data[2] = (uint8_t)(vel >> 4);
    data[3] = (uint8_t)(((vel & 0xF) << 4) | (kp_i >> 8));
    data[4] = (uint8_t)(kp_i & 0xFF);
    data[5] = (uint8_t)(kd_i >> 4);
    data[6] = (uint8_t)(((kd_i & 0xF) << 4) | (t_i >> 8));
    data[7] = (uint8_t)(t_i & 0xFF);

    DM_Motor_SendMitFrame(motor_id, data);
}

/* 达妙电机反馈是“收到控制帧后的响应”，这里周期发 MIT 帧来请求反馈。 */
static void DM_Motor_SendMitFrame(uint16_t motor_id, const uint8_t data[8])
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t tx_mailbox;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0u) return;

    tx_header.StdId = motor_id;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8u;

    HAL_CAN_AddTxMessage(&hcan1, &tx_header, (uint8_t *)data, &tx_mailbox);
}
