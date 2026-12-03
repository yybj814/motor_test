/*
 * Change Logs:
 * Date            Author          Notes
 * 2023-08-23      ChuShicheng     first version
 * 2026-11-28      星燕雪球        移植为 STM32H723 裸机版本:
 *                                 静态池分配,删除 RTOS 依赖、离线检测、日志及超电相关内容
 */
#include <string.h>
#include "dji_motor.h"
#include "can.h"

#define DJI_MOTOR_CNT 14             // 最大可注册电机数
/* 滤波系数设置为1的时候即关闭滤波 */
#define SPEED_SMOOTH_COEF 0.85f      // 最好大于0.85
#define CURRENT_SMOOTH_COEF 0.9f     // 必须大于0.9
#define ECD_ANGLE_COEF_DJI 0.043945f // (360/8192),将编码器值转化为角度制
#define RPM_2_ANGLE_PER_SEC 6.0f     // rpm -> 度/秒 (360/60)

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,内存由静态池分配 */
static dji_motor_object_t dji_motor_pool[DJI_MOTOR_CNT] = {0};
static dji_motor_object_t *dji_motor_obj[DJI_MOTOR_CNT] = {NULL};

/**
 * @brief 发送帧:同一组电机共用一帧控制报文,至多4个电机
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020:0x1ff,0x2ff
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 */
struct dji_msg
{
    CAN_HandleTypeDef *can; // 该帧使用的 CAN 句柄
    uint32_t id;
    uint8_t data[8];
};

/* 当前使用单条 CAN 总线,三帧控制报文分别为 0x1FF/0x200/0x2FF */
static struct dji_msg send_msg[3] =
{
    [0] = {.id = 0x1FF},
    [1] = {.id = 0x200},
    [2] = {.id = 0x2FF},
};

/* 3个用于确认是否有电机注册到对应分组的标志位,防止发送空帧 */
static uint8_t sender_enable_flag[3] = {0};

/**
 * @brief 根据电调/拨码开关上的ID,根据说明书的默认id分配方式计算发送id,
 *        并对电机进行分组以便处理多电机控制命令
 * @return 0 成功, -1 不支持的电机类型
 */
static int motor_send_grouping(dji_motor_object_t *motor)
{
    uint8_t motor_id = 0; // 电机实际ID，如1,2,3,4
    uint8_t motor_send_num = 0;
    uint8_t motor_group = 0;

    switch (motor->motor_type)
    {
    case M2006:
    case M3508:
        motor_id = motor->rx_id - 0x200; // 下标从零开始,先减一方便赋值
        if (motor_id <= 4)               // ID 1-4 使用 0x200 控制帧
        {
            motor_send_num = motor_id - 1;
            motor_group = 1;
        }
        else // ID 5-8 使用 0x1FF 控制帧
        {
            motor_send_num = motor_id - 5;
            motor_group = 0;
        }
        break;

    case GM6020:
        motor_id = motor->rx_id - 0x204; // 下标从零开始,先减一方便赋值
        if (motor_id <= 4)               // ID 1-4 使用 0x1FF 控制帧
        {
            motor_send_num = motor_id - 1;
            motor_group = 0;
        }
        else // ID 5-8 使用 0x2FF 控制帧
        {
            motor_send_num = motor_id - 5;
            motor_group = 2;
        }
        break;

    default: // 其他电机不应该在这里注册
        return -1;
    }

    send_msg[motor_group].can = motor->can; // 记录该组使用的 CAN 句柄
    sender_enable_flag[motor_group] = 1;    // 置位发送标志,防止发送空帧
    motor->message_num = motor_send_num;
    motor->send_group = motor_group;

    return 0;
}

/**
 * @brief 根据接收到的报文对电机反馈进行解析
 *
 * @param motor 收到数据的电机实例
 * @param data  接收到的报文数据
 */
static void decode_dji_motor(dji_motor_object_t *motor, uint8_t *data)
{
    uint8_t *rxbuff = data;
    dji_motor_measure_t *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_rpm = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_rpm + SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];
    measure->speed_rad = (int16_t)((float)measure->speed_rpm * 0.10472f); // 转子转速 rad/s

    // 多圈角度计算,前提是假设两次采样间电机转过的角度小于180°,自己画个图就清楚计算过程了
    if (measure->ecd - measure->last_ecd > 4096)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -4096)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
}

/**
 * @brief 电机反馈报文接收回调函数,该函数被 FDCAN 接收中断调用
 *
 * @param can  接收到报文的 FDCAN 句柄
 * @param id   接收到的报文的标准 ID
 * @param data 接收到的报文的数据
 */
void dji_motot_rx_callback(CAN_HandleTypeDef *can,uint32_t id, uint8_t *data)
{
    // 找到对应的实例后再调用decode_dji_motor进行解析
    for (size_t i = 0; i < idx; ++i)
    {
        if (dji_motor_obj[i]->can == can && dji_motor_obj[i]->rx_id == id)
        {
            decode_dji_motor(dji_motor_obj[i], data);
        }
    }
}

void dji_motor_relax(dji_motor_object_t *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void dji_motor_enable(dji_motor_object_t *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

/**
 * @brief 运算所有电机实例的控制器,发送控制报文,需要周期性调用
 */
void dji_motor_control(void)
{
    dji_motor_object_t *motor;
    uint8_t group, num; // 电机组号和组内编号
    int16_t set = 0;    // 电机控制器计算得到的输出值

    // 遍历所有电机实例,运行控制算法并填入报文
    for (size_t i = 0; i < idx; ++i)
    {
        motor = dji_motor_obj[i];

        set = motor->control(motor); // 调用注册时传入的电机控制接口

        // 分组填入发送数据
        group = motor->send_group;
        num = motor->message_num;
        send_msg[group].data[2 * num] = (uint8_t)(set >> 8);   // 一拖四电流控制
        send_msg[group].data[2 * num + 1] = (uint8_t)(set & 0x00FF);

        // 若该电机处于停止状态,直接将buff置零
        if (motor->stop_flag == MOTOR_STOP)
        {
            memset(send_msg[group].data + 2 * num, 0, 2);
        }
    }

    // 遍历flag,检查是否要发送这一帧报文
    for (size_t i = 0; i < 3; ++i)
    {
        if (sender_enable_flag[i])
        {
            CAN_SendStdMsg( send_msg[i].id, send_msg[i].data);
        }
    }
}

/**
 * @brief 电机初始化,返回一个电机实例
 * @param config 电机初始化配置(can/motor_type/rx_id/control 等字段)
 * @return dji_motor_object_t* 成功返回静态池中的实例,失败返回 NULL
 */
dji_motor_object_t *dji_motor_register(dji_motor_object_t *config)
{
    dji_motor_object_t *object;

    if (config == NULL || config->can == NULL || config->control == NULL)
    {
        return NULL;
    }

    if (idx >= DJI_MOTOR_CNT)
    {
        return NULL; // 静态池已满
    }

    object = &dji_motor_pool[idx];
    memset(object, 0, sizeof(dji_motor_object_t));

    // 对接初始化配置
    object->can = config->can;                 // 电机挂载的 FDCAN 句柄
    object->motor_type = config->motor_type;   // 6020 or 2006 or 3508
    object->rx_id = config->rx_id;             // 电机接收报文的ID
    object->control = config->control;         // 电机控制器执行
    object->controller = config->controller;   // 用户自定义控制器上下文

    // 电机分组,因为至多4个电机可以共用一帧CAN控制报文
    if (motor_send_grouping(object) != 0)
    {
        return NULL; // 不支持的电机类型
    }

    dji_motor_enable(object);
    dji_motor_obj[idx++] = object;
    return object;
}
