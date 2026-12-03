//
// Created by 星燕雪球 on 2026/11/28.
//

#ifndef MAGAZINE_TEST_DJI_MOTOR_H
#define MAGAZINE_TEST_DJI_MOTOR_H

#include "stm32f4xx_hal.h"

/* 电机类型(原 motor_def.h 中本模块所需部分) */
typedef enum
{
    M2006 = 0,
    M3508,
    GM6020,
} motor_type_e;

/* 电机启停标志 */
typedef enum
{
    MOTOR_STOP = 0,
    MOTOR_ENALBED,
} motor_working_type_e;

/**
 * @brief DJI motor feedback
 */
typedef struct
{
    /* 以下是处理得出的数据 */
    float angle_single_round; // 单圈角度
    float speed_aps;          // 角速度,单位为:度/秒
    float total_angle;        // 总角度,注意方向
    int32_t total_round;      // 总圈数,注意方向
    float target;             // 目标值(输出轴扭矩/速度/角度(单位度))

    /* 以下是电调直接回传的数据 */
    uint16_t ecd;         // 0-8191
    uint16_t last_ecd;    // 上一次读取的编码器值
    int16_t speed_rpm;    // 电机的转速值
    int16_t speed_rad;    // 转子转速,单位:rad/s
    int16_t real_current; // 实际转矩电流
    uint8_t temperature;  // Celsius
} dji_motor_measure_t;

/**
 * @brief DJI intelligent motor typedef
 */
typedef struct dji_motor_object
{
    CAN_HandleTypeDef *can;    // 电机挂载的 FDCAN 句柄
    dji_motor_measure_t measure; // 电机测量值

    uint32_t tx_id; // 发送id(主发)
    uint32_t rx_id; // 接收id(主收)
    /* 分组发送设置 */
    uint8_t send_group;  // 同一帧报文分组
    uint8_t message_num; // 一帧报文中位置

    motor_type_e motor_type;        // 电机类型
    motor_working_type_e stop_flag; // 启停标志

    /* 电机控制相关 */
    int16_t set_current;                                // 电流给定,由任务层写入
    void *controller;                                   // 电机控制器
    int16_t (*control)(struct dji_motor_object *motor); // 控制电机的接口,传入电机实例,返回16位的电流值
} dji_motor_object_t;

/**
 * @brief 注册一个 DJI 智能电机
 * @param config 初始化配置,填充 can、motor_type、rx_id、control 等字段
 * @return dji_motor_object_t* 成功返回静态池中的电机实例,失败返回 NULL
 */
dji_motor_object_t *dji_motor_register(dji_motor_object_t *config);

/**
 * @brief 运算所有已注册电机的控制器,并发送控制报文,需要周期性调用
 */
void dji_motor_control(void);

/**
 * @brief 停止电机,注意不是将设定值设为零,而是直接给电机发送的电流值置零
 */
void dji_motor_relax(dji_motor_object_t *motor);

/**
 * @brief 启动电机,此时电机会响应设定值
 *        初始化时不需要此函数,因为stop_flag的默认值为0
 */
void dji_motor_enable(dji_motor_object_t *motor);

/**
 * @brief 电机反馈报文接收回调函数,在 FDCAN 接收中断中调用
 *
 * @param can  接收到报文的 FDCAN 句柄
 * @param id   接收到的报文的标准 ID
 * @param data 接收到的报文的数据
 */
void dji_motot_rx_callback(CAN_HandleTypeDef *can, uint32_t id, uint8_t *data);

#endif //MAGAZINE_TEST_ DJI_MOTOR_H
