//
// Created by LEGION on 2021/10/5.
//

#include "Servo.h"

const SERVO_HANDLE_T servoInfo[7]={
        {&htim1, TIM_CHANNEL_1},
        {&htim1, TIM_CHANNEL_2},
        {&htim1, TIM_CHANNEL_3},
        {&htim1, TIM_CHANNEL_4},
        {&htim8, TIM_CHANNEL_1},
        {&htim8, TIM_CHANNEL_2},
        {&htim8, TIM_CHANNEL_3},
};

uint32_t Servo::servo_IDs;
/**
 * @brief 舵机类的初始化函数，开启了相关定时器
 */
void Servo::Init() {
    HAL_TIM_Base_Start_IT(&htim1);
    HAL_TIM_Base_Start_IT(&htim8);
}
/**
 * @brief 舵机的构造函数，进行舵机的初始化设置
 * @param servoInit 舵机的初始化结构体指针
 */
Servo::Servo(SERVO_INIT_T *servoInit) {
    deviceID = servoInit->servoID;
    deviceType = SERVO;

    angleLimit_Min = servoInit->angleLimit_Min;
    angleLimit_Max = servoInit->angleLimit_Max;

    servo_IDs |= deviceID;
    servoType = servoInit->servoType;
    // 不在全局构造阶段写 CCR：此时 MX_TIM1_Init()/MX_TIM8_Init() 还没执行，
    // htim1.Instance 还是空指针。首次 SetTargetAngle() 会启动 PWM，
    // Handle() 再在定时器初始化之后写占空比。
    if(servoType == POSITION_180) {
        duty = AFFINE(0,180,0.025,0.125,servoInit->firstAngle);
    }else if(servoType == POSITION_270){
        duty = AFFINE(0,270,0.025,0.125,servoInit->firstAngle);
    }else if(servoType == SPEED_360){
        duty = 0.075;
    }
}

void Servo::stop() {
    if (stopFlag == 0){
        stopFlag = 1;
        auto pos = GET_SERVO_POS(deviceID);
        HAL_TIM_PWM_Stop(servoInfo[pos].handleTypeDef,servoInfo[pos].timChannel);
    }
}
/**
 * @brief 设置舵机角度
 * @param _targetAngle
 */
void Servo::SetTargetAngle(float _targetAngle) {
    //TODO 检查舵机类型,检查角度限位
    if(stopFlag == 1){
        stopFlag = 0;
        auto pos = GET_SERVO_POS(deviceID);
        HAL_TIM_PWM_Start(servoInfo[pos].handleTypeDef,servoInfo[pos].timChannel);
    }
    INRANGE(_targetAngle,angleLimit_Min,angleLimit_Max);
    targetAngle = _targetAngle;
}
/**
 * @设置舵机速度
 * @param _targetSpeed 舵机速度
 */
void Servo::SetTargetSpeed(float _targetSpeed) {
    //TODO 检查舵机类型
    if(stopFlag == 1){
        stopFlag = 0;
        auto pos = GET_SERVO_POS(deviceID);
        HAL_TIM_PWM_Start(servoInfo[pos].handleTypeDef,servoInfo[pos].timChannel);
    }
    targetSpeed = _targetSpeed;
}
/**
 * @brief 舵机的控制驱动函数
 */
void Servo::Handle() {
    if (servoType == POSITION_180 || servoType == POSITION_270){
        const float angleMax = (servoType == POSITION_270) ? 270.0f : 180.0f;
        duty = AFFINE(0,angleMax,0.025,0.125,targetAngle);
        auto pos = GET_SERVO_POS(deviceID);

        // 用当前舵机所属定时器的 ARR，避免 TIM8 舵机误用 TIM1 的周期
        __HAL_TIM_SET_COMPARE(servoInfo[pos].handleTypeDef,servoInfo[pos].timChannel,
                              servoInfo[pos].handleTypeDef->Instance->ARR*duty);

    }else if(servoType == SPEED_360){

    }
}

void Servo::ErrorHandle() {

}

