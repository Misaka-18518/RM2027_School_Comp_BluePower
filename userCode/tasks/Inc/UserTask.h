//
// Created by LEGION on 2021/10/4.
//

#ifndef RM_FRAME_C_USERTASK_H
#define RM_FRAME_C_USERTASK_H
#include "main.h"
#include "Device.h"
#include "Servo.h"
#include "Motor.h"
/*枚举类型定义------------------------------------------------------------*/


/*结构体定义--------------------------------------------------------------*/


/*结构体成员取值定义组------------------------------------------------------*/
/*外部变量声明-------------------------------------------------------------*/

extern Servo ClawLServo,ClawRServo,SlideFbLServo,SlideFbRServo;

/*外部函数声明-------------------------------------------------------------*/

void UserStop();
void UserHandle();
void UserInit();
void UserSetSlideLiftSpeed(float liftRpm);             // 竖直滑轨目标速度（输出轴 RPM，0=停）
void UserSetSlideFbAngle(float angle);                 // 前后滑轨舵机目标角（度）
float UserGetLiftAngle();                             // 竖直滑轨输出轴累计角度（度，上电/SD 复位为 0）
bool UserSlideEncoderStallCheck();                    // 竖直滑轨编码器停转/顶限位返回 true；调用者负责停车并回中
void UserResetSlidePositions();                        // 急停复位：竖直滑轨当前位置记为 0（最低点）
void UserSetGripperRaw(uint16_t raw);                  // 左旋钮原始值 0~2047 -> 两个夹爪舵机角度
#endif //RM_FRAME_C_USERTASK_H
