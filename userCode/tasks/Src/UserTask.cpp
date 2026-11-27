//
// Created by LEGION on 2021/10/4.
//
#include "UserTask.h"

/* 竖直滑轨：SB（CH5）三档。
 * 只做速度单环（SPEED_Single，anglePIDp=nullptr）；USER_PID_KI=0 即原来的 P-only，
 * 不使用位置 PID，也不调用 SetTargetAngle()。 */
PID_Regulator_t userPidRegulator = {
        .kp = USER_PID_KP,
        .ki = USER_PID_KI,
        .kd = USER_PID_KD,
        .componentKpMax = USER_PID_KP_MAX,
        .componentKiMax = USER_PID_KI_MAX,
        .componentKdMax = USER_PID_KD_MAX,
        .outputMax = USER_PID_OUT_MAX
};

MOTOR_INIT_t userMotorInit = {
        .speedPIDp = &userPidRegulator,
        .anglePIDp = nullptr,
        ._motorID = MOTOR_ID_1,   // 实际 ID 由下面构造函数传入 USER_MOTOR_ID 覆盖
        .reductionRatio = USER_MOTOR_REDUCTION,
        .ctrlType = SPEED_Single,
};

// 竖直滑轨仍是 C610（CAN1 ID5）；前后滑轨是 PWM 舵机，不再占 CAN ID6。
static_assert(USER_MOTOR_ID == MOTOR_ID_5, "Config.h: USER_MOTOR_ID 必须对应 MOTOR_ID_5（竖直滑轨）");

// 在这里初始化除了 4 个 M3508 轮电机之外的电机
Motor SlideLiftMotor(USER_MOTOR_ID, &userMotorInit);

/* 夹爪：两个 270° PWM 舵机，ID1/ID2 对应 C 板 PWM 排针 SERVO_ID_1/SERVO_ID_2。
 * 0~270° 映射 0.5~2.5ms；对称安装时右舵机镜像（270° - 左角）。
 * 10~260° 是软件安全范围，机械安全范围按实车再收窄。
 * 注意：Servo 构造函数不能在 MX_TIM1_Init() 之前写 CCR（已在 Servo.cpp 修掉），
 * 真正的 PWM 启动在 UserInit() 的 SetTargetAngle()。 */
SERVO_INIT_T clawLInit = {
        .servoType = POSITION_270,
        .servoID = SERVO_ID_1,
        .firstAngle = GRIPPER_BOOT_ANGLE,
        .angleLimit_Min = GRIPPER_SERVO_MIN,
        .angleLimit_Max = GRIPPER_SERVO_MAX,
};
SERVO_INIT_T clawRInit = {
        .servoType = POSITION_270,
        .servoID = SERVO_ID_2,
        .firstAngle = (GRIPPER_RIGHT_MIRROR ? (GRIPPER_SERVO_RANGE - GRIPPER_BOOT_ANGLE) : GRIPPER_BOOT_ANGLE),
        .angleLimit_Min = GRIPPER_SERVO_MIN,
        .angleLimit_Max = GRIPPER_SERVO_MAX,
};
Servo ClawLServo(&clawLInit);
Servo ClawRServo(&clawRInit);

/* 前后滑轨：两个 270° PWM 舵机，镜像放置，SC 三档给出前伸/停位/后退三个目标角。
 * 左舵机用 SLIDE_FB_SERVO_ID_L，右舵机用 SLIDE_FB_SERVO_ID_R；
 * 镜像时右角 = 270° - 左角，避免两侧互相顶。默认 ID3/ID4，接错口改 Config.h。 */
SERVO_INIT_T slideFbLInit = {
        .servoType = POSITION_270,
        .servoID = SLIDE_FB_SERVO_ID_L,
        .firstAngle = SLIDE_FB_ANGLE_BOOT,
        .angleLimit_Min = SLIDE_FB_SERVO_MIN,
        .angleLimit_Max = SLIDE_FB_SERVO_MAX,
};
SERVO_INIT_T slideFbRInit = {
        .servoType = POSITION_270,
        .servoID = SLIDE_FB_SERVO_ID_R,
        .firstAngle = (SLIDE_FB_SERVO_MIRROR ? (SLIDE_FB_SERVO_RANGE - SLIDE_FB_ANGLE_BOOT) : SLIDE_FB_ANGLE_BOOT),
        .angleLimit_Min = SLIDE_FB_SERVO_MIN,
        .angleLimit_Max = SLIDE_FB_SERVO_MAX,
};
Servo SlideFbLServo(&slideFbLInit);
Servo SlideFbRServo(&slideFbRInit);

/***
 * 在这里放入 xxx.Stop() 即可使舵机、电机在遥控器急停挡位断电
 */
void UserStop(){
    SlideLiftMotor.Stop();
    SlideFbLServo.stop();
    SlideFbRServo.stop();
    ClawLServo.stop();
    ClawRServo.stop();
}

/***
 * 在这里写入初始化内容
 */
void UserInit(){
    // 上电默认到最张开角 GRIPPER_BOOT_ANGLE（= GRIPPER_OPEN_ANGLE），
    // 避免一上电就夹紧；等 CtrlHandle() 收到有效遥控后再由 LD 接管。
    const float bootL = GRIPPER_BOOT_ANGLE;
    const float bootR = GRIPPER_RIGHT_MIRROR ? (GRIPPER_SERVO_RANGE - bootL) : bootL;
    ClawLServo.SetTargetAngle(bootL);
    ClawRServo.SetTargetAngle(bootR);
    ClawLServo.Handle();
    ClawRServo.Handle();

    // 前后滑轨上电先回停位，两侧镜像角一起给；之后由 SC 上/中/下三档接管。
    const float fbBootL = SLIDE_FB_ANGLE_BOOT;
    const float fbBootR = SLIDE_FB_SERVO_MIRROR ? (SLIDE_FB_SERVO_RANGE - fbBootL) : fbBootL;
    SlideFbLServo.SetTargetAngle(fbBootL);
    SlideFbRServo.SetTargetAngle(fbBootR);
    SlideFbLServo.Handle();
    SlideFbRServo.Handle();
}

/***
 * 用户自定义任务主循环
 */
void UserHandle(){
    SlideLiftMotor.Handle();
    SlideFbLServo.Handle();
    SlideFbRServo.Handle();
    ClawLServo.Handle();
    ClawRServo.Handle();
}

/**
 * @brief 设置竖直滑轨目标速度；0 表示主动停（不是滑行）
 * @param liftRpm 输出轴目标 RPM，正=上升，负=下降
 */
void UserSetSlideLiftSpeed(float liftRpm){
    if (fabsf(liftRpm) < 0.01f) {
        SlideLiftMotor.Stop();
    } else {
        SlideLiftMotor.SetTargetSpeed(liftRpm);
    }
}

/**
 * @brief 设置前后滑轨舵机目标角（度）
 *        角度在 UserTask.cpp 的 SERVO_INIT_T 里按 SLIDE_FB_SERVO_MIN/MAX 限幅。
 *        由 SlideHandle 按点动目标调用；中档只冻结目标，不主动回 135°。
 */
void UserSetSlideFbAngle(float angle){
    float leftAngle = angle;
    INRANGE(leftAngle, SLIDE_FB_SERVO_MIN, SLIDE_FB_SERVO_MAX);
    float rightAngle = SLIDE_FB_SERVO_MIRROR ? (SLIDE_FB_SERVO_RANGE - leftAngle) : leftAngle;
    INRANGE(rightAngle, SLIDE_FB_SERVO_MIN, SLIDE_FB_SERVO_MAX);

    SlideFbLServo.SetTargetAngle(leftAngle);
    SlideFbRServo.SetTargetAngle(rightAngle);
    // 急停后 PWM 是停的，SetTargetAngle 会重新启动定时器；
    // 立刻 Handle 一次，避免启动后的第一个周期还停留在旧占空比（0.5ms）。
    SlideFbLServo.Handle();
    SlideFbRServo.Handle();
}

float UserGetLiftAngle() {
    return SlideLiftMotor.state.angle;
}

/* 竖直滑轨编码器到位检测：不再看电流，读 C610 编码器累计的输出轴角度。
 * 目标速度非零时，若角度在 250ms 内变化 <0.5°，判为编码器不再转动
 * （顶到机械限位、堵转、编码器/反馈丢失）。调用者负责停车并回中。
 * 前后滑轨是位置舵机，没有编码器，不参与此检测。 */
static float liftLastAngle = 0.0f;
static uint32_t liftNoMoveSince = 0;

static bool SlideAxisEncoderStalled(Motor &motor, float &lastAngle, uint32_t &since) {
    const uint32_t now = HAL_GetTick();
    const bool commanded = (motor.stopFlag == 0u) &&
                           (fabsf(motor.targetSpeed) > SLIDE_ENC_MIN_TARGET_RPM);

    if (!commanded) {
        since = 0u;
        lastAngle = motor.state.angle;
        return false;
    }

    const float moved = fabsf(motor.state.angle - lastAngle);
    if (moved > SLIDE_ENC_MOVE_DEG) {
        lastAngle = motor.state.angle;
        since = 0u;
        return false;
    }

    if (since == 0u) {
        // now 可能正好为 0；用 0xFFFFFFFF 当起点，下一次 tick 的 elapsed 仍是 1
        since = (now == 0u) ? 0xFFFFFFFFu : now;
    }
    if ((now - since) >= SLIDE_ENC_STALL_MS) {
        return true;
    }
    return false;
}

bool UserSlideEncoderStallCheck() {
    return SlideAxisEncoderStalled(SlideLiftMotor, liftLastAngle, liftNoMoveSince);
}

/**
 * @brief 急停复位：停竖直滑轨，并把当前位置记为 0（最低点）
 *        前后滑轨是舵机，没有编码器位置，由 UserStop() 断电；
 *        不在这里记录“最后点”，因为舵机无法回读角度。
 */
void UserResetSlidePositions(){
    UserStop();
    SlideLiftMotor.ResetPosition();
}

/**
 * @brief 左旋钮原始值 0~2047 -> 两个夹爪舵机角度
 *        旋钮最小端张开、最大端闭合；右舵机默认镜像。
 *        两路 SetTargetAngle() 会自行按 GRIPPER_SERVO_MIN/MAX 限幅。
 */
void UserSetGripperRaw(uint16_t raw){
    const float span = (float)GRIPPER_RAW_MAX - (float)GRIPPER_RAW_MIN;
    if (span <= 0.0f) {
        return;   // 配置写反时不动舵机，避免除零/反向乱转
    }

    float t = ((float)raw - (float)GRIPPER_RAW_MIN) / span;
    INRANGE(t, 0.0f, 1.0f);

    float angle = GRIPPER_OPEN_ANGLE + t * (GRIPPER_CLOSE_ANGLE - GRIPPER_OPEN_ANGLE);
    INRANGE(angle, GRIPPER_SERVO_MIN, GRIPPER_SERVO_MAX);

    float rightAngle = GRIPPER_RIGHT_MIRROR ? (GRIPPER_SERVO_RANGE - angle) : angle;
    INRANGE(rightAngle, GRIPPER_SERVO_MIN, GRIPPER_SERVO_MAX);

    ClawLServo.SetTargetAngle(angle);
    ClawRServo.SetTargetAngle(rightAngle);
}
