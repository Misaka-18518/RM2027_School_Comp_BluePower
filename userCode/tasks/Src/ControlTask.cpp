//
// Created by LEGION on 2021/10/4.
// 控制任务：无头模式（参考 FTC 场向控制）+ 车头模式 + 急停
//
#include "ControlTask.h"
#include "ChassisTask.h"
#include "IMU.h"
#include <math.h>

static_assert(RC_GRIPPER_CH < 16u, "Config.h: RC_GRIPPER_CH 必须在 0~15");
static_assert(SLIDE_LIFT_SLOWDOWN_DEG < SLIDE_LIFT_MAX_DEG,
              "Config.h: SLIDE_LIFT_SLOWDOWN_DEG 必须小于 SLIDE_LIFT_MAX_DEG");
static_assert(SLIDE_LIFT_MIN_APPROACH_RPM > 0.0f &&
              SLIDE_LIFT_MIN_APPROACH_RPM <= SLIDE_LIFT_UP_RPM,
              "Config.h: SLIDE_LIFT_MIN_APPROACH_RPM 必须在 (0, SLIDE_LIFT_UP_RPM]");
static_assert(SLIDE_FB_ANGLE_BACK < SLIDE_FB_ANGLE_FRONT,
              "Config.h: SLIDE_FB_ANGLE_BACK 必须小于 SLIDE_FB_ANGLE_FRONT");

/* ==================== 数值参数统一放在 userCode/Inc/Config.h ====================
 * 包括：最大速度/转向、死区、方向修正、开关通道映射（RC_SW_IDX_SA/SD、SA_IS_THREE_POSITION）、
 *       底盘 PID、几何/标定、IMU、双滑轨电机、调试周期。
 * 这里只保留依赖局部变量 rc 的摇杆映射宏。
 */
#if USE_LEFT_STICK_TRANSLATION
  #define RC_TRANS_COL   rc.left_col    // 平移：前后
  #define RC_TRANS_ROL   rc.left_rol    // 平移：左右
  #define RC_ROT_ROL     rc.right_rol   // 旋转：左右
#else
  #define RC_TRANS_COL   rc.right_col
  #define RC_TRANS_ROL   rc.right_rol
  #define RC_ROT_ROL     rc.left_rol
#endif

/* 开关 → 功能映射（通道号/几位开关都见 Config.h） */
#define SW_SA          (RemoteControl::rcInfo.sw[RC_SW_IDX_SA])
#define SW_SD          (RemoteControl::rcInfo.sw[RC_SW_IDX_SD])
#define SW_SB          (RemoteControl::rcInfo.sw[RC_SW_IDX_SB])   // CH5，三档，竖直滑轨
#define SW_SC          (RemoteControl::rcInfo.sw[RC_SW_IDX_SC])   // CH6，三档，前后滑轨

static float targetYaw = 0.0f;      // 无头模式目标朝向（rad，场地坐标系）
static bool  headlessActive = false;// 进入无头模式时用于把当前车头设为 0 度
static bool  slideNeedsNeutral = false; // 急停/失联后，SB、SC 都回中才允许滑轨再动
static bool  sdResetDone = false;       // SD 下档只在进入沿复位一次，按住不反复清零
static bool  imuOriginLatched = false;  // SD 复位后锁定 IMU 原点，之后进无头不再用当前车头覆盖
static float slideFbTargetAngle = SLIDE_FB_ANGLE_STOP; // SC 点动目标角（上增/下减/中冻结）
static uint32_t slideFbLastMs = 0;      // 上次点动更新时刻，用于按实际 dt 积分

static float wrapPI(float angle) {
    while (angle > 3.1415926f)  angle -= 6.2831853f;
    while (angle < -3.1415926f) angle += 6.2831853f;
    return angle;
}

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float deadband(float v) {
    return (fabsf(v) < RC_DEADBAND) ? 0.0f : v;
}

/* SB 三档 -> 竖直 C610 速度；SC 三档 -> 前后滑轨 270° 舵机点动。
 * SC 上/下不是直接写 180/90，而是按 SLIDE_FB_JOG_DEG_PER_SEC 持续加/减目标角；
 * 中档冻结目标角，舵机走完最后一点目标后停住，所以可以停在行程中途。
 * 注意这是开环目标，不是编码器位置反馈；重载/背隙会有偏差。
 * 急停（SD 下档）和遥控失联会走 UserStop()，把竖直电机和四个舵机一起断电。 */
static void SlideHandle() {
    // 每 1ms 按实际 dt 积分目标角；先更新时刻，保证任何提前 return 后
    // 下一次解锁不会用一个很大的 dt 把目标角一下跳出去。
    uint32_t nowMs = HAL_GetTick();
    float dt = 0.0f;
    if (slideFbLastMs != 0u) {
        dt = (float)(nowMs - slideFbLastMs) * 0.001f;
        if (dt > 0.05f) dt = 0.05f;   // 调度卡顿时限幅，避免目标角跳变
    }
    slideFbLastMs = nowMs;

    // 急停/失联后先要求两个三档开关都回中，避免一松急停就带着旧档位冲出去
    if (slideNeedsNeutral) {
        if (SW_SB == MID_POS && SW_SC == MID_POS) {
            slideNeedsNeutral = false;
        } else {
            UserSetSlideLiftSpeed(0.0f);
            return;
        }
    }

    // 竖直滑轨编码器到位/堵转：目标非零但 250ms 角度不变 -> 停竖直并回中。
    // 这是编码器停转后的事后保护，仍会先碰到机械限位；前后舵机不参与。
    if (UserSlideEncoderStallCheck()) {
        UserSetSlideLiftSpeed(0.0f);
        slideNeedsNeutral = true;
        return;
    }

    float liftRpm = 0.0f;
    switch (SW_SB) {
        case UP_POS: {
            // 上限软限位：到 7090° 就只允许停/下降，不再向上顶。
            // 6600° 起线性降速，但最低保留 SLIDE_LIFT_MIN_APPROACH_RPM；
            // 否则最后目标只有十几 RPM，P-only 电流太小会被编码器停转保护误判顶住。
            // 下降仍放行，方便从限位处退回来。
            float liftAngle = UserGetLiftAngle();
            if (liftAngle >= SLIDE_LIFT_MAX_DEG) {
                liftRpm = 0.0f;
            } else if (liftAngle > SLIDE_LIFT_SLOWDOWN_DEG) {
                float remain = SLIDE_LIFT_MAX_DEG - liftAngle;
                float span = SLIDE_LIFT_MAX_DEG - SLIDE_LIFT_SLOWDOWN_DEG;
                float approachRpm = SLIDE_LIFT_UP_RPM * (remain / span);
                if (approachRpm < SLIDE_LIFT_MIN_APPROACH_RPM) {
                    approachRpm = SLIDE_LIFT_MIN_APPROACH_RPM;
                }
                liftRpm = approachRpm * SLIDE_LIFT_DIR;
            } else {
                liftRpm = SLIDE_LIFT_UP_RPM * SLIDE_LIFT_DIR;
            }
            break;
        }
        case DOWN_POS: liftRpm = -SLIDE_LIFT_DOWN_RPM * SLIDE_LIFT_DIR; break;
        default:       liftRpm = 0.0f; break;
    }
    UserSetSlideLiftSpeed(liftRpm);

    // SC 上/下 -> 目标角按固定速率持续加/减；中档保持当前目标角。
    // 目标角限制在 BACK~FRONT 之间，所以到端点会停，不会一直顶。
    switch (SW_SC) {
        case UP_POS:   slideFbTargetAngle += SLIDE_FB_JOG_DEG_PER_SEC * dt; break;
        case DOWN_POS: slideFbTargetAngle -= SLIDE_FB_JOG_DEG_PER_SEC * dt; break;
        case MID_POS:  break;   // 冻结，舵机停在最后一个目标角
        default:       break;
    }
    slideFbTargetAngle = clampf(slideFbTargetAngle, SLIDE_FB_ANGLE_BACK, SLIDE_FB_ANGLE_FRONT);
    UserSetSlideFbAngle(slideFbTargetAngle);
}

/* SD 急停沿：停车的瞬间把当前姿态记为新的原点。
 * IMU 当前航向 = 0；竖直滑轨当前位置 = 0（最低点）；前后舵机无位置反馈，只断电。
 * 只在进入 SD 下档时执行一次，按住期间不会反复清零。 */
static void ResetOnSD() {
    IMU::resetYaw(0.0f);
    targetYaw = 0.0f;
    headlessActive = false;
    imuOriginLatched = true;
    slideNeedsNeutral = true;
    slideFbTargetAngle = SLIDE_FB_ANGLE_STOP;
    slideFbLastMs = 0;
}

void CtrlHandle() {
    const RC_Info_t &rc = RemoteControl::rcInfo;

    // ===== RC 失联保护：超过 100ms 没收到遥控帧就强制停车（防止按最后指令失控）=====
    {
        uint32_t rcNow = HAL_GetTick();
        uint32_t rcAge = (RemoteControl::lastFrameTick == 0u)
                        ? 0xFFFFFFFFu
                        : (rcNow - RemoteControl::lastFrameTick);
        if (rcAge > 100u) {
            ChassisStop();
            UserStop();
            headlessActive = false;
            slideNeedsNeutral = true;
            return;
        }
    }

    // ===== 急停：SD 拨到最下档（CH8）。SC 下档现在用于前后滑轨后收，不再做急停兜底 =====
    // 进入下档沿：停车并把当前姿态设为新原点；按住期间只保持停车，不重复复位。
    if (SW_SD == DOWN_POS) {
        if (!sdResetDone) {
            ChassisStop();
            UserResetSlidePositions();   // 停竖直滑轨并记 0；前后舵机由 UserStop 断电
            ResetOnSD();                 // IMU 当前航向 = 0，目标/PID 状态清掉
            sdResetDone = true;
        } else {
            ChassisStop();
            UserStop();
        }
        return;
    }
    sdResetDone = false;

    // ===== 夹爪：LD 左旋钮（默认 CH2）原始值 -> 两个舵机；独立于底盘模式 =====
    UserSetGripperRaw(RemoteControl::debugCh[RC_GRIPPER_CH]);

    // ===== 滑轨：SB=CH5 竖直上/停/下，SC=CH6 前伸/保持/后收（舵机）；独立于底盘模式 =====
    SlideHandle();

    // SA 若是两档开关，把下档当成"车头模式"（三位开关时下档是停车）
    SWITCH_STATE_E saPos = SW_SA;
#if (SA_IS_THREE_POSITION == 0)
    if (saPos == DOWN_POS) {
        saPos = MID_POS;
    }
#endif

    switch (saPos) {
    // ===================== 一档：无头模式（场地坐标系） =====================
    case UP_POS: {
        if (!headlessActive) {
            if (!imuOriginLatched) {
                // 未按过 SD：保持原逻辑，把当前车头方向定为“场地正前方”
                IMU::resetYaw(0.0f);
                targetYaw = 0.0f;
            } else {
                // SD 已经锁定场地原点，这里不要再覆盖；
                // 目标朝向取当前值，避免从车头模式切回来时车突然自转。
                targetYaw = IMU::getYaw();
            }
            headlessActive = true;
        }

        // 安全兜底：IMU 初始化失败时无头模式不可用，退回车头模式
        if (IMU::errorCode != 0u) {
            float fb  = deadband(RC_TRANS_COL) * MAX_TRANS_VELOCITY;
            float lr  = deadband(RC_TRANS_ROL) * MAX_TRANS_VELOCITY;
            float rot = MANUAL_ROT_SIGN * deadband(RC_ROT_ROL) * MAX_ROT_SPEED_RPM;
            if (fabsf(rot) < ROT_OUTPUT_DEADBAND) rot = 0.0f;
            if (fabsf(fb) == 0.0f && fabsf(lr) == 0.0f && rot == 0.0f) {
                ChassisSetVelocity(0.0f, 0.0f, 0.0f);   // 零速主动刹车（比断输出停得快）
            } else {
                ChassisSetVelocity(fb, lr, rot);
            }
            break;
        }

        // 旋转摇杆：改变目标朝向（FTC 里是 triggerDelta 改 targetHeading）
        targetYaw = wrapPI(targetYaw - deadband(RC_ROT_ROL) * HEADLESS_YAW_RATE * 0.001f);

        // 航向角环：带死区 + 输出死区，静止时不会因 IMU 零漂让轮子慢转
        float yawErr = wrapPI(targetYaw - IMU::getYaw());
        float rotRpm = 0.0f;
        if (fabsf(yawErr) > HEADING_DEADBAND) {
            rotRpm = clampf(HEADING_KP * yawErr - HEADING_KD * IMU::getGyroZ(),
                            -MAX_ROT_SPEED_RPM, MAX_ROT_SPEED_RPM);
            rotRpm *= HEADLESS_ROT_SIGN;
            if (fabsf(rotRpm) < ROT_OUTPUT_DEADBAND) {
                rotRpm = 0.0f;
            }
        }

        // 平移摇杆：场地坐标系的前后（上=前）/ 左右（右=右）
        float vFieldForward = deadband(RC_TRANS_COL) * MAX_TRANS_VELOCITY;
        float vFieldLeft    = -deadband(RC_TRANS_ROL) * MAX_TRANS_VELOCITY;
        if (fabsf(vFieldForward) < TRANS_OUTPUT_DEADBAND) vFieldForward = 0.0f;
        if (fabsf(vFieldLeft) < TRANS_OUTPUT_DEADBAND)    vFieldLeft = 0.0f;

        // 完全静止（无平移、无转向）→ 强制停车，避免电机 PID 爬行
        if (vFieldForward == 0.0f && vFieldLeft == 0.0f && rotRpm == 0.0f) {
            ChassisSetVelocity(0.0f, 0.0f, 0.0f);   // 零速主动刹车
            break;
        }

        // 场地坐标系 → 车体坐标系（车头越歪，摇杆“前”方向越要补偿）
        float yaw = IMU::getYaw();
        float c = cosf(yaw), s = sinf(yaw);
        float vBodyForward = vFieldForward * c + vFieldLeft * s;
        float vBodyLeft    = -vFieldForward * s + vFieldLeft * c;

        // ChassisSetVelocity 约定：第 2 个参数右为正
        ChassisSetVelocity(vBodyForward, -vBodyLeft, rotRpm);
        break;
    }
    // ===================== 车头模式（SA 两档时：下档；SA 三位时：中档） =====================
    case MID_POS: {
        headlessActive = false;

        float fb  = deadband(RC_TRANS_COL) * MAX_TRANS_VELOCITY;
        float lr  = deadband(RC_TRANS_ROL) * MAX_TRANS_VELOCITY;
        float rot = MANUAL_ROT_SIGN * deadband(RC_ROT_ROL) * MAX_ROT_SPEED_RPM;

        if (fabsf(fb) < TRANS_OUTPUT_DEADBAND)  fb = 0.0f;
        if (fabsf(lr) < TRANS_OUTPUT_DEADBAND)  lr = 0.0f;
        if (fabsf(rot) < ROT_OUTPUT_DEADBAND)   rot = 0.0f;

        if (fb == 0.0f && lr == 0.0f && rot == 0.0f) {
            ChassisSetVelocity(0.0f, 0.0f, 0.0f);   // 零速主动刹车
        } else {
            ChassisSetVelocity(fb, lr, rot);
        }
        break;
    }
    // ===================== 底盘停车（仅 SA 为三位开关时可达；两档时停车请用 SD 急停） =====================
    case DOWN_POS:
    default: {
        headlessActive = false;
        ChassisStop();
        break;
    }
    }
}
