//
// Config.h —— 全车可调参数统一管理
// 说明：所有"需要按实车/手感调整"的常数都集中在这里，改参数只改这个文件。
//       协议/寄存器/位掩码类定义（如 MOTOR_ID_*、BMI088 寄存器地址、舵机 ID）仍留在各自驱动文件里，
//       因为它们属于驱动接口，不属于可调参数。
// 维护：改完参数重新编译烧录即可；带"标定"字样的参数请按 README 的标定流程实测后再改。
//
#ifndef RM_FRAME_C_CONFIG_H
#define RM_FRAME_C_CONFIG_H

#include "main.h"

/* ===================== 1. 底盘几何 / 标定 ===================== */
#define WHEEL_DIAMETER             0.1525f   // 麦轮直径 m（标称 152.5mm）
#define TRACK_WIDTH                0.40f     // 轮距 m（左右轮接地中心距）
#define WHEEL_BASE                 0.38f     // 轴距 m（前后轮接地中心距）
#define REDUCTION_RATIO            19.0f     // M3508 P19 减速比
/* 自转标定系数：实测"命令 360° 实际转了 388°"，等效 k 比 (TRACK_WIDTH+WHEEL_BASE)/2 小
 * 约 7%（麦轮滚动/滑移几何与理想模型有差）。omega 乘这个系数后，自转角度才和指令一致。
 * 标定记录：0.933 实测 361.59°/360° → 0.929（2026-11-04）。换轮子/改布局后要重新标。 */
#define ROTATION_CALIB             0.929f

/* ===================== 2. 底盘总开关 / 电机 ID（C620，CAN1） ===================== */
/* 底盘总开关：1 = 禁用底盘输出（电机仍更新反馈，但目标速度和电流强制为 0）；
 * 0 = 正常行驶。当前已开启底盘，四轮按遥控摇杆输出。
 * 调滑轨/夹爪时可临时改回 1，避免误碰摇杆。 */
#define CHASSIS_DISABLE            0
#define CHASSIS_ID_FL              0x00000001u   // C620 ID 1
#define CHASSIS_ID_FR              0x00000002u   // C620 ID 2
#define CHASSIS_ID_BL              0x00000004u   // C620 ID 3
#define CHASSIS_ID_BR              0x00000008u   // C620 ID 4

/* ===================== 3. 底盘速度环 PID（M3508 + C620） ===================== */
#define CHASSIS_PID_KP             60.0f
#define CHASSIS_PID_KI             1.0f      // 加积分消除 P-only 稳态掉速（实测 10% 静差）
#define CHASSIS_PID_KD             0.0f
#define CHASSIS_PID_KP_MAX         16384.0f
#define CHASSIS_PID_KI_MAX         4000.0f   // 积分输出上限（≈5A），防饱和
#define CHASSIS_PID_KD_MAX         0.0f
#define CHASSIS_PID_OUT_MAX        16384.0f  // C620: 16384 = 20A，可调小保护硬件
#define MOTOR_STOP_DEADBAND_RPM    4.0f      // 停车死区：低于该转速不再输出（主动刹车）

/* ===================== 4. 驾驶手感 / 无头控制 ===================== */
#define MAX_TRANS_VELOCITY         3.5f      // 平移最大速度 m/s
#define MAX_ROT_SPEED_RPM          60.0f     // 车头模式最大自转（RPM）
#define HEADLESS_YAW_RATE          2.5f      // 无头模式目标朝向转速 rad/s
#define HEADING_KP                 100.0f    // 航向环 P
#define HEADING_KD                 5.0f      // 航向环 D
#define RC_DEADBAND                0.03f     // 摇杆死区（归一化）
#define TRANS_OUTPUT_DEADBAND      0.06f     // 平移输出死区 m/s
#define ROT_OUTPUT_DEADBAND        1.5f      // 转向输出死区 RPM
#define HEADING_DEADBAND           0.05f     // 航向死区 rad
#define HEADLESS_ROT_SIGN          1.0f      // 无头模式转向修正（反了改 -1）
#define MANUAL_ROT_SIGN            (-1.0f)   // 手动转向修正（反了改 1）
#define USE_LEFT_STICK_TRANSLATION 0         // 0=右摇杆平移+左摇杆转向；1=左摇杆平移

/* ===================== 5. 遥控开关 -> 通道映射 ===================== */
#define RC_SW_IDX_SB               0u        // rcInfo.sw[] 下标：0=CH5=SB（竖直滑轨）
#define RC_SW_IDX_SC               1u        // 1=CH6=SC（前后滑轨）
#define RC_SW_IDX_SA               2u        // 2=CH7=SA（模式）
#define RC_SW_IDX_SD               3u        // 3=CH8=SD（急停 + 下档沿复位）
#define SA_IS_THREE_POSITION       0         // ET08 手册 P10：SA 是两档开关
#define RC_SW_UP_THRESHOLD         700u      // 开关原始值 < 700 = 上档
#define RC_SW_DOWN_THRESHOLD       1300u     // 开关原始值 > 1300 = 下档
#define SBUS_RX_BUF_NUM            36u
#define RC_FRAME_LENGTH            25u
#define RC_CH_VALUE_OFFSET         1024

/* ===================== 6. IMU（BMI088） ===================== */
#define IMU_YAW_SIGN               1.0f      // yaw 方向修正（反了改 -1）
#define IMU_CALI_SAMPLES           1000      // 陀螺零偏校准采样数（1ms/次 ≈ 1s）
#define IMU_GYRO_DEADBAND          0.004f    // 陀螺静止死区 rad/s
#define IMU_SPI_PRESCALER          SPI_BAUDRATEPRESCALER_64

/* ===================== 7. 双滑轨（竖直 M2006 + C610；前后双 270° 舵机） =====================
 * 竖直滑轨：SB（CH5）上/中/下 -> 上升/停/下降
 * 前后滑轨：SC（CH6）上/中/下 -> 前伸/停/后收
 *
 * SetTargetSpeed() 的单位是减速箱输出轴 RPM（Motor 内部按 reductionRatio 换成转子 RPM）。
 * 方向反了改对应 *_DIR 为 -1.0f，不要改电机接线；速度先给小值试方向。
 */
#define USER_MOTOR_ID              0x00000010u   // 竖直滑轨 C610，CAN1 ID 5
#define USER_MOTOR_REDUCTION       36.0f
#define USER_PID_KP                150.0f    // P；300 RPM 启动误差 45A，被 10A 限幅；降速段最低 45 RPM，避免接近上限电流太小
#define USER_PID_KI                0.0f      // 竖直滑轨回到原来的 P-only 速度环：不用 I，也没有位置环
#define USER_PID_KD                0.0f      // D 默认关：1ms 速度环微分噪声大
#define USER_PID_KP_MAX            10000.0f
#define USER_PID_KI_MAX            0.0f      // KI=0 时积分输出上限也置 0，避免残留积分
#define USER_PID_KD_MAX            0.0f
#define USER_PID_OUT_MAX           10000.0f
#define SLIDE_LIFT_UP_RPM          300.0f    // 竖直滑轨上升目标（输出轴 RPM；M2006 P36 + C610 空载 500、额定 416）
#define SLIDE_LIFT_DOWN_RPM        170.0f    // 竖直滑轨下降目标（输出轴 RPM）；仍低于上升，避免冲到底部
#define SLIDE_LIFT_DIR             1.0f      // 上档方向；反了改 -1.0f
/* 竖直滑轨上限软限位（输出轴累计角度，度）。
 * 用户 2026-11-20 要求先在上次 6920° 基础上加 400° 到 7320°，再连续减 230° 到 7090.0°（先减 130° 到 7190°，本次再减 100°），随后又加 50° 到 7140.0°，再加 150° 到 7290.0°。
 * 上次 6890° 软限位实测停在 6894.27°（45 RPM 切 0 后滑行 4.27°），没有触发停转保护；
 * 更早 6870° 停 6874.35°、6930° 在 6851.45° 触发停转（降速目标只剩 12.66 RPM、P-only 约 1.9A 推不动）。
 * 现在降速段最低保留 45 RPM（45×150=6750≈6.75A），不再一路降到 0。
 * 7290 只是命令上限，真正兜底仍是编码器停转保护；7290 比上次实测顶部 7096.38° 还高 193.6°，第一次必须手放 SD。
 * 前提：每次上电/按 SD 复位时滑轨在最低点，state.angle 的 0 才是真实最低点。
 * 烧录/复位也会把当前位置记为 0；如果不在底部，7290° 会整体偏移，
 * 先 SB 下档降到底，再按一次 SD 下档再回上，把底部记为 0。 */
#define SLIDE_LIFT_MAX_DEG         7290.0f
/* 接近上限时的降速起点：6600° 起按剩余行程线性降速，7290° 落到最低接近速度。
 * 接近段 690°；300 RPM 满速走完约 0.38s，线性降速+45 RPM 接近合计约 0.95s。
 * 最低速度不是 0，避免最后目标只有十几 RPM、P-only 电流太小推不动。 */
#define SLIDE_LIFT_SLOWDOWN_DEG    6600.0f
/* 降速段最低目标：45 RPM × KP150 = 6750（约 6.75A）。
 * 如果 45 仍推不动，先加到 60（9A），不要直接把 KP 堆高。 */
#define SLIDE_LIFT_MIN_APPROACH_RPM 45.0f

/* 前后滑轨：两个 270° PWM 舵机，镜像放置，不是 C610。
 * SC 上档 -> 目标角持续增加（前伸），SC 中档 -> 冻结当前目标，SC 下档 -> 持续减小（后收）。
 * 两个舵机装在滑轨两侧、镜像布置：右舵机角 = 270° - 左舵机角。
 * 中档不是“回到 135°”，而是停止更新目标角；舵机走完最后一点目标后停在当前位置。
 * 目标角是开环量，没有编码器反馈；重载/背隙会有偏差。
 *       要从当前位置立即断电停住，只能靠 UserStop()（SD 下档/遥控失联）。
 *
 * 默认接 C 板 SERVO_ID_3（右起第 3 列，0x004）和 SERVO_ID_4（右起第 4 列，0x008）。
 * 实际插别的口/左右接反就改下面两个 ID；两侧同向安装时把 MIRROR 改 0。
 * 现在按满行程 0~270° 配置；如果端点顶住/嗡嗡响，把 MIN/MAX 各收 2~3° 再试。
 * 方向反了：对调 SLIDE_FB_ANGLE_FRONT / SLIDE_FB_ANGLE_BACK。 */
#define SLIDE_FB_SERVO_ID_L        0x004u    // SERVO_ID_3（右起第 3 列）
#define SLIDE_FB_SERVO_ID_R        0x008u    // SERVO_ID_4（右起第 4 列）
#define SLIDE_FB_SERVO_RANGE       270.0f    // 270° 舵机全行程
#define SLIDE_FB_SERVO_MIRROR      1         // 1=右舵机镜像（270-左角）；0=两侧同向
#define SLIDE_FB_SERVO_MIN         0.0f      // 用满 270°：软件下限 0°
#define SLIDE_FB_SERVO_MAX         270.0f    // 用满 270°：软件上限 270°
#define SLIDE_FB_ANGLE_FRONT       270.0f    // 前伸端点：SC 上档持续加角到此处停
#define SLIDE_FB_ANGLE_STOP        0.0f      // 上电/复位停位角（当前安装位置，读回 0°；不是运行中档位）
#define SLIDE_FB_ANGLE_BACK        0.0f      // 后收端点：SC 下档持续减角到此处停
#define SLIDE_FB_ANGLE_BOOT        SLIDE_FB_ANGLE_STOP  // 上电先到停位，避免直接顶端点
#define SLIDE_FB_JOG_DEG_PER_SEC   150.0f    // SC 上/下时目标角变化速率；中档冻结

/* 竖直滑轨编码器到位保护（仅竖直；前后舵机无编码器）：
 * 不再读转矩电流，改用 C610 编码器累计的输出轴角度 state.angle。
 * 目标速度 > SLIDE_ENC_MIN_TARGET_RPM 时，若角度在 SLIDE_ENC_STALL_MS 内
 * 变化小于 SLIDE_ENC_MOVE_DEG，判为编码器不再转动 -> 顶到机械限位/堵转，
 * 停竖直滑轨，并要求 SB/SC 都回中。
 * 注意：这是编码器停转后的事后保护，仍会先碰到机械限位；
 * 竖直滑轨的提前停由上面的 SLIDE_LIFT_MAX_DEG 上限软限位负责。 */
#define SLIDE_ENC_MIN_TARGET_RPM   5.0f      // 目标速度低于该值不判
#define SLIDE_ENC_MOVE_DEG         0.5f      // 输出轴角度变化超过该值认为在动
#define SLIDE_ENC_STALL_MS         250u      // 连续250ms角度不变 -> 判顶到/堵转

/* ===================== 8. 夹爪（LD 左旋钮 -> 双舵机） =====================
 * ET08 的 8 个通道已经排满，LD 本身没有独立通道；这里复用原来空着的 CH2。
 * 需要在遥控器【通用功能】→【通道设置】把 CH2 的控制源从 J3 改成 LD。
 * 这样不会占用 SA/SD，也不会影响现有底盘/滑轨通道。
 *
 * 映射：旋钮原始值 GRIPPER_RAW_MIN -> 张开角，GRIPPER_RAW_MAX -> 闭合角。
 * 方向反了就对调 GRIPPER_OPEN_ANGLE / GRIPPER_CLOSE_ANGLE。
 * 两个舵机是 270° PWM 舵机（0~270° 对应 0.5~2.5ms，50Hz）。
 * 对称安装时 GRIPPER_RIGHT_MIRROR=1（右舵机 = 270° - 左舵机）；
 * 同向安装时改 0。舵机 ID 属于接线，放在 UserTask.cpp（SERVO_ID_1/2）。
 */
#define RC_GRIPPER_CH              1u        // 0-based：1=CH2（原左摇杆上下，已改配 LD）
/* 实测 ET08 这枚 LD 在 CH2 上并不是 0~2047 全量程：
 * 最左约 353，最右约 1907（用 ST-Link 读 debugChMin/Max 得到）。
 * 之前按 0~2047 映射，最左只算到 129°，所以夹爪只开了一点点。 */
#define GRIPPER_RAW_MIN            353u      // 实测旋钮最左原始值（0~2047）
#define GRIPPER_RAW_MAX            1907u     // 实测旋钮最右原始值（0~2047）
#define GRIPPER_SERVO_RANGE        270.0f    // 270° 舵机全行程；镜像角 = 270 - 左角
/* 实测：上电到 20° 时左爪转到最里侧并顶住，说明 20° 更像闭合端，不是张开端。
 * 先按“20°=闭合、240°=张开”的机构推断；闭合端留 10° 余量取 30°，
 * 张开端 180°、210° 试过仍不够，现加到 225°；不要一上来就 240/250。
 * 若 225° 仍不够且没有顶住，再到 240；若到端点嗡嗡响/发热，立即回退。 */
#define GRIPPER_OPEN_ANGLE         225.0f    // 旋钮最小端 = 夹爪张开（180/210 不够，加到 225）
#define GRIPPER_CLOSE_ANGLE        30.0f     // 旋钮最大端 = 夹爪闭合（按机械行程改）
#define GRIPPER_BOOT_ANGLE         GRIPPER_OPEN_ANGLE  // 上电默认到当前最张开角；右舵机镜像后为 45°
#define GRIPPER_SERVO_MIN          20.0f     // 舵机机械安全下限（先留余量）
#define GRIPPER_SERVO_MAX          250.0f    // 270° 舵机安全上限（先留余量）
#define GRIPPER_RIGHT_MIRROR       1         // 1=右舵机镜像；0=左右同向

#if USE_LEFT_STICK_TRANSLATION && (RC_GRIPPER_CH == 1u)
#error "RC_GRIPPER_CH=CH2 与 USE_LEFT_STICK_TRANSLATION=1 冲突：CH2 不能同时做夹爪和左摇杆平移"
#endif

/* ===================== 9. USB CDC 调试输出周期 ===================== */
#define DEBUG_RC_PERIOD_MS         100u      // 遥控/IMU/CAN 状态行周期
#define DEBUG_MOTOR_PERIOD_MS      20u       // 电机 T/F/I 行周期（50Hz）

#endif // RM_FRAME_C_CONFIG_H
