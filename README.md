# RM2027 校内赛电控代码（BluePower）

RoboMaster 2027 校内赛机器人底盘控制代码，基于 **DJI RoboMaster 开发板 C 型（STM32F407IGH6）**。

## 硬件配置

| 项目 | 说明 |
|---|---|
| 主控 | RoboMaster 开发板 C 型（STM32F407IGH6，168MHz） |
| 底盘 | 4 × M3508 电机 + C620 电调，麦轮底盘，全部接在 **CAN1** |
| 电机 ID | FL=1，FR=2，BL=3，BR=4 |
| 遥控 | 天地飞 ET08 + RF206S 接收机，接收机 W.BUS 输出接 C 板 DBUS 接口 |
| 滑轨 | 竖直 M2006 + C610（CAN1 ID5）；前后 2 × 270° PWM 舵机，镜像放置（默认 SERVO_ID_3 / SERVO_ID_4） |
| 夹爪 | 2 × 270° PWM 舵机，接 C 板 PWM 排针 SERVO_ID_1 / SERVO_ID_2（TIM1 CH1/CH2） |
| IMU | 板载 BMI088（SPI1，用于无头模式航向估计） |

## 已实现功能

- **麦轮逆运动学**：前后/左右/自转 → 四轮转速（`userCode/tasks/Src/ChassisTask.cpp`）
- **无头模式**（场地坐标系 + 航向保持）与**车头模式**（`userCode/tasks/Src/ControlTask.cpp`）
- **遥控失联保护**：超过 100ms 收不到遥控帧强制停车
- **电机 ID 配置与冲突检测**（`userCode/devices/Src/Motor.cpp`），编译期 `static_assert` + 运行期检查
- **死区与主动刹车**：摇杆死区、平移/转向输出死区、零速主动刹车，静止不爬行、松手停得快
- **USB CDC 调试输出**：遥控通道解析结果 + 4 个电机的目标/反馈/电流（50Hz）
- **开关解码**：CH5~CH8 四个开关全部按原始值区间解出位置（天地飞实测 353 / 1024 / 1694）；**SA=模式、SB=竖直滑轨、SC=前后滑轨、SD=急停+复位**
- **双舵机夹爪**：LD 左旋钮（复用到 CH2）连续控制两个 270° PWM 舵机，最小端张开、最大端闭合；急停/失联时夹爪两路舵机断电
- **底盘总开关**：`Config.h` 的 `CHASSIS_DISABLE` 当前为 0（底盘已开启）；置 1 会禁用底盘输出。置 1 会忽略底盘摇杆输入并把四轮输出强制为 0，只保留 CAN 反馈，方便单独调滑轨/夹爪
- **竖直滑轨上限软限位**：用户 2026-11-20 要求先加 400° 到 7320.0°，再连续减 230° 到 7090.0°（先减 130° 到 7190°，本次再减 100°），随后又加 50° 到 7140.0°，再加 150° 到 7290.0°；上次 6890° 实测停在 6894.27°。之前 6930° 版本在 6851.45° 就触发编码器停转保护：降速段目标只剩 12.66 RPM，P-only 约 1.9A 推不动，被误判顶住；用户确认机械还能继续往上。现在 6600.0° 起按剩余行程线性降速，接近段 690°，但降速段最低保留 45 RPM（约 6.75A），不再一路降到 0。只限制向上，向下仍可退回。前提是每次上电/按 SD 时在最低点，0 才是真实最低点。
- **竖直滑轨编码器到位保护**：作为上限软限位失效、下限和堵转的兜底；不读电流，目标非零时 C610 编码器累计输出轴角度 250ms 内变化 <0.5°，判停转，停竖直滑轨；SB/SC 都回中后恢复。仍是事后保护，不能替代物理限位开关。
- **SD 急停复位**：SD 从非下档拨到下档的瞬间，底盘/竖直滑轨停车、四个舵机断电，IMU 当前航向记为 0，竖直滑轨当前位置记为最低点 0；前后舵机没有编码器，只断电、不记录位置；按住不反复清零

## 摇杆与开关

| 操作 | 功能 |
|---|---|
| SA 上档 | **无头模式**：右摇杆按场地坐标系平移，左摇杆左右改目标车头朝向（松手保持） |
| SA 下档 | **车头模式**：右摇杆前后左右，左摇杆左右自转 |
| SB 上 / 中 / 下 | 竖直滑轨：**上升（300 RPM）/ 停 / 下降（170 RPM）**；6600° 起线性降速，最低 45 RPM，7290° 自动停，向下仍可退回 |
| SC 上 / 中 / 下 | 前后滑轨（两个 270° 镜像舵机）：**上=持续前伸，中=停在当前目标，下=持续后收**；目标角按 150°/s 变化，用满 0~270°，到 270/0 端点自动停；上电/复位回 0°（当前安装停位） |
| LD 左旋钮 | **夹爪张开 ↔ 闭合**：复用到 CH2；旋钮最小端张开、最大端闭合，控制两个 270° PWM 舵机（需在遥控器把 CH2 控制源改为 LD） |
| SD 下档 | **急停 + 复位**：底盘停 + 竖直滑轨停 + 四个舵机断电；进入下档沿把 IMU 航向、竖直滑轨位置记为 0；前后舵机不记录位置（SC 下档不再做急停兜底） |

> **当前底盘已开启**：`Config.h` 的 `CHASSIS_DISABLE=0`，摇杆会驱动底盘；滑轨 SB/SC、夹爪 LD、SD 急停仍正常。调滑轨/夹爪时可临时改回 1，重新编译烧录。

> 注意：ET08 手册 P10 写明 **SA 是两档开关**、SB/SC 是三档、SD 是两档——所以 SA 只有 上=无头 / 下=车头 两个模式，没有"停车档"（停车用 SD）。
>
> 滑轨安全：代码里**没有物理限位开关**，但竖直滑轨已有**上限软限位**：按用户 2026-11-20 要求上限从 6890.0° 提高到 7290.0°；6600.0° 起按剩余行程线性降速，到 7290.0° 主动停。接近段 690°，300 RPM 满速约 0.38s，线性降速+45 RPM 接近合计约 0.95s；降速段最低保留 45 RPM（约 6.75A），避免最后目标太低、P-only 电流不足被编码器停转保护误判顶住。7290 只是命令上限，真正兜底仍是编码器停转保护；它比上次实测顶部 7096.38° 还高 193.6°，第一次必须手放 SD。向下仍放行；撞停/异响立即改回 6810 或更低。竖直滑轨另有**编码器到位保护**兜底：目标非零时，C610 输出轴角度在 250ms 内变化 <0.5°，就判停转/顶限位，停竖直滑轨，并要求 SB/SC 都回中才恢复。阈值在 Config.h 的 SLIDE_ENC_*；正常启动若被误判，先加大 SLIDE_ENC_STALL_MS，不要直接关掉。
>
> 上限软限位是**按每次上电位置为 0**算的：如果滑轨在半空断电再上电，0 就不是最低点，7290° 也会整体偏移。**烧录/复位也会把当前位置记为 0**；如果是在顶部或半空烧录，不要直接按 SB 上升——先 SB 下档降到底，再按一次 SD 下档再回上，把底部记为 0，然后才上升。编码器停转保护仍是撞到限位后的事后保护，不能替代物理限位开关：第一次顶到机械限位的冲击仍可能拉线，能加限位/缓冲就加。当前默认竖直 `SLIDE_LIFT_UP_RPM=300`、`SLIDE_LIFT_DOWN_RPM=170`、`USER_PID_KP=150`、`USER_PID_KI=0.0`、`USER_PID_KI_MAX=0`，速度环为 **P-only**（`SPEED_Single`、`anglePIDp=nullptr`，没有位置 PID，也没有积分；D 默认 0）。300 RPM 启动时 P 请求 45A，下降 170 RPM 请求 25.5A，都会被 10A 限幅；带载稳态会有速度误差，这是回到原来 P-only 的取舍。30 RPM 时空载实测约 29.4 RPM / 0.37A；300 是当前目标，尚未在当前限位参数下实测。M2006 P36 配 C610 空载 500 RPM、额定 416 RPM，300 RPM 约为额定的 72%，余量已经不大；要更快可以逐步加目标速度，但必须先确认滑轨行程/限位和机械能承受，别直接拉满 500。若带载掉速严重，先查机械阻力和供电，不要只堆 KP。第一次装机构仍建议单方向短点，确认 `SLIDE_LIFT_DIR` 后再连续运行；有条件仍应加物理限位/缓冲，软件保护已在 `UserTask.cpp` 里。
>
> 前后滑轨是**两个 270° PWM 舵机，镜像放置**，不是 C610：默认接 **SERVO_ID_3 / SERVO_ID_4**（C 板右起第 3/4 列，TIM1 CH3/CH4），左舵机 `SLIDE_FB_SERVO_ID_L=0x004`，右舵机 `SLIDE_FB_SERVO_ID_R=0x008`。镜像时右角 = 270° - 左角（`SLIDE_FB_SERVO_MIRROR=1`）。
>
> `SC 上档` 不再直接写 270°，而是让目标角按 `SLIDE_FB_JOG_DEG_PER_SEC=150°/s` 持续增加，直到 `SLIDE_FB_ANGLE_FRONT=270°`；`SC 下档` 持续减小到 `SLIDE_FB_ANGLE_BACK=0°`；`SC 中档` 冻结当前目标角，舵机走完最后一点目标后停在当前位置。上电/SD 复位回 `SLIDE_FB_ANGLE_BOOT=0°`（当前安装停位）。这样可以在 0°~270° 全行程中途停住，但位置是**开环目标**，不是编码器反馈，重载/背隙会有偏差；到 270/0 仍会停，不能无限往前走。中档不是切断 PWM 的瞬间急停，只是不再更新目标；要从当前位置立即断电停住，只能靠 SD 下档/遥控失联的 `UserStop()`。要真正任意位置闭环停，必须加位置反馈或换连续旋转舵机。第一次一定**脱开两侧连杆**、小行程试方向：如果两侧互相顶/嗡嗡响，先查 `SLIDE_FB_SERVO_MIRROR` 和左右 ID 是否接反；方向整体反了就对调 FRONT/BACK。现在按满 0~270° 配置，端点如果顶住/嗡嗡响，把 `SLIDE_FB_SERVO_MIN/MAX` 各收 2~3° 再试。
>
> 急停/遥控失联后，即使 SD 松开，也要先把 **SB、SC 都回中**，滑轨才会重新响应；这是 `ControlTask.cpp` 里的 `slideNeedsNeutral` 保护。前后舵机被 `UserStop()` 断电后，SB/SC 都回中解除 `slideNeedsNeutral`；SD 复位后目标角是当前安装停位 0°，SC 再上/下会从 0° 开始点动。
>
> SD 复位只在**从非下档拨到下档的瞬间**执行一次，按住不会反复清零。复位只是把“当前位置”记为软件 0 点：IMU 航向 0、竖直滑轨=最低；它**不会自动把竖直滑轨开到最低**，当前竖直滑轨已有 7290° 上限软限位（6600° 起线性降速，最低 45 RPM）。前后舵机没有编码器，SD 只断电、不记录“最后点”；要可重复的初始位置，靠 `SLIDE_FB_ANGLE_BOOT` 和机械安装。要建立可重复的竖直零点，先把滑轨手动放到最低，再拨 SD。复位后进无头模式也不会再用当前车头覆盖 IMU 零点（直到下一次 SD 或重新上电）；没按过 SD 时仍保持原逻辑，每次进无头把当前车头设为 0。

> 开关通道：CH5~CH8 已经全部解成 `rcInfo.sw[0..3]`。默认 **SB=CH5（竖直滑轨）、SC=CH6（前后滑轨）、SA=CH7（模式）、SD=CH8（急停+复位）**；需要在遥控器【通用功能】→【通道设置】里确认 CH5 的控制源是 SB、CH6 是 SC、辅助2 是 SA、辅助3 是 SD。如果实际分到别的通道，改 `Config.h` 里的 `RC_SW_IDX_SB/SC/SA/SD`（0~3 对应 CH5~CH8）。
>
> 夹爪通道：ET08 只有 8 个通道，LD 本身没有独立通道，所以代码复用原来空着的 **CH2**。请在遥控器【通用功能】→【通道设置】把 **CH2 的控制源从 J3 改成 LD**；CH2 原来是左摇杆上下，当前 `USE_LEFT_STICK_TRANSLATION=0`，底盘没有用它。改完后左摇杆上下不再有功能，这是用 LD 夹爪的代价。
> **不要把 `USE_LEFT_STICK_TRANSLATION` 改成 1**：那会把 CH2 变成左摇杆平移，和夹爪抢同一个通道；Config.h 里已加 `#error` 编译拦截。若确实要左摇杆平移，需把夹爪换到别的通道并改 `RC_GRIPPER_CH`。
> 摇杆映射可用 `ControlTask.cpp` 顶部 `USE_LEFT_STICK_TRANSLATION` 宏切换（1=左摇杆平移，需左摇杆双回中；0=右摇杆平移）。
>
> 夹爪舵机默认接 **SERVO_ID_1 / SERVO_ID_2**（TIM1 CH1/CH2），对应 `UserTask.cpp` 里的 `clawLInit/clawRInit`；接线不同就改这两个 `.servoID`。这两个是 **270° PWM 舵机**：0~270° 对应 0.5~2.5ms、50Hz，代码里用 `POSITION_270` 类型；不要再用 180° 的映射。上电默认到 `GRIPPER_BOOT_ANGLE=GRIPPER_OPEN_ANGLE=225°` 最张开位（右舵机镜像为 45°），等遥控有效后再由 LD 接管；如果上电就顶限位/嗡嗡响，立即断电，把 `GRIPPER_OPEN_ANGLE` 收小。实测上电到 20° 时左爪转到最里侧并顶住，说明 **20° 更像闭合端，不是张开端**；因此默认改为 `GRIPPER_OPEN_ANGLE=225°`、`GRIPPER_CLOSE_ANGLE=30°`，闭合端留 10° 余量；张开端从 150° 加到 180°、210° 仍不够，现加到 225° 试行程。**如果 225° 还不到张开位、或 30° 夹不紧，再把张开角放宽到 240°；如果上电/旋到端点仍然顶限位/堵转/嗡嗡响，立即断电，不要硬顶。** 实测这枚 LD 在 CH2 上的原始行程约 **353~1907**（不是 0~2047），`GRIPPER_RAW_MIN/MAX` 已按此标定；换遥控器/重新映射后要重新读 `debugChMin/Max` 标定。 右舵机默认镜像（`GRIPPER_RIGHT_MIRROR=1`，右角 = 270° - 左角）；如果张开/闭合方向反了，对调 OPEN/CLOSE；如果右舵机不是对称安装，把 `GRIPPER_RIGHT_MIRROR` 改成 0。两个大扭矩舵机堵转电流很大，建议用外部 5–6V BEC 独立供电并与 C 板共地，不要只靠 C 板 5V。

## 参数统一管理（userCode/Inc/Config.h）

所有**需要按实车/手感调整**的常数都集中在 [userCode/Inc/Config.h](userCode/Inc/Config.h)，改参数只改这一个文件：

| 分组 | 内容 |
|---|---|
| 1. 底盘几何/标定 | `WHEEL_DIAMETER`、`TRACK_WIDTH`、`WHEEL_BASE`、`REDUCTION_RATIO`、`ROTATION_CALIB` |
| 2. 底盘电机 ID / 总开关 | `CHASSIS_ID_FL/FR/BL/BR`（对应 C620 ID 1~4）、`CHASSIS_DISABLE`（1=禁用底盘输出，0=正常） |
| 3. 速度环 PID | `CHASSIS_PID_KP/KI/KD`、限幅、`CHASSIS_PID_OUT_MAX`、`MOTOR_STOP_DEADBAND_RPM` |
| 4. 驾驶手感/无头 | 最大速度/转向、各类死区、方向修正、摇杆映射开关 |
| 5. 遥控开关映射 | `RC_SW_IDX_SB/SC/SA/SD`、`SA_IS_THREE_POSITION`、开关原始值阈值、SBUS 参数 |
| 6. IMU | `IMU_YAW_SIGN`、零偏校准采样数、静止死区、SPI 分频 |
| 7. 滑轨 | 竖直：`USER_MOTOR_*`、`SLIDE_LIFT_UP_RPM`/`SLIDE_LIFT_DOWN_RPM`、`SLIDE_LIFT_DIR`、`SLIDE_LIFT_MAX_DEG`、`SLIDE_LIFT_SLOWDOWN_DEG`、`SLIDE_LIFT_MIN_APPROACH_RPM`、`SLIDE_ENC_*`；前后舵机：`SLIDE_FB_SERVO_ID_L/R`、`SLIDE_FB_SERVO_RANGE`、`SLIDE_FB_SERVO_MIRROR`、`SLIDE_FB_SERVO_MIN/MAX`、`SLIDE_FB_ANGLE_FRONT/STOP/BACK/BOOT`、`SLIDE_FB_JOG_DEG_PER_SEC` |
| 8. 夹爪 | `RC_GRIPPER_CH`、`GRIPPER_RAW_MIN/MAX`、`GRIPPER_SERVO_RANGE`、`GRIPPER_BOOT_ANGLE`、`GRIPPER_OPEN/CLOSE_ANGLE`、`GRIPPER_SERVO_MIN/MAX`、`GRIPPER_RIGHT_MIRROR` |
| 9. 调试输出 | USB CDC 打印周期（含夹爪原始值 `G=`） |

> **不搬进来的**：协议/寄存器/位掩码类定义（`MOTOR_ID_*`、`SERVO_ID_*`、BMI088 寄存器地址、`INRANGE`/`AFFINE` 工具宏）——它们属于驱动接口，不属于可调参数。
> Keil 工程已在 `MDK-ARM/RM_Frame_C.uvprojx` 的 IncludePath 里加上 `../userCode/Inc`；CMake 已加 `userCode/Inc`。

## 编译

### Keil MDK（Windows）

打开 `MDK-ARM/RM_Frame_C.uvprojx`，编译并下载。

### CMake + arm-none-eabi-gcc（macOS / Linux / Windows）

```bash
cmake -S . -B build
cmake --build build -j
```

需要 `arm-none-eabi-gcc` 在 PATH 中（macOS 可直接用 STM32CubeIDE 自带工具链）。
产物：`build/RM_Frame_C.elf` / `.hex` / `.bin`。

## 烧录

- **SWD**：ST-Link + STM32CubeProgrammer / OpenOCD（C 板 J8 SWD 接口）
- **USB DFU**：短接 BOOT 配置接口后经 Micro-USB 用 dfu-util / STM32CubeProgrammer 烧录 `.bin`

## 目录结构

```text
├── Src/ Inc/            CubeMX 外设初始化（CAN/USART/TIM/SPI/USB 等）
├── Drivers/             STM32F4 HAL + CMSIS
├── Middlewares/         USB Device 库（CDC）
├── userCode/
│   ├── Inc/Config.h     **全车可调参数统一管理（改参数只看这一个文件）**
│   ├── devices/         设备抽象：Motor（C620 PID）、Servo、RemoteControl（DBUS/W.BUS）、IMU（BMI088）
│   └── tasks/           控制任务：ChassisTask（麦轮解算）、ControlTask（模式/摇杆）、UserTask（自定义）
├── startup/             GCC 启动文件
├── MDK-ARM/             Keil 工程
├── documents/           设计/调试说明文档
├── CMakeLists.txt       CMake 构建脚本（CubeMX 生成）
└── RM_Frame_C.ioc       CubeMX 工程文件
```

## 说明

- 本仓库仅包含**电控代码**，机械设计、赛务资料等不在此仓库。
- 代码基于 DJI RoboMaster 校内赛电控培训框架修改，仓库沿用其 **AGPL-3.0** 许可证（见 [LICENSE](LICENSE)）。
