# Backlight-fix version 20:
# The LCD test file works, while v19 shows splash then black.
# Most likely cause: Pin(25) backlight object was local and got garbage-collected
# in the menu loop, turning the LCD backlight off.  Keep it as a global object
# and refresh it before every Display.show_image().
# LCD official-fix version:
# 1) No libs.PipeLine display path.
# 2) Use official WonderMK/JD9852 flow: Sensor -> Display.init(Display.JD9852, 320x240) -> MediaManager.init -> backlight -> sensor.run.
# 3) Draw menu/task pages with RGB565 image + Display.show_image, same idea as official touch demos and k230_main_v3.py.
# 钢球检测 + 坐标系 + 步进电机闭环
# 摄像头垂直向下, 距白色管道 25cm
# 基于 13 脚本 + k230_main_1 的电机控制
# 原点锁定后 → 参考滚球/板球控制的绝对目标位置式闭环

# LCD 黑屏修复: 不再使用 libs.PipeLine 的显示通道!
# 原因: PipeLine.create() 只支持 "hdmi"/"lcd"(ST7701) 两种 display_mode,
#       传 "jd9852" 会落入 else 分支用 ST7701 驱动初始化 JD9852 屏幕 -> 黑屏.
#       且 PipeLine 的 display_size 默认 [1920,1080], 全链路尺寸都错.
# 修复: 完全仿照 k230_main_v3.py(显示正常)的架构:
#       Sensor 取帧 + 显式 Display.init(JD9852, 320x240) + RGB565 buffer 直接显示.
from libs.YOLO import YOLO11
from libs.Utils import *
from media.sensor import *
from media.display import *
from media.media import *
import image
import os, sys, gc, time
from machine import Pin, UART, FPIOA, TOUCH

# ========== 视觉参数 (和13一致) ==========
kmodel_path = "/sdcard/models/steel_ball_yolo11_320.kmodel"
labels = ["steel_ball"]
model_input_size = [320, 320]
display_mode = "jd9852"
rgb888p_size = [320, 240]

confidence_threshold = 0.5
nms_threshold = 0.45
max_boxes_num = 50

# ======== 标定+刻度 ========
CALIB_SECONDS   = 3
STABLE_THRESH   = 3
ORIGIN_RADIUS   = 8
PIXELS_PER_CM   = 10.7       # 调这个!
TICK_SMALL_H    = 4
TICK_LARGE_H    = 8
# ==========================

# ======== Touch menu / task selection ========
# Screen is 320x240 on JD9852. Text is ASCII for reliable K230 font display.
UI_MENU = 0
UI_TASK6_SELECT = 1
UI_RUNNING = 2

MODE_NONE = 0
MODE_TASK3 = 3          # Task 3: O -> +5cm -> -5cm
MODE_TASK45 = 45        # Task 4/5: moving car, keep ball at O
MODE_TASK6 = 6          # Task 6: moving car, keep ball at selected target

EXIT_BTN_W = 74
EXIT_BTN_H = 34
TOUCH_HIT_PAD = 8
TOUCH_DEBOUNCE_MS = 70

# Task 6 target selection range. Touch UP/DOWN changes 1cm each time.
TASK6_TARGET_MIN_CM = -12
TASK6_TARGET_MAX_CM = 12
TASK6_TARGET_STEP_CM = 1
TASK6_DEFAULT_TARGET_CM = 0
TASK6_FINAL_ERR_CM = 1.0
TASK6_FINAL_VEL_CM_S = 1.6
TASK6_STABLE_FRAMES = 10


# ======== 电机参数 (复用 k230_main_1) ========
MOTOR_ADDR   = 1
MOTOR_RPM    = 1100
MOTOR_ACC    = 220
UART_BAUD    = 115200

# 角度限幅
MAX_DEG      = 30.0          # 最大转动角度 (°)
PULSES_PER_DEG = 142         # 256细分: 51200/360 ≈ 142
MAX_ANGLE_PULSES = int(MAX_DEG * PULSES_PER_DEG)  # ±4260

# 串口绝对位置模式运动速度由 MOTOR_RPM/MOTOR_ACC 决定，闭环只更新目标位置

# cm→脉冲 初始估计 (视觉闭环会自补偿, 不准也没关系)
CM_TO_PULSE = 340
# ============================================

# ======== ★ PID 参数 (task3-v1: 参考 DIANSAI 的绝对目标位置式控制) ★ ========
# 参考 DIANSAI/Core/Src/ball_balance.c：
#   target_offset = Kp * position_error + Ki * integral - Kv * ball_velocity
# 然后把 target_offset 作为“相对平衡点的绝对脉冲目标”发给步进电机。
# 这样电机不是每帧累加走一小步，而是立刻追到新的反倾目标，响应会明显更快。

# 如果现场发现控制方向完全反了，只改这一项为 -1。
CONTROL_DIR = 1

# 位置环：单位约为 pulses/cm。球偏得越远，目标倾角越大。
KP_POS = 100.0
# Gain schedule: far = faster pullback, near zero = softer to reduce overshoot.
KP_NEAR = 92.0
KP_MID = 150.0
KP_FAR = 172.0
KP_MID_ERR_CM = 0.75
KP_FAR_ERR_CM = 3.8
# 小积分用于消除最后 1~3cm 的静差，不能太大，否则容易越积越斜。
KI_POS = 18.0
# 速度反馈/提前量：球往正方向跑时输出负方向，先反倾抵消速度。
KD_VEL = 52.0
# 球已经向原点运动时，P 项不要继续猛推，主要交给 D 项提前刹车，减少过冲。
P_TOWARD_SCALE = 0.58
TOWARD_FULL_BRAKE_ERR_CM = 0.75  # ???????????????? -5 ????
P_TOWARD_SCALE_FAR = 0.88       # ????????????P ?????
D_TOWARD_SCALE_FAR = 0.25       # ?????????????? -4cm ????
NEG_APPROACH_HOLD_ERR_CM = 0.35 # ??? -5 ?????????? -4.3cm ??
NEG_APPROACH_MIN_PULSES = 620   # ???????
NEG_APPROACH_ERR_GAIN = 280     # ? -5 ??????????
NEG_APPROACH_MAX_PULSES = 1180  # ?????????
NEG_APPROACH_FAST_VEL_CM_S = 5.0 # ?????????? D ??

# reachfix5: -5cm landing guard.  Logs showed v=-5cm/s near -4.5cm,
# then D released/reversed target too hard (+200 pulses), so the ball rebounded
# and finally tended to sit around -4cm.  Keep a small negative landing tilt
# until close enough, and cap positive braking near -5cm.
NEG_LAND_ERR_CM = 0.90
NEG_LAND_HOLD_ERR_CM = 0.72
NEG_LAND_MIN_NEG_PULSES = 360
NEG_LAND_BRAKE_CAP_SLOW = 100
NEG_LAND_BRAKE_CAP_FAST = 150
NEG_LAND_FAST_VEL_CM_S = 3.0
NEG_FINAL_STATIC_LIMIT_ERR_CM = 1.10
NEG_FINAL_STATIC_CAP = 720
NEG_SETTLE_ERR_CM = 0.20
NEG_SETTLE_VEL_CM_S = 2.8
NEG_SETTLE_HOLD_DELTA_PULSES = 55
NEG_SETTLE_MAX_NEG_PULSES = 380
NEG_SETTLE_MAX_POS_PULSES = 120
# reachfix7: fixed low-speed creep toward -5.  This is only active when
# the ball is slow and still before -5, so it solves stopping at -4.2~-4.4
# without adding high-speed overshoot.
NEG_CREEP_ERR_CM = 1.05
NEG_CREEP_RELEASE_ERR_CM = 0.28
NEG_CREEP_VEL_CM_S = 1.7
NEG_CREEP_MIN_PULSES = 900
NEG_CREEP_ERR_GAIN = 180
NEG_CREEP_MAX_PULSES = 1120
# reachfix8: if still stuck around -4.2~-4.5 even with NCREEP, use a short
# stronger pulse kick instead of permanently increasing the final tilt.
NEG_KICK_ERR_CM = 1.10
NEG_KICK_RELEASE_ERR_CM = 0.30
NEG_KICK_VEL_CM_S = 0.45
NEG_KICK_STUCK_MS = 300
NEG_KICK_ON_MS = 240
NEG_KICK_PERIOD_MS = 420
NEG_KICK_MIN_PULSES = 1500
NEG_KICK_ERR_GAIN = 220
NEG_KICK_MAX_PULSES = 1750
# reachfix9: stronger negative return to -5.  The last logs show the ball
# parked around -4.1 with target=-858, so the final approach needed more force
# instead of more waiting.
POS_TOWARD_FULL_BRAKE_ERR_CM = 1.25 # +5 ???????????????
POS_P_TOWARD_SCALE_FAR = 0.62      # +5 ?????????? P
POS_D_TOWARD_SCALE_FAR = 0.85      # +5 ?????? D ??
POS_SOFT_CAP_ERR_CM = 1.60         # +5 ?????????????
POS_SOFT_CAP_BASE = 220
POS_SOFT_CAP_GAIN = 360
# 静止在 1~3cm 拉不回来时，说明目标倾角太小/静摩擦吃掉了，给一个低速静态补偿。
STATIC_BOOST_MIN_PULSES = 360
STATIC_BOOST_MAX_PULSES = 2100
STATIC_BOOST_RAMP_PER_S = 1600
STATIC_BOOST_ERR_CM = 0.35
STATIC_BOOST_VEL_CM_S = 1.2
STATIC_BOOST_DELAY_MS = 90     # ???????????????????????
STATIC_BOOST_ERR_GAIN = 300     # ???????????????? +4cm/-2cm ??

# 只在小误差内才允许积分；超出范围清积分，避免大偏差时积分拖慢回正。
I_ACTIVE_ERR_CM = 1.2
I_LIMIT = 6.0
I_STUCK_LEAK = 0.70

# 速度滤波：采用 DIANSAI 同款一阶低通，Hz 越高越灵敏，越低越稳。
VEL_FILTER_HZ = 8.0
MAX_BALL_VEL_CM_S = 90.0
TWO_PI = 6.2831853

# 目标位置限幅：保护机构。2600 脉冲约 18°，仍小于 MAX_DEG=30°。
MAX_TARGET_OFFSET_PULSES = 3500
TARGET_DEADBAND_PULSES = 10
TARGET_SEND_DEADBAND_PULSES = 10
TARGET_SLEW_PULSES_PER_S = 10000 # ???????????????????

# 球位置/速度死区
DEADZONE_CM = 0.10
STOP_VEL_CM_S = 0.55

# ======== Task3 / Task4-5 / Task6 profile mapping ========
# [Task3] O -> +5cm -> -5cm
TASK3_MOTOR_ACC = 220
TASK3_KP_NEAR = KP_NEAR
TASK3_KP_MID = KP_MID
TASK3_KP_FAR = KP_FAR
TASK3_KP_MID_ERR_CM = KP_MID_ERR_CM
TASK3_KP_FAR_ERR_CM = KP_FAR_ERR_CM
TASK3_KI_POS = KI_POS
TASK3_KD_VEL = KD_VEL
TASK3_P_TOWARD_SCALE = P_TOWARD_SCALE
TASK3_STATIC_BOOST_MIN_PULSES = STATIC_BOOST_MIN_PULSES
TASK3_STATIC_BOOST_MAX_PULSES = STATIC_BOOST_MAX_PULSES
TASK3_STATIC_BOOST_RAMP_PER_S = STATIC_BOOST_RAMP_PER_S
TASK3_STATIC_BOOST_ERR_CM = STATIC_BOOST_ERR_CM
TASK3_STATIC_BOOST_VEL_CM_S = STATIC_BOOST_VEL_CM_S
TASK3_STATIC_BOOST_DELAY_MS = STATIC_BOOST_DELAY_MS
TASK3_STATIC_BOOST_ERR_GAIN = STATIC_BOOST_ERR_GAIN
TASK3_TARGET_SLEW_PULSES_PER_S = TARGET_SLEW_PULSES_PER_S
TASK3_I_ACTIVE_ERR_CM = I_ACTIVE_ERR_CM
TASK3_I_LIMIT = I_LIMIT
TASK3_VEL_FILTER_HZ = VEL_FILTER_HZ
TASK3_MAX_TARGET_OFFSET_PULSES = MAX_TARGET_OFFSET_PULSES
TASK3_TARGET_DEADBAND_PULSES = TARGET_DEADBAND_PULSES
TASK3_TARGET_SEND_DEADBAND_PULSES = TARGET_SEND_DEADBAND_PULSES
TASK3_DEADZONE_CM = DEADZONE_CM
TASK3_STOP_VEL_CM_S = STOP_VEL_CM_S

# [Task4/5] moving car, hold ball at origin
TASK45_TARGET_CM = 0.0
TASK45_MOTOR_ACC = 230
TASK45_KP_NEAR = 105.0
TASK45_KP_MID = 130.0
TASK45_KP_FAR = 155.0
TASK45_KP_MID_ERR_CM = 0.8
TASK45_KP_FAR_ERR_CM = 3.5
TASK45_KI_POS = 12.0
TASK45_KD_VEL = 48.0
TASK45_P_TOWARD_SCALE = 0.68
TASK45_STATIC_BOOST_MIN_PULSES = 260
TASK45_STATIC_BOOST_MAX_PULSES = 1400
TASK45_STATIC_BOOST_RAMP_PER_S = 1100
TASK45_STATIC_BOOST_ERR_CM = 0.22
TASK45_STATIC_BOOST_VEL_CM_S = 1.5
TASK45_STATIC_BOOST_DELAY_MS = 0
TASK45_STATIC_BOOST_ERR_GAIN = 0
TASK45_TARGET_SLEW_PULSES_PER_S = 20000
TASK45_I_ACTIVE_ERR_CM = 2.2
TASK45_I_LIMIT = 10.0
TASK45_VEL_FILTER_HZ = 14.0
TASK45_MAX_TARGET_OFFSET_PULSES = 3600
TASK45_TARGET_DEADBAND_PULSES = 6
TASK45_TARGET_SEND_DEADBAND_PULSES = 4
TASK45_DEADZONE_CM = 0.12
TASK45_STOP_VEL_CM_S = 0.6

# Task4/5 and Task6 moving-car disturbance rejection.
RAW_VEL_LEAD_GAIN = 8.0
AWAY_BOOST_ERR_CM = 0.55
AWAY_BOOST_MIN_PULSES = 120
AWAY_BOOST_VEL_GAIN = 14.0
AWAY_BOOST_MAX_PULSES = 420

# [Task6] moving car, hold selected target; negative side is tuned stronger
TASK6_MOTOR_ACC = 230
TASK6_KP_NEAR = 112.0
TASK6_KP_MID = 145.0
TASK6_KP_FAR = 170.0
TASK6_KP_MID_ERR_CM = 0.9
TASK6_KP_FAR_ERR_CM = 3.6
TASK6_KI_POS = 14.0
TASK6_KD_VEL = 50.0
TASK6_P_TOWARD_SCALE = 0.64
TASK6_STATIC_BOOST_MIN_PULSES = 300
TASK6_STATIC_BOOST_MAX_PULSES = 1650
TASK6_STATIC_BOOST_RAMP_PER_S = 1250
TASK6_STATIC_BOOST_ERR_CM = 0.25
TASK6_STATIC_BOOST_VEL_CM_S = 1.4
TASK6_STATIC_BOOST_DELAY_MS = 60
TASK6_STATIC_BOOST_ERR_GAIN = 220
TASK6_TARGET_SLEW_PULSES_PER_S = 18000
TASK6_I_ACTIVE_ERR_CM = 2.0
TASK6_I_LIMIT = 9.0
TASK6_VEL_FILTER_HZ = 12.0
TASK6_MAX_TARGET_OFFSET_PULSES = 3700
TASK6_TARGET_DEADBAND_PULSES = 6
TASK6_TARGET_SEND_DEADBAND_PULSES = 4
TASK6_DEADZONE_CM = 0.12
TASK6_STOP_VEL_CM_S = 0.6

# Task6 fuzzy-PID multipliers. These are the first parameters to tune for Task6.
TASK6_FUZZY_NEG_KP_MUL_NEAR = 1.12
TASK6_FUZZY_NEG_KP_MUL_MID = 1.18
TASK6_FUZZY_NEG_KP_MUL_FAR = 1.22
TASK6_FUZZY_NEG_D_MUL_NEAR = 0.92
TASK6_FUZZY_NEG_D_MUL_MID = 0.82
TASK6_FUZZY_NEG_D_MUL_FAR = 0.70
TASK6_FUZZY_POS_KP_MUL_NEAR = 1.00
TASK6_FUZZY_POS_KP_MUL_MID = 1.04
TASK6_FUZZY_POS_KP_MUL_FAR = 1.08
TASK6_FUZZY_POS_D_MUL_NEAR = 1.02
TASK6_FUZZY_POS_D_MUL_MID = 1.00
TASK6_FUZZY_POS_D_MUL_FAR = 0.94
TASK6_FUZZY_FAST_VEL_CM_S = 4.0
TASK6_FUZZY_FAST_D_MUL = 1.18

# 丢球若干帧后回到水平基准
LOST_RETURN_FRAMES = 6

# 调试打印
DEBUG_PID = True
DEBUG_EVERY_N = 5        # 每N帧打印一次 (1=逐帧，方便回传调参日志)
DEBUG_CSV = True          # 打印 csv 行，复制给我后更容易分析
DEBUG_CSV_HEADER_N = 40   # 每隔N行重复打印一次表头
DEBUG_MOTOR_CMD = True    # 打印实际下发给电机的绝对位置命令
DEBUG_MOTOR_SKIP = False  # 若为True，也打印因变化太小而跳过发送的命令

# ======== Task 3 state machine: O -> +5cm -> -5cm ========
STATE_TASK3_TO_POS = 1
STATE_TASK3_TO_NEG = 2
STATE_TASK3_DONE = 3

TASK3_POS_CM = 5.0
TASK3_NEG_CM = -5.0
TASK3_TURN_ERR_CM = 0.38       # turn back after entering +5cm +/-0.65cm
TASK3_FINAL_ERR_CM = 0.40      # final band, stricter than +/-1cm requirement
TASK3_FINAL_VEL_CM_S = 1.4
TASK3_STABLE_FRAMES = 10
TASK3_TIMEOUT_MS = 5000

_task_state = STATE_TASK3_TO_POS
_task_start_ms = 0
_task_stable_frames = 0
_task_done_printed = False
_task_timeout_printed = False
target_cm = TASK3_POS_CM
# ==========================================================

# ========== 全局 ==========
_sensor = None
_yolo = None
_fps = None
_display_w = 320
_display_h = 240
_lcd_buf = None       # RGB565 direct LCD UI buffer for menu/select screens
_lcd_backlight = None # keep Pin(25) alive; otherwise GC may turn LCD black
_ui_show_cnt = 0
_uart = None

# 原点
_origin = None
_origin_locked = False
_calib_start_ticks = 0
_calib_last_pos = None
_ball_last_cm = 0.0     # 上一帧球位(cm), 用于速度估算
_ball_last_vel = 0.0    # 上一帧球速(cm/s), 用于加速度估算
_ball_lost = 0           # 连续丢帧计数

# PID 状态
_pid_i_pos = 0.0
_pid_last_err = 0.0
_pid_last_target_offset = 0.0  # ???PID?????????????
_last_predicted = None  # 上一帧预测位置, 用于检测穿靶
_motor_active = False    # 原点锁定后才激活
_motor_target_pulses = 0 # 当前已经下发给驱动器的绝对目标位置(原点清零后)
_last_frame_ms = 0       # 上一帧时间戳, 精确计算 dt
_dbg_cnt = 0             # 调试计数器
_motor_cmd_cnt = 0       # 已下发电机命令计数
_csv_header_cnt = 0      # CSV表头重复计数
_static_stuck_ms = 0     # ????????(ms)?????????
_static_last_sign = 0    # ??????

# Touch/menu runtime state
_tp = None
_ui_state = UI_MENU
_active_mode = MODE_NONE
_task6_target_cm = TASK6_DEFAULT_TARGET_CM
_last_touch_ms = 0
_touch_down = False
_touch_x = 0
_touch_y = 0

# Mode run statistics / stable indication
_run_frame_cnt = 0
_run_start_ms = 0
_run_last_summary_ms = 0
_run_max_abs_err = 0.0
_run_outside_frames = 0

# ========== UART + 电机 (复用 k230_main_1) ==========
def init_uart():
    global _uart
    fpioa = FPIOA()
    fpioa.set_function(32, fpioa.UART3_TXD)
    fpioa.set_function(33, fpioa.UART3_RXD)
    _uart = UART(UART.UART3, baudrate=UART_BAUD,
                 bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                 stop=UART.STOPBITS_ONE)
    print("[motor] UART3 init OK, baud=%d" % UART_BAUD)

def send_motor_cmd(addr, direction, pulses):
    """Emm42 相对位置模式：保留备用。"""
    if pulses <= 0:
        return
    rpm = MOTOR_RPM
    cmd = bytearray(13)
    cmd[0] = addr
    cmd[1] = 0xFD
    cmd[2] = direction       # 0=CW, 1=CCW
    cmd[3] = (rpm >> 8) & 0xFF
    cmd[4] = rpm & 0xFF
    cmd[5] = MOTOR_ACC
    cmd[6] = (pulses >> 24) & 0xFF
    cmd[7] = (pulses >> 16) & 0xFF
    cmd[8] = (pulses >> 8) & 0xFF
    cmd[9] = pulses & 0xFF
    cmd[10] = 0              # 相对模式
    cmd[11] = 0
    cmd[12] = 0x6B           # 校验
    _uart.write(cmd)


def send_motor_abs(addr, target_pulses, force=False):
    """Emm42 绝对位置模式：参考 DIANSAI，直接下发相对平衡点的目标位置。"""
    global _motor_target_pulses, _motor_cmd_cnt

    if target_pulses > MAX_TARGET_OFFSET_PULSES:
        target_pulses = MAX_TARGET_OFFSET_PULSES
    elif target_pulses < -MAX_TARGET_OFFSET_PULSES:
        target_pulses = -MAX_TARGET_OFFSET_PULSES

    target_pulses = int(target_pulses)
    old_target = _motor_target_pulses
    delta_target = target_pulses - old_target
    if (not force) and abs(delta_target) < TARGET_SEND_DEADBAND_PULSES:
        if DEBUG_MOTOR_SKIP:
            try:
                print("[mot_skip] t=%d tar=%+d old=%+d d=%+d" %
                      (time.ticks_ms(), target_pulses, old_target, delta_target))
            except:
                pass
        return False

    direction = 0 if target_pulses >= 0 else 1
    pulses = abs(target_pulses)
    rpm = MOTOR_RPM
    cmd = bytearray(13)
    cmd[0] = addr
    cmd[1] = 0xFD
    cmd[2] = direction
    cmd[3] = (rpm >> 8) & 0xFF
    cmd[4] = rpm & 0xFF
    cmd[5] = MOTOR_ACC
    cmd[6] = (pulses >> 24) & 0xFF
    cmd[7] = (pulses >> 16) & 0xFF
    cmd[8] = (pulses >> 8) & 0xFF
    cmd[9] = pulses & 0xFF
    cmd[10] = 1              # 绝对位置模式
    cmd[11] = 0              # 不使用多机同步
    cmd[12] = 0x6B
    _uart.write(cmd)
    _motor_target_pulses = target_pulses
    _motor_cmd_cnt += 1
    if DEBUG_MOTOR_CMD:
        try:
            print("[mot]#%d t=%d tar=%+d old=%+d d=%+d dir=%d pulse=%d rpm=%d acc=%d force=%d" %
                  (_motor_cmd_cnt, time.ticks_ms(), target_pulses, old_target,
                   delta_target, direction, pulses, rpm, MOTOR_ACC, 1 if force else 0))
        except:
            pass
    return True


def motor_enable(addr, on):
    cmd = bytearray([addr, 0xF3, 0xAB, on, 0x00, 0x6B])
    _uart.write(cmd)


def motor_stop(addr):
    """Emm42 立即停止。"""
    cmd = bytearray([addr, 0xFE, 0x98, 0x00, 0x6B])
    _uart.write(cmd)


def motor_clear_position(addr):
    """把驱动器当前位置清零；原点锁定时调用，让绝对位置模式以当前水平点为0。"""
    global _motor_target_pulses
    cmd = bytearray([addr, 0x0A, 0x6D, 0x6B])
    _uart.write(cmd)
    _motor_target_pulses = 0
    try:
        time.sleep_ms(20)
        _uart.read()  # 清掉可能的应答，避免串口缓存堆积
    except:
        pass

# ========== Mode profile / Task6 fuzzy gain ==========
def apply_pid_profile(mode):
    global MOTOR_ACC, KP_NEAR, KP_MID, KP_FAR, KP_MID_ERR_CM, KP_FAR_ERR_CM
    global KI_POS, KD_VEL, P_TOWARD_SCALE, STATIC_BOOST_MIN_PULSES
    global STATIC_BOOST_MAX_PULSES, STATIC_BOOST_RAMP_PER_S, STATIC_BOOST_ERR_CM
    global STATIC_BOOST_VEL_CM_S, STATIC_BOOST_DELAY_MS, STATIC_BOOST_ERR_GAIN, TARGET_SLEW_PULSES_PER_S
    global I_ACTIVE_ERR_CM, I_LIMIT, VEL_FILTER_HZ
    global MAX_TARGET_OFFSET_PULSES, TARGET_DEADBAND_PULSES, TARGET_SEND_DEADBAND_PULSES
    global DEADZONE_CM, STOP_VEL_CM_S

    if mode == MODE_TASK45:
        MOTOR_ACC = TASK45_MOTOR_ACC
        KP_NEAR = TASK45_KP_NEAR; KP_MID = TASK45_KP_MID; KP_FAR = TASK45_KP_FAR
        KP_MID_ERR_CM = TASK45_KP_MID_ERR_CM; KP_FAR_ERR_CM = TASK45_KP_FAR_ERR_CM
        KI_POS = TASK45_KI_POS; KD_VEL = TASK45_KD_VEL; P_TOWARD_SCALE = TASK45_P_TOWARD_SCALE
        STATIC_BOOST_MIN_PULSES = TASK45_STATIC_BOOST_MIN_PULSES
        STATIC_BOOST_MAX_PULSES = TASK45_STATIC_BOOST_MAX_PULSES
        STATIC_BOOST_RAMP_PER_S = TASK45_STATIC_BOOST_RAMP_PER_S
        STATIC_BOOST_ERR_CM = TASK45_STATIC_BOOST_ERR_CM
        STATIC_BOOST_VEL_CM_S = TASK45_STATIC_BOOST_VEL_CM_S
        STATIC_BOOST_DELAY_MS = TASK45_STATIC_BOOST_DELAY_MS
        STATIC_BOOST_ERR_GAIN = TASK45_STATIC_BOOST_ERR_GAIN
        TARGET_SLEW_PULSES_PER_S = TASK45_TARGET_SLEW_PULSES_PER_S
        I_ACTIVE_ERR_CM = TASK45_I_ACTIVE_ERR_CM; I_LIMIT = TASK45_I_LIMIT
        VEL_FILTER_HZ = TASK45_VEL_FILTER_HZ
        MAX_TARGET_OFFSET_PULSES = TASK45_MAX_TARGET_OFFSET_PULSES
        TARGET_DEADBAND_PULSES = TASK45_TARGET_DEADBAND_PULSES
        TARGET_SEND_DEADBAND_PULSES = TASK45_TARGET_SEND_DEADBAND_PULSES
        DEADZONE_CM = TASK45_DEADZONE_CM; STOP_VEL_CM_S = TASK45_STOP_VEL_CM_S
    elif mode == MODE_TASK6:
        MOTOR_ACC = TASK6_MOTOR_ACC
        KP_NEAR = TASK6_KP_NEAR; KP_MID = TASK6_KP_MID; KP_FAR = TASK6_KP_FAR
        KP_MID_ERR_CM = TASK6_KP_MID_ERR_CM; KP_FAR_ERR_CM = TASK6_KP_FAR_ERR_CM
        KI_POS = TASK6_KI_POS; KD_VEL = TASK6_KD_VEL; P_TOWARD_SCALE = TASK6_P_TOWARD_SCALE
        STATIC_BOOST_MIN_PULSES = TASK6_STATIC_BOOST_MIN_PULSES
        STATIC_BOOST_MAX_PULSES = TASK6_STATIC_BOOST_MAX_PULSES
        STATIC_BOOST_RAMP_PER_S = TASK6_STATIC_BOOST_RAMP_PER_S
        STATIC_BOOST_ERR_CM = TASK6_STATIC_BOOST_ERR_CM
        STATIC_BOOST_VEL_CM_S = TASK6_STATIC_BOOST_VEL_CM_S
        STATIC_BOOST_DELAY_MS = TASK6_STATIC_BOOST_DELAY_MS
        STATIC_BOOST_ERR_GAIN = TASK6_STATIC_BOOST_ERR_GAIN
        TARGET_SLEW_PULSES_PER_S = TASK6_TARGET_SLEW_PULSES_PER_S
        I_ACTIVE_ERR_CM = TASK6_I_ACTIVE_ERR_CM; I_LIMIT = TASK6_I_LIMIT
        VEL_FILTER_HZ = TASK6_VEL_FILTER_HZ
        MAX_TARGET_OFFSET_PULSES = TASK6_MAX_TARGET_OFFSET_PULSES
        TARGET_DEADBAND_PULSES = TASK6_TARGET_DEADBAND_PULSES
        TARGET_SEND_DEADBAND_PULSES = TASK6_TARGET_SEND_DEADBAND_PULSES
        DEADZONE_CM = TASK6_DEADZONE_CM; STOP_VEL_CM_S = TASK6_STOP_VEL_CM_S
    else:
        MOTOR_ACC = TASK3_MOTOR_ACC
        KP_NEAR = TASK3_KP_NEAR; KP_MID = TASK3_KP_MID; KP_FAR = TASK3_KP_FAR
        KP_MID_ERR_CM = TASK3_KP_MID_ERR_CM; KP_FAR_ERR_CM = TASK3_KP_FAR_ERR_CM
        KI_POS = TASK3_KI_POS; KD_VEL = TASK3_KD_VEL; P_TOWARD_SCALE = TASK3_P_TOWARD_SCALE
        STATIC_BOOST_MIN_PULSES = TASK3_STATIC_BOOST_MIN_PULSES
        STATIC_BOOST_MAX_PULSES = TASK3_STATIC_BOOST_MAX_PULSES
        STATIC_BOOST_RAMP_PER_S = TASK3_STATIC_BOOST_RAMP_PER_S
        STATIC_BOOST_ERR_CM = TASK3_STATIC_BOOST_ERR_CM
        STATIC_BOOST_VEL_CM_S = TASK3_STATIC_BOOST_VEL_CM_S
        STATIC_BOOST_DELAY_MS = TASK3_STATIC_BOOST_DELAY_MS
        STATIC_BOOST_ERR_GAIN = TASK3_STATIC_BOOST_ERR_GAIN
        TARGET_SLEW_PULSES_PER_S = TASK3_TARGET_SLEW_PULSES_PER_S
        I_ACTIVE_ERR_CM = TASK3_I_ACTIVE_ERR_CM; I_LIMIT = TASK3_I_LIMIT
        VEL_FILTER_HZ = TASK3_VEL_FILTER_HZ
        MAX_TARGET_OFFSET_PULSES = TASK3_MAX_TARGET_OFFSET_PULSES
        TARGET_DEADBAND_PULSES = TASK3_TARGET_DEADBAND_PULSES
        TARGET_SEND_DEADBAND_PULSES = TASK3_TARGET_SEND_DEADBAND_PULSES
        DEADZONE_CM = TASK3_DEADZONE_CM; STOP_VEL_CM_S = TASK3_STOP_VEL_CM_S


def task6_fuzzy_gain(kp_base, kd_base, target_cm, abs_err, ball_vel):
    if target_cm < -0.1:
        if abs_err >= KP_FAR_ERR_CM:
            kp = kp_base * TASK6_FUZZY_NEG_KP_MUL_FAR
            kd = kd_base * TASK6_FUZZY_NEG_D_MUL_FAR
        elif abs_err >= KP_MID_ERR_CM:
            kp = kp_base * TASK6_FUZZY_NEG_KP_MUL_MID
            kd = kd_base * TASK6_FUZZY_NEG_D_MUL_MID
        else:
            kp = kp_base * TASK6_FUZZY_NEG_KP_MUL_NEAR
            kd = kd_base * TASK6_FUZZY_NEG_D_MUL_NEAR
    else:
        if abs_err >= KP_FAR_ERR_CM:
            kp = kp_base * TASK6_FUZZY_POS_KP_MUL_FAR
            kd = kd_base * TASK6_FUZZY_POS_D_MUL_FAR
        elif abs_err >= KP_MID_ERR_CM:
            kp = kp_base * TASK6_FUZZY_POS_KP_MUL_MID
            kd = kd_base * TASK6_FUZZY_POS_D_MUL_MID
        else:
            kp = kp_base * TASK6_FUZZY_POS_KP_MUL_NEAR
            kd = kd_base * TASK6_FUZZY_POS_D_MUL_NEAR
    if abs(ball_vel) > TASK6_FUZZY_FAST_VEL_CM_S:
        kd *= TASK6_FUZZY_FAST_D_MUL
    return kp, kd


# ========== PID 控制 (task3-v1: 绝对目标位置式 P + 速度D) ==========
def pid_control(ball_cx_cm, dt_s, target_cm):
    global _pid_i_pos, _pid_last_err, _pid_last_target_offset, _ball_last_cm, _ball_last_vel, _last_predicted
    global _dbg_cnt, _csv_header_cnt, _static_stuck_ms, _static_last_sign
    global _active_mode

    if dt_s <= 0 or dt_s > 0.2:
        dt_s = 0.033

    # --- 速度估计 + 限幅 + 一阶低通，参考 DIANSAI 的 ball_balance.c ---
    raw_vel = (ball_cx_cm - _ball_last_cm) / max(0.01, dt_s)
    if raw_vel > MAX_BALL_VEL_CM_S:
        raw_vel = MAX_BALL_VEL_CM_S
    elif raw_vel < -MAX_BALL_VEL_CM_S:
        raw_vel = -MAX_BALL_VEL_CM_S

    omega_dt = TWO_PI * VEL_FILTER_HZ * dt_s
    filter_alpha = omega_dt / (1.0 + omega_dt)
    ball_vel = _ball_last_vel + filter_alpha * (raw_vel - _ball_last_vel)

    # error > 0：球在目标负方向，需要平台往正方向给目标倾角
    error = target_cm - ball_cx_cm
    if abs(error) < DEADZONE_CM:
        error_for_p = 0.0
    else:
        error_for_p = error

    # Low-speed stuck detection: ball is not moving but still away from 0cm.
    stuck_active = False
    static_out = 0.0
    if abs(error_for_p) >= STATIC_BOOST_ERR_CM and abs(ball_vel) <= STATIC_BOOST_VEL_CM_S:
        stuck_active = True

    # I only trims small residual error; when stuck, leak I to avoid overshoot.
    if stuck_active:
        _pid_i_pos *= I_STUCK_LEAK
    elif abs(error_for_p) <= I_ACTIVE_ERR_CM and error_for_p != 0:
        _pid_i_pos += error_for_p * dt_s
        if _pid_i_pos > I_LIMIT:
            _pid_i_pos = I_LIMIT
        elif _pid_i_pos < -I_LIMIT:
            _pid_i_pos = -I_LIMIT
    else:
        _pid_i_pos = 0.0

    # Single position loop + D lead.
    moving_toward = (error_for_p * ball_vel) > 0 and abs(ball_vel) > 0.8
    abs_err = abs(error_for_p)
    if abs_err >= KP_FAR_ERR_CM:
        kp_now = KP_FAR
    elif abs_err >= KP_MID_ERR_CM:
        kp_now = KP_MID
    else:
        kp_now = KP_NEAR

    kd_now = KD_VEL
    fuzzy_out = False
    if _active_mode == MODE_TASK6:
        kp_now, kd_now = task6_fuzzy_gain(kp_now, kd_now, target_cm, abs_err, ball_vel)
        fuzzy_out = True

    p_out = kp_now * error_for_p
    d_out = -kd_now * ball_vel
    # The previous smooth version braked too early: at -3.5cm -> -5cm, D cancelled P
    # and the motor target quickly returned near 0.  Only use full braking very close
    # to the target; while still >0.75cm away, keep enough tilt to continue moving.
    if moving_toward:
        if target_cm > 0.1:
            # +5 side was too aggressive / overshot: brake earlier and keep more D.
            if abs_err > POS_TOWARD_FULL_BRAKE_ERR_CM:
                p_out *= POS_P_TOWARD_SCALE_FAR
                d_out *= POS_D_TOWARD_SCALE_FAR
            else:
                p_out *= P_TOWARD_SCALE
                # full D near +5
        else:
            # -5 side stopped around -4.3: use weak D until very near target.
            if abs_err > TOWARD_FULL_BRAKE_ERR_CM:
                p_out *= P_TOWARD_SCALE_FAR
                d_out *= D_TOWARD_SCALE_FAR
            else:
                p_out *= P_TOWARD_SCALE
                # full D near -5
    i_out = KI_POS * _pid_i_pos

    # Dynamic static compensation: delay first, then ramp.
    # ???????????????????????????? 200+ ???????
    if stuck_active:
        sign = 1 if error_for_p > 0 else -1
        if sign != _static_last_sign:
            _static_stuck_ms = 0
        _static_last_sign = sign
        _static_stuck_ms += int(dt_s * 1000)
        if _static_stuck_ms >= STATIC_BOOST_DELAY_MS:
            ramp_ms = _static_stuck_ms - STATIC_BOOST_DELAY_MS
            # Adaptive unstick: the farther from target, the larger the minimum tilt.
            # This keeps the no-shake behavior near target, but avoids stopping at +4cm / -2cm.
            static_mag = STATIC_BOOST_MIN_PULSES + int(STATIC_BOOST_ERR_GAIN * abs_err)
            static_mag += int(STATIC_BOOST_RAMP_PER_S * (ramp_ms / 1000.0))
            if static_mag > STATIC_BOOST_MAX_PULSES:
                static_mag = STATIC_BOOST_MAX_PULSES
            static_out = sign * static_mag
    else:
        _static_stuck_ms = 0
        _static_last_sign = 0

    # reachfix6: cap static boost in the final -5cm corridor.  We still need
    # enough tilt to break static friction, but the previous unlimited ramp kept
    # changing the motor command between -4 and -5 and caused oscillation.
    neg_static_cap = False
    if target_cm < -0.1 and abs_err < NEG_FINAL_STATIC_LIMIT_ERR_CM:
        if static_out < -NEG_FINAL_STATIC_CAP:
            static_out = -NEG_FINAL_STATIC_CAP
            neg_static_cap = True
        elif static_out > NEG_FINAL_STATIC_CAP:
            static_out = NEG_FINAL_STATIC_CAP
            neg_static_cap = True

    raw_d_out = 0.0
    away_out = 0.0
    moving_away = False
    if _active_mode == MODE_TASK45 or _active_mode == MODE_TASK6:
        raw_d_out = -RAW_VEL_LEAD_GAIN * raw_vel
        moving_away = (error_for_p * ball_vel) < -2.0
        if abs_err >= AWAY_BOOST_ERR_CM and moving_away:
            away_mag = AWAY_BOOST_MIN_PULSES + int(AWAY_BOOST_VEL_GAIN * abs(ball_vel))
            if away_mag > AWAY_BOOST_MAX_PULSES:
                away_mag = AWAY_BOOST_MAX_PULSES
            away_out = away_mag if error_for_p > 0 else -away_mag

    target_offset = (p_out + i_out + d_out + raw_d_out + away_out + static_out) * CONTROL_DIR

    # Positive-side soft cap: +5cm can be reached, but it was a bit too strong/overshooting.
    # When already moving toward +5 and close to target, limit positive tilt and let D brake.
    pos_soft = False
    if target_cm > 0.1 and moving_toward and error_for_p > 0 and abs_err < POS_SOFT_CAP_ERR_CM:
        pos_cap = POS_SOFT_CAP_BASE + int(POS_SOFT_CAP_GAIN * abs_err)
        if target_offset > pos_cap * CONTROL_DIR:
            target_offset = pos_cap * CONTROL_DIR
            pos_soft = True

    # Negative-side approach hold:
    # Data shows the ball starts moving at -3.1~-3.5cm, then STATIC clears and D unloads
    # the target to -200~0 too early.  While it is still far from -5cm and not moving
    # too fast, keep a minimum negative tilt; release it close to target for braking.
    approach_hold = False
    approach_min = 0
    if target_cm < -0.1 and error_for_p < -NEG_APPROACH_HOLD_ERR_CM:
        if ball_vel > -NEG_APPROACH_FAST_VEL_CM_S:
            approach_min = NEG_APPROACH_MIN_PULSES + int(NEG_APPROACH_ERR_GAIN * (abs_err - NEG_APPROACH_HOLD_ERR_CM))
            if approach_min > NEG_APPROACH_MAX_PULSES:
                approach_min = NEG_APPROACH_MAX_PULSES
            # CONTROL_DIR=1 on current hardware. Keep sign with computed output for safety.
            min_target = -approach_min * CONTROL_DIR
            if CONTROL_DIR >= 0:
                if target_offset > min_target:
                    target_offset = min_target
                    approach_hold = True
            else:
                if target_offset < min_target:
                    target_offset = min_target
                    approach_hold = True

    # reachfix5 negative landing guard:
    # Near -5cm, the raw D term may command a large positive target while the ball
    # is still moving left.  That is correct for braking, but too much positive
    # tilt made it bounce back and settle near -4cm.  Limit this final braking
    # and keep a small negative target until the ball is close enough to -5.
    neg_land = False
    if target_cm < -0.1 and abs_err < NEG_LAND_ERR_CM:
        # before target, still moving toward -5: do not let D unload to 0/+ too early
        if error_for_p < 0 and ball_vel < -0.8 and abs_err > NEG_LAND_HOLD_ERR_CM:
            min_neg_target = -NEG_LAND_MIN_NEG_PULSES * CONTROL_DIR
            if CONTROL_DIR >= 0:
                if target_offset > min_neg_target:
                    target_offset = min_neg_target
                    neg_land = True
            else:
                if target_offset < min_neg_target:
                    target_offset = min_neg_target
                    neg_land = True

        # cap positive braking/reverse near -5 to avoid rebounding back to -4
        brake_cap = NEG_LAND_BRAKE_CAP_FAST if abs(ball_vel) > NEG_LAND_FAST_VEL_CM_S else NEG_LAND_BRAKE_CAP_SLOW
        pos_brake_cap = brake_cap * CONTROL_DIR
        if CONTROL_DIR >= 0:
            if target_offset > pos_brake_cap:
                target_offset = pos_brake_cap
                neg_land = True
        else:
            if target_offset < pos_brake_cap:
                target_offset = pos_brake_cap
                neg_land = True

    # reachfix7 final creep:
    # If it is slow/stuck around -4.2~-4.6, give a fixed negative target until
    # it reaches about -4.66cm.  Once speed rises, release it for D braking.
    neg_creep = False
    if target_cm < -0.1 and error_for_p < -NEG_CREEP_RELEASE_ERR_CM and abs_err < NEG_CREEP_ERR_CM and abs(ball_vel) < NEG_CREEP_VEL_CM_S:
        creep_pulses = NEG_CREEP_MIN_PULSES + int(NEG_CREEP_ERR_GAIN * (abs_err - NEG_CREEP_RELEASE_ERR_CM))
        if creep_pulses > NEG_CREEP_MAX_PULSES:
            creep_pulses = NEG_CREEP_MAX_PULSES
        creep_target = -creep_pulses * CONTROL_DIR
        if CONTROL_DIR >= 0:
            if target_offset > creep_target:
                target_offset = creep_target
                neg_creep = True
        else:
            if target_offset < creep_target:
                target_offset = creep_target
                neg_creep = True

    # reachfix8 stuck pulse kick:
    # At -4.2~-4.5 the log shows target=-841 for >4s but pos does not change.
    # That means the final creep torque is below static friction.  Give a short
    # stronger negative kick, then release; this is less oscillatory than raising
    # the continuous hold target all the time.
    neg_kick = False
    if target_cm < -0.1 and error_for_p < -NEG_KICK_RELEASE_ERR_CM and abs_err < NEG_KICK_ERR_CM and abs(ball_vel) < NEG_KICK_VEL_CM_S and _static_stuck_ms > NEG_KICK_STUCK_MS:
        kick_phase = _static_stuck_ms % NEG_KICK_PERIOD_MS
        if kick_phase < NEG_KICK_ON_MS:
            kick_pulses = NEG_KICK_MIN_PULSES + int(NEG_KICK_ERR_GAIN * (abs_err - NEG_KICK_RELEASE_ERR_CM))
            if kick_pulses > NEG_KICK_MAX_PULSES:
                kick_pulses = NEG_KICK_MAX_PULSES
            kick_target = -kick_pulses * CONTROL_DIR
            if CONTROL_DIR >= 0:
                if target_offset > kick_target:
                    target_offset = kick_target
                    neg_kick = True
            else:
                if target_offset < kick_target:
                    target_offset = kick_target
                    neg_kick = True

    # reachfix6 final settle deadband:
    # In -4.25~-5.75cm and low/medium speed, avoid updating motor every frame.
    # This reduces the visible shaking while keeping enough authority to stay near -5.
    neg_settle = False
    if (not neg_creep) and (not neg_kick) and target_cm < -0.1 and abs_err < NEG_SETTLE_ERR_CM and abs(ball_vel) < NEG_SETTLE_VEL_CM_S:
        max_neg = -NEG_SETTLE_MAX_NEG_PULSES * CONTROL_DIR
        max_pos = NEG_SETTLE_MAX_POS_PULSES * CONTROL_DIR
        if CONTROL_DIR >= 0:
            if target_offset < max_neg:
                target_offset = max_neg
                neg_settle = True
            elif target_offset > max_pos:
                target_offset = max_pos
                neg_settle = True
        else:
            if target_offset > max_neg:
                target_offset = max_neg
                neg_settle = True
            elif target_offset < max_pos:
                target_offset = max_pos
                neg_settle = True
        if abs(target_offset - _pid_last_target_offset) < NEG_SETTLE_HOLD_DELTA_PULSES:
            target_offset = _pid_last_target_offset
            neg_settle = True

    # 位置和速度都很小时，强制回水平基准，避免小抖动不停发命令
    idle = False
    if abs(error) < DEADZONE_CM and abs(ball_vel) < STOP_VEL_CM_S:
        target_offset = 0.0
        _pid_i_pos = 0.0
        _static_stuck_ms = 0
        _static_last_sign = 0
        idle = True

    # 目标限幅
    clipped = False
    if target_offset > MAX_TARGET_OFFSET_PULSES:
        target_offset = MAX_TARGET_OFFSET_PULSES
        clipped = True
    elif target_offset < -MAX_TARGET_OFFSET_PULSES:
        target_offset = -MAX_TARGET_OFFSET_PULSES
        clipped = True

    # 目标死区
    if abs(target_offset) < TARGET_DEADBAND_PULSES:
        target_offset = 0.0

    # ?????????????????????????????
    # IDLE ???? 0???????????????????
    slewed = False
    if idle:
        _pid_last_target_offset = 0.0
    else:
        max_delta = int(TARGET_SLEW_PULSES_PER_S * dt_s)
        if max_delta < 80:
            max_delta = 80
        delta_out = target_offset - _pid_last_target_offset
        if delta_out > max_delta:
            target_offset = _pid_last_target_offset + max_delta
            slewed = True
        elif delta_out < -max_delta:
            target_offset = _pid_last_target_offset - max_delta
            slewed = True
        _pid_last_target_offset = target_offset

    target_offset_i = int(target_offset + 0.5) if target_offset >= 0 else int(target_offset - 0.5)
    _pid_last_err = error
    _last_predicted = ball_cx_cm + ball_vel * 0.15

    if DEBUG_PID:
        _dbg_cnt += 1
        if _dbg_cnt % DEBUG_EVERY_N == 0:
            flags = ""
            if idle:
                flags += "IDLE "
            if moving_toward:
                flags += "TOWARD "
            if stuck_active:
                flags += "STUCK "
            if moving_away:
                flags += "AWAY "
            if fuzzy_out:
                flags += "FZ "
            if static_out != 0.0:
                flags += "STATIC "
            if neg_static_cap:
                flags += "NSCAP "
            if approach_hold:
                flags += "NHOLD "
            if pos_soft:
                flags += "PSOFT "
            if neg_land:
                flags += "NLAND "
            if neg_creep:
                flags += "NCREEP "
            if neg_kick:
                flags += "NKICK "
            if neg_settle:
                flags += "NSET "
            if clipped:
                flags += "CLIP "
            if slewed:
                flags += "SLEW "
            now_dbg = time.ticks_ms()
            print("[pid]#%d t=%d pos=%.2f tgt=%.2f err=%.2f v=%.1f raw_v=%.1f | "
                  "kp=%.0f P=%+.0f I=%+.1f D=%+.0f S=%+.0f stuck=%d | target=%+d mtar=%+d dt=%d | %s" %
                  (_dbg_cnt, now_dbg, ball_cx_cm, target_cm, error, ball_vel, raw_vel,
                   kp_now, p_out, i_out, d_out, static_out, _static_stuck_ms,
                   target_offset_i, _motor_target_pulses, int(dt_s * 1000), flags))
            if DEBUG_CSV:
                if (_csv_header_cnt % DEBUG_CSV_HEADER_N) == 0:
                    print("csv,t_ms,frame,dt_ms,pos_cm,target_cm,err_cm,raw_v_cm_s,vel_cm_s,kp,P,I,D,S,stuck_ms,target_pulse,motor_pulse,flags")
                _csv_header_cnt += 1
                print("csv,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%.2f,%.1f,%.1f,%d,%d,%d,%s" %
                      (now_dbg, _dbg_cnt, int(dt_s * 1000), ball_cx_cm, target_cm,
                       error, raw_vel, ball_vel, kp_now, p_out, i_out, d_out, static_out,
                       _static_stuck_ms, target_offset_i, _motor_target_pulses, flags))

    return target_offset_i, ball_vel, error

# ========== 视觉 (同13) ==========
def init_camera():
    global _sensor, _yolo, _fps, _display_w, _display_h, _lcd_buf, _lcd_backlight

    # JD9852 real LCD is 320x240.  Do not use PipeLine.get_display_size() here.
    _display_w = 320
    _display_h = 240

    # Follow official touch/display examples and k230_main_v3.py.
    # Key point: initialize the JD9852 LCD directly, then MediaManager,
    # then turn on backlight and show an RGB565 splash/menu image.
    _sensor = Sensor()
    _sensor.reset()
    _sensor.set_framesize(width=_display_w, height=_display_h)
    _sensor.set_pixformat(PIXEL_FORMAT_YUV_SEMIPLANAR_420)
    _sensor.set_framesize(w=_display_w, h=_display_h, chn=CAM_CHN_ID_2)
    _sensor.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)

    Display.init(Display.JD9852, width=_display_w, height=_display_h)
    MediaManager.init()

    try:
        _lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        _lcd_backlight.value(1)
        time.sleep_ms(80)
        print("[lcd] backlight ON pin25, global hold")
    except Exception as e:
        _lcd_backlight = None
        print("[lcd] backlight set failed: %s" % e)

    _sensor.run()

    _lcd_buf = image.Image(_display_w, _display_h, image.RGB565)
    _lcd_buf.clear()
    _lcd_buf.draw_rectangle(0, 0, _display_w, _display_h, color=(10,10,10), fill=True)
    _lcd_buf.draw_string_advanced(18, 18, 24, "LCD INIT OK V20", color=(0,255,0))
    _lcd_buf.draw_string_advanced(18, 54, 16, "JD9852 320x240 direct", color=(255,255,0))
    _lcd_buf.draw_string_advanced(18, 82, 16, "Loading YOLO...", color=(200,200,200))
    lcd_keep_on()
    Display.show_image(_lcd_buf)
    print("[ui] RGB565 LCD splash shown, %dx%d" % (_display_w, _display_h))

    _yolo = YOLO11(
        task_type="detect", mode="video",
        kmodel_path=kmodel_path, labels=labels,
        rgb888p_size=rgb888p_size,
        model_input_size=model_input_size,
        display_size=[_display_w, _display_h],
        conf_thresh=confidence_threshold,
        nms_thresh=nms_threshold,
        max_boxes_num=max_boxes_num,
        debug_mode=0
    )
    _yolo.config_preprocess()

    # Important: YOLO/config_preprocess uses a lot of media memory.
    # Recreate the RGB565 LCD UI buffer after that, so the menu buffer is fresh.
    try:
        _lcd_buf = image.Image(_display_w, _display_h, image.RGB565)
        _lcd_buf.clear()
        print("[ui] LCD buffer recreated after YOLO")
    except Exception as e:
        print("[ui] LCD buffer recreate failed: %s" % e)

    _fps = time.clock()
    print("[init] camera + yolo ready, %dx%d" % (_display_w, _display_h))

def detect_ball():
    global _fps
    _fps.tick()
    os.exitpoint()
    img = _sensor.snapshot(chn=CAM_CHN_ID_2)
    res = _yolo.run(img.to_numpy_ref())

    best = None; best_box = None
    if res and len(res[0]) > 0:
        boxes = res[0]; scores = res[2]
        for i in range(len(boxes)):
            x = int(round(boxes[i][0])); y = int(round(boxes[i][1]))
            w = int(round(boxes[i][2])); h = int(round(boxes[i][3]))
            cx = x + w // 2; cy = y + h // 2; s = float(scores[i])
            if best is None or s > best[2]:
                best = [cx, cy, s]; best_box = [x, y, w, h]
    if best and best_box:
        return [best[0], best[1], best[2], best_box[0], best_box[1],
                best_box[2], best_box[3]]
    return None

# ========== 主循环 ==========

# ========== Touch/menu UI helpers ==========
def init_touch():
    global _tp
    try:
        _tp = TOUCH(0)
        print("[touch] init OK")
    except Exception as e:
        _tp = None
        print("[touch] init failed: %s" % e)


def read_touch():
    global _last_touch_ms, _touch_down, _touch_x, _touch_y
    if _tp is None:
        return None
    try:
        p = _tp.read(1)
        if p == () or p is None:
            return None
        pt = p[0]
        ev = int(pt.event)
        if ev == 0:
            return None

        x = int(pt.x)
        y = int(_display_h - pt.y)
        now = time.ticks_ms()

        if ev == 2:  # down
            _touch_down = True
            _touch_x = x
            _touch_y = y
            return None

        if ev == 3:  # move
            if _touch_down:
                _touch_x = x
                _touch_y = y
            return None

        # up / release: emit one tap only
        if time.ticks_diff(now, _last_touch_ms) < TOUCH_DEBOUNCE_MS:
            _touch_down = False
            return None

        _last_touch_ms = now
        _touch_down = False
        if _touch_x != 0 or _touch_y != 0:
            return (_touch_x, _touch_y, ev)
        return (x, y, ev)
    except:
        _touch_down = False
        return None


def touch_in(t, x, y, w, h, pad=TOUCH_HIT_PAD):
    if not t:
        return False
    tx, ty = t[0], t[1]
    return tx >= (x - pad) and tx <= (x + w + pad) and ty >= (y - pad) and ty <= (y + h + pad)


def exit_button_rect():
    return (_display_w - EXIT_BTN_W - 4, 4, EXIT_BTN_W, EXIT_BTN_H)


def is_exit_touch(t):
    x, y, w, h = exit_button_rect()
    return touch_in(t, x, y, w, h)


def lcd_keep_on():
    # Keep/recover the LCD backlight pin high.
    # In v19 Pin(25) was local; after YOLO/motor allocations or gc,
    # the backlight could be released and the screen became black.
    global _lcd_backlight
    try:
        if _lcd_backlight is None:
            _lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        _lcd_backlight.value(1)
    except Exception as e:
        # Do not spam every frame; menu/running display should continue trying.
        pass


def osd_clear():
    # 清空 RGB565 UI buffer (原来清 _pl.osd_img, 现在显示全走 _lcd_buf)
    try:
        _lcd_buf.clear()
    except:
        pass


def draw_btn(x, y, w, h, label, color):
    # RGB565 buffer 上画按钮 (color 为 (R,G,B) 3元组, 不再用 ARGB8888 的 4元组)
    try:
        _lcd_buf.draw_rectangle(x, y, w, h, color=color, fill=True)
        _lcd_buf.draw_rectangle(x, y, w, h, color=(255,255,255), thickness=1)
        _lcd_buf.draw_string_advanced(x + 8, y + 9, 18, label, color=(255,255,255))
    except:
        pass


def draw_exit_button():
    x, y, w, h = exit_button_rect()
    draw_btn(x, y, w, h, "EXIT", (220,0,0))


def lcd_draw_btn(x, y, w, h, label, color):
    # Menu/select screens must be drawn on an RGB565 image and sent directly
    # with Display.show_image(); drawing only on Pipeline OSD can be invisible
    # on JD9852 because OSD is just a transparent overlay.
    _lcd_buf.draw_rectangle(x, y, w, h, color=color, fill=True)
    _lcd_buf.draw_rectangle(x, y, w, h, color=(255,255,255), thickness=1)
    _lcd_buf.draw_string_advanced(x + 8, y + 9, 18, label, color=(255,255,255))


def draw_lcd_exit_button():
    x, y, w, h = exit_button_rect()
    lcd_draw_btn(x, y, w, h, "EXIT", (220,0,0))


def draw_menu_screen():
    # Direct RGB565 menu display. Background is bright gray to avoid black-screen confusion.
    global _lcd_buf, _ui_show_cnt
    try:
        if _lcd_buf is None:
            _lcd_buf = image.Image(_display_w, _display_h, image.RGB565)
        _lcd_buf.clear()
        _lcd_buf.draw_rectangle(0, 0, _display_w, _display_h, color=(45,45,45), fill=True)
        _lcd_buf.draw_string_advanced(36, 10, 26, "TASK MENU", color=(0,255,0))
        lcd_draw_btn(20, 48, 280, 42, "1  TASK3  +5/-5", (0,150,0))
        lcd_draw_btn(20, 100, 280, 42, "2  TASK4/5  ORIGIN", (0,90,220))
        lcd_draw_btn(20, 152, 280, 42, "3  TASK6  TARGET", (170,0,210))
        _lcd_buf.draw_string_advanced(20, 208, 14, "V21 LCD robust", color=(255,255,255))
        lcd_keep_on()
        Display.show_image(_lcd_buf)
        _ui_show_cnt += 1
        if _ui_show_cnt <= 3:
            print("[ui] menu image shown #%d" % _ui_show_cnt)
    except Exception as e:
        print("[ui] menu draw failed: %s" % e)


def draw_task6_select_screen():
    global _lcd_buf
    try:
        _lcd_buf.clear()
        _lcd_buf.draw_rectangle(0, 0, _display_w, _display_h, color=(10,10,10), fill=True)
        _lcd_buf.draw_string_advanced(18, 10, 22, "Task6 Target Select", color=(255,255,0))
        draw_lcd_exit_button()
        _lcd_buf.draw_string_advanced(42, 68, 22, "Target", color=(200,200,200))
        sign = "+" if _task6_target_cm > 0 else ""
        _lcd_buf.draw_string_advanced(42, 98, 42, "%s%d cm" % (sign, _task6_target_cm), color=(0,255,255))
        lcd_draw_btn(230, 54, 70, 46, "UP", (0,140,0))
        lcd_draw_btn(230, 116, 70, 46, "DOWN", (0,100,180))
        lcd_draw_btn(35, 175, 165, 45, "START", (180,80,0))
        _lcd_buf.draw_string_advanced(212, 183, 14, "range -12~+12", color=(180,180,180))
        lcd_keep_on()
        Display.show_image(_lcd_buf)
    except Exception as e:
        print("[ui] task6 draw failed: %s" % e)


def get_mode_name(mode):
    if mode == MODE_TASK3:
        return "TASK3"
    if mode == MODE_TASK45:
        return "TASK4/5"
    if mode == MODE_TASK6:
        return "TASK6"
    return "MENU"


def get_current_target_cm():
    if _active_mode == MODE_TASK3:
        if _task_state == STATE_TASK3_TO_POS:
            return TASK3_POS_CM
        return TASK3_NEG_CM
    if _active_mode == MODE_TASK45:
        return TASK45_TARGET_CM
    if _active_mode == MODE_TASK6:
        return float(_task6_target_cm)
    return 0.0


def reset_run_state():
    global _origin, _origin_locked, _calib_start_ticks, _calib_last_pos, _motor_active
    global _ball_last_cm, _ball_last_vel, _ball_lost, _pid_i_pos, _pid_last_err
    global _pid_last_target_offset, _last_predicted, _last_frame_ms
    global _dbg_cnt, _csv_header_cnt, _static_stuck_ms, _static_last_sign
    global _task_state, _task_start_ms, _task_stable_frames, _task_done_printed, _task_timeout_printed
    global target_cm, _run_frame_cnt, _run_start_ms, _run_last_summary_ms, _run_max_abs_err, _run_outside_frames

    _origin = None; _origin_locked = False; _calib_start_ticks = 0; _calib_last_pos = None
    _motor_active = False; _ball_last_cm = 0.0; _ball_last_vel = 0.0; _ball_lost = 0
    _pid_i_pos = 0.0; _pid_last_err = 0.0; _pid_last_target_offset = 0.0; _last_predicted = None
    _last_frame_ms = time.ticks_ms(); _dbg_cnt = 0; _csv_header_cnt = 0
    _static_stuck_ms = 0; _static_last_sign = 0
    _task_state = STATE_TASK3_TO_POS; _task_start_ms = 0; _task_stable_frames = 0
    _task_done_printed = False; _task_timeout_printed = False
    target_cm = get_current_target_cm()
    _run_frame_cnt = 0; _run_start_ms = 0; _run_last_summary_ms = 0
    _run_max_abs_err = 0.0; _run_outside_frames = 0


def start_mode(mode):
    global _ui_state, _active_mode
    _active_mode = mode
    apply_pid_profile(mode)
    reset_run_state()
    _ui_state = UI_RUNNING
    try:
        motor_enable(MOTOR_ADDR, 1)
        time.sleep_ms(20)
        send_motor_abs(MOTOR_ADDR, 0, True)
    except:
        pass
    print("[ui] start %s, wait origin calibration" % get_mode_name(mode))
    if mode == MODE_TASK3:
        print("[task3] O -> +%.1fcm -> %.1fcm" % (TASK3_POS_CM, TASK3_NEG_CM))
    elif mode == MODE_TASK45:
        print("[task45] moving hold origin target=%.1fcm" % TASK45_TARGET_CM)
    elif mode == MODE_TASK6:
        print("[task6] hold selected target=%+.1fcm" % float(_task6_target_cm))


def exit_to_menu():
    global _ui_state, _active_mode, _origin_locked, _origin, _motor_active, _calib_last_pos
    try:
        send_motor_abs(MOTOR_ADDR, 0, True)
        time.sleep_ms(60)
        motor_stop(MOTOR_ADDR)
    except:
        pass
    _motor_active = False
    _origin_locked = False
    _origin = None
    _calib_last_pos = None
    _active_mode = MODE_NONE
    _ui_state = UI_MENU
    print("[ui] EXIT -> menu")


def handle_menu_touch(t):
    global _ui_state
    if not t:
        return
    if touch_in(t, 20, 48, 280, 42):
        start_mode(MODE_TASK3)
    elif touch_in(t, 20, 100, 280, 42):
        start_mode(MODE_TASK45)
    elif touch_in(t, 20, 152, 280, 42):
        _ui_state = UI_TASK6_SELECT
        print("[ui] Task6 target select")


def handle_task6_select_touch(t):
    global _ui_state, _task6_target_cm
    if not t:
        return
    if is_exit_touch(t):
        _ui_state = UI_MENU
        print("[ui] Task6 select exit")
    elif touch_in(t, 230, 54, 70, 46):
        _task6_target_cm += TASK6_TARGET_STEP_CM
        if _task6_target_cm > TASK6_TARGET_MAX_CM:
            _task6_target_cm = TASK6_TARGET_MAX_CM
        print("[task6_select] target=%+dcm" % _task6_target_cm)
    elif touch_in(t, 230, 116, 70, 46):
        _task6_target_cm -= TASK6_TARGET_STEP_CM
        if _task6_target_cm < TASK6_TARGET_MIN_CM:
            _task6_target_cm = TASK6_TARGET_MIN_CM
        print("[task6_select] target=%+dcm" % _task6_target_cm)
    elif touch_in(t, 35, 175, 165, 45):
        start_mode(MODE_TASK6)


def on_origin_locked(cx, cy):
    global _origin, _origin_locked, _motor_active, _last_frame_ms, _task_state, _task_start_ms
    global _task_stable_frames, _task_done_printed, _task_timeout_printed, target_cm
    global _ball_last_cm, _ball_last_vel, _pid_i_pos, _pid_last_err, _pid_last_target_offset
    global _static_stuck_ms, _static_last_sign, _last_predicted
    global _run_start_ms, _run_last_summary_ms, _run_frame_cnt, _run_max_abs_err, _run_outside_frames

    _origin = (cx, cy)
    _origin_locked = True
    _motor_active = True
    _ball_last_cm = 0.0; _ball_last_vel = 0.0
    _pid_i_pos = 0.0; _pid_last_err = 0.0; _pid_last_target_offset = 0.0
    _static_stuck_ms = 0; _static_last_sign = 0; _last_predicted = None
    _last_frame_ms = time.ticks_ms()
    _task_state = STATE_TASK3_TO_POS
    _task_start_ms = _last_frame_ms
    _task_stable_frames = 0; _task_done_printed = False; _task_timeout_printed = False
    _run_start_ms = _last_frame_ms; _run_last_summary_ms = _last_frame_ms
    _run_frame_cnt = 0; _run_max_abs_err = 0.0; _run_outside_frames = 0
    target_cm = get_current_target_cm()
    try:
        motor_stop(MOTOR_ADDR)
        time.sleep_ms(10)
        motor_clear_position(MOTOR_ADDR)
        send_motor_abs(MOTOR_ADDR, 0, True)
    except:
        pass
    print("[origin] LOCKED (%d,%d) mode=%s target=%+.1fcm" % (cx, cy, get_mode_name(_active_mode), target_cm))


def update_mode_state(ball_cm, ball_vel):
    global _task_state, _task_stable_frames, _task_done_printed, _task_timeout_printed
    global _pid_i_pos, _pid_last_target_offset, _static_stuck_ms, _static_last_sign, target_cm
    global _run_frame_cnt, _run_max_abs_err, _run_outside_frames, _run_last_summary_ms

    now_ms = time.ticks_ms()
    if _active_mode == MODE_TASK3:
        if _task_state == STATE_TASK3_TO_POS and abs(ball_cm - TASK3_POS_CM) <= TASK3_TURN_ERR_CM:
            elapsed_ms = time.ticks_diff(now_ms, _task_start_ms)
            _task_state = STATE_TASK3_TO_NEG
            _task_stable_frames = 0
            _pid_i_pos = 0.0; _pid_last_target_offset = 0.0
            _static_stuck_ms = 0; _static_last_sign = 0
            target_cm = TASK3_NEG_CM
            print("[task3] TURN t=%d elapsed=%dms pos=%.2f -> target=%.1f" % (now_ms, elapsed_ms, ball_cm, TASK3_NEG_CM))
        if _task_state == STATE_TASK3_TO_NEG:
            if abs(ball_cm - TASK3_NEG_CM) <= TASK3_FINAL_ERR_CM and abs(ball_vel) <= TASK3_FINAL_VEL_CM_S:
                _task_stable_frames += 1
            else:
                _task_stable_frames = 0
            if (not _task_done_printed) and _task_stable_frames >= TASK3_STABLE_FRAMES:
                done_ms = time.ticks_diff(now_ms, _task_start_ms)
                _task_done_printed = True
                _task_state = STATE_TASK3_DONE
                print("[task3] DONE elapsed=%dms pos=%.2f v=%.2f stable_frames=%d" % (done_ms, ball_cm, ball_vel, _task_stable_frames))
        if (not _task_done_printed) and (not _task_timeout_printed) and _task_start_ms != 0:
            elapsed_ms = time.ticks_diff(now_ms, _task_start_ms)
            if elapsed_ms > TASK3_TIMEOUT_MS:
                _task_timeout_printed = True
                print("[task3] TIMEOUT elapsed=%dms state=%d pos=%.2f target=%.1f v=%.2f" % (elapsed_ms, _task_state, ball_cm, target_cm, ball_vel))
    else:
        err_abs = abs(ball_cm - target_cm)
        _run_frame_cnt += 1
        if err_abs > _run_max_abs_err:
            _run_max_abs_err = err_abs
        if err_abs > 1.0:
            _run_outside_frames += 1
        if _active_mode == MODE_TASK6:
            if err_abs <= TASK6_FINAL_ERR_CM and abs(ball_vel) <= TASK6_FINAL_VEL_CM_S:
                _task_stable_frames += 1
            else:
                _task_stable_frames = 0
            if (not _task_done_printed) and _task_stable_frames >= TASK6_STABLE_FRAMES:
                _task_done_printed = True
                print("[task6] STABLE target=%+.1f pos=%.2f v=%.2f" % (target_cm, ball_cm, ball_vel))
        if time.ticks_diff(now_ms, _run_last_summary_ms) > 1000:
            _run_last_summary_ms = now_ms
            print("[run] mode=%s t=%dms pos=%.2f tgt=%.2f err=%.2f v=%.2f maxerr=%.2f out=%d/%d" %
                  (get_mode_name(_active_mode), time.ticks_diff(now_ms, _run_start_ms), ball_cm, target_cm,
                   target_cm - ball_cm, ball_vel, _run_max_abs_err, _run_outside_frames, _run_frame_cnt))


def draw_running_osd(ball, ball_cm, ball_vel, eff_err):
    # 运行界面也直接画到 RGB565 buffer 送屏 (不再依赖 PipeLine OSD, 颜色为 3元组)
    osd_clear()
    try:
        draw_exit_button()
        if _origin_locked and _origin:
            ox, oy = _origin
            _lcd_buf.draw_line(0, oy, _display_w - 1, oy, color=(255,50,50), thickness=1)
            _lcd_buf.draw_line(ox, 0, ox, _display_h - 1, color=(255,50,50), thickness=1)
            _lcd_buf.draw_circle(ox, oy, ORIGIN_RADIUS, color=(255,0,0), thickness=3)
            _lcd_buf.draw_cross(ox, oy, color=(255,0,0), size=6, thickness=2)
            # X 轴 cm 刻度
            ppc = PIXELS_PER_CM
            cm = 0
            while True:
                x_tick = int(ox + cm * ppc)
                if x_tick >= _display_w:
                    break
                if cm > 0:
                    if cm % 5 == 0:
                        _lcd_buf.draw_line(x_tick, oy - TICK_LARGE_H, x_tick, oy + TICK_LARGE_H,
                                           color=(255,100,100), thickness=1)
                        _lcd_buf.draw_string_advanced(x_tick - 6, oy + 10, 14,
                                                      "%d" % cm, color=(255,150,150))
                    else:
                        _lcd_buf.draw_line(x_tick, oy - TICK_SMALL_H, x_tick, oy + TICK_SMALL_H,
                                           color=(255,80,80), thickness=1)
                cm += 1
            cm = 1
            while True:
                x_tick = int(ox - cm * ppc)
                if x_tick < 0:
                    break
                if cm % 5 == 0:
                    _lcd_buf.draw_line(x_tick, oy - TICK_LARGE_H, x_tick, oy + TICK_LARGE_H,
                                       color=(255,100,100), thickness=1)
                    _lcd_buf.draw_string_advanced(x_tick - 10, oy + 10, 14,
                                                  "-%d" % cm, color=(255,150,150))
                else:
                    _lcd_buf.draw_line(x_tick, oy - TICK_SMALL_H, x_tick, oy + TICK_SMALL_H,
                                       color=(255,80,80), thickness=1)
                cm += 1
            target_px = int(ox + target_cm * PIXELS_PER_CM)
            if target_px >= 0 and target_px <= _display_w:
                _lcd_buf.draw_line(target_px, oy - 18, target_px, oy + 18, color=(0,255,0), thickness=2)
                _lcd_buf.draw_string_advanced(target_px - 14, oy - 24, 14, "T:%.0f" % target_cm, color=(0,255,0))
            _lcd_buf.draw_string_advanced(5, 5, 16, "%s T:%+.1f err:%+.2f" % (get_mode_name(_active_mode), target_cm, eff_err), color=(255,255,0))
            _lcd_buf.draw_string_advanced(5, 24, 14, "v:%+.1f tar:%+d" % (ball_vel, _motor_target_pulses), color=(255,180,0))
        elif _calib_last_pos is not None:
            elapsed = time.ticks_diff(time.ticks_ms(), _calib_start_ticks) / 1000.0
            remain = max(0, CALIB_SECONDS - elapsed)
            _lcd_buf.draw_string_advanced(5, 5, 20, "%s calib:%.1fs" % (get_mode_name(_active_mode), remain), color=(255,255,0))
        else:
            _lcd_buf.draw_string_advanced(5, 5, 20, "%s calib:wait ball" % get_mode_name(_active_mode), color=(150,150,150))
        if ball:
            cx, cy, s, x, y, w, h = ball
            _lcd_buf.draw_rectangle(x, y, w, h, color=(255,0,255), thickness=2)
            _lcd_buf.draw_cross(cx, cy, color=(0,255,255), size=8, thickness=2)
            if _origin_locked and _origin:
                sign = "+" if ball_cm >= 0 else ""
                _lcd_buf.draw_string_advanced(cx + 8, cy - 20, 14, "%s%.1fcm" % (sign, ball_cm), color=(255,255,0))
        _lcd_buf.draw_string_advanced(5, _display_h - 18, 14, "fps:%d" % int(_fps.fps()), color=(255,255,255))
        # ★ 直接送屏 (k230_main_v3.py 同款)
        lcd_keep_on()
        Display.show_image(_lcd_buf)
    except:
        pass



if __name__ == "__main__":
    try:
        init_camera()
        init_touch()
        # Show menu before motor init; if visible here but not after motor init,
        # the problem is a later init/backlight disturbance rather than menu drawing.
        draw_menu_screen()
        print("[ui] first menu shown before motor init")

        init_uart()
        lcd_keep_on()
        motor_enable(MOTOR_ADDR, 1)
        time.sleep_ms(30)
        lcd_keep_on()
        try:
            send_motor_abs(MOTOR_ADDR, 0, True)
            time.sleep_ms(250)
            lcd_keep_on()
            print("[motor] startup return to driver zero")
        except:
            pass
        print("[motor] enabled addr=%d rpm=%d acc=%d max_deg=%.0f" % (MOTOR_ADDR, MOTOR_RPM, MOTOR_ACC, MAX_DEG))
        draw_menu_screen()
        print("[ui] touch menu ready: Task3 / Task4-5 / Task6")

        while True:
            t = read_touch()

            if _ui_state == UI_MENU:
                handle_menu_touch(t)
                draw_menu_screen()
                time.sleep_ms(18)
                # Do not gc.collect() in pure menu loop; keep LCD/backlight objects stable.
                continue

            if _ui_state == UI_TASK6_SELECT:
                handle_task6_select_touch(t)
                draw_task6_select_screen()
                time.sleep_ms(18)
                # Do not gc.collect() in pure select loop; keep LCD/backlight objects stable.
                continue

            if is_exit_touch(t):
                exit_to_menu()
                time.sleep_ms(120)
                continue

            ball = detect_ball()

            # ====== origin calibration: hold ball still for CALIB_SECONDS ======
            if not _origin_locked:
                now = time.ticks_ms()
                if ball:
                    cx, cy = ball[0], ball[1]
                    if _calib_last_pos is None:
                        _calib_start_ticks = now
                        _calib_last_pos = (cx, cy)
                        print("[origin] ball (%d,%d), start %ds" % (cx, cy, CALIB_SECONDS))
                    else:
                        dx = abs(cx - _calib_last_pos[0])
                        dy = abs(cy - _calib_last_pos[1])
                        if dx <= STABLE_THRESH and dy <= STABLE_THRESH:
                            elapsed = time.ticks_diff(now, _calib_start_ticks) / 1000.0
                            if elapsed >= CALIB_SECONDS:
                                on_origin_locked(cx, cy)
                        else:
                            _calib_start_ticks = now
                            _calib_last_pos = (cx, cy)
                else:
                    if _calib_last_pos is not None:
                        print("[origin] ball lost, reset")
                    _calib_last_pos = None

            target_offset_cmd = 0
            ball_vel = 0.0
            eff_err = 0.0
            ball_cm = 0.0
            if _motor_active and ball and _origin:
                cx, cy = ball[0], ball[1]
                ox, oy = _origin
                ball_cm = (cx - ox) / PIXELS_PER_CM
                target_cm = get_current_target_cm()
                update_mode_state(ball_cm, _ball_last_vel)
                # Task3 may switch +5 -> -5 inside update_mode_state().
                target_cm = get_current_target_cm()
                now_ms = time.ticks_ms()
                dt_s = time.ticks_diff(now_ms, _last_frame_ms) / 1000.0
                _last_frame_ms = now_ms
                if dt_s <= 0 or dt_s > 0.5:
                    dt_s = 0.033
                target_offset_cmd, ball_vel, eff_err = pid_control(ball_cm, dt_s, target_cm)
                motor_sent = send_motor_abs(MOTOR_ADDR, target_offset_cmd)
                if DEBUG_CSV and (_dbg_cnt % DEBUG_EVERY_N == 0):
                    try:
                        print("[meas] t=%d mode=%s cx=%d ox=%d ball_cm=%.3f target=%.3f sent=%d lost=%d" %
                              (time.ticks_ms(), get_mode_name(_active_mode), cx, ox, ball_cm, target_cm,
                               1 if motor_sent else 0, _ball_lost))
                    except:
                        pass
                _ball_last_cm = ball_cm
                _ball_last_vel = ball_vel
                _ball_lost = 0
            elif _motor_active and not ball:
                _ball_lost += 1
                if _ball_lost > LOST_RETURN_FRAMES:
                    _pid_i_pos = 0.0
                    _pid_last_target_offset = 0.0
                    _static_stuck_ms = 0
                    _static_last_sign = 0
                    _ball_last_vel = 0.0
                    try:
                        print("[lost] t=%d frames=%d -> return motor zero" % (time.ticks_ms(), _ball_lost))
                    except:
                        pass
                    send_motor_abs(MOTOR_ADDR, 0)

            draw_running_osd(ball, ball_cm, ball_vel, eff_err)
            gc.collect()

    except KeyboardInterrupt:
        print("stopped")
    finally:
        try:
            try:
                send_motor_abs(MOTOR_ADDR, 0, True)
                time.sleep_ms(80)
            except:
                pass
            motor_enable(MOTOR_ADDR, 0)
            print("[motor] disabled")
        except:
            pass
        try:
            if _yolo: _yolo.deinit()
        except:
            pass
        try:
            if _sensor: _sensor.stop()
        except:
            pass
        try:
            Display.deinit()
        except:
            pass
        try:
            MediaManager.deinit()
        except:
            pass
        gc.collect()
        print("[deinit] done")
