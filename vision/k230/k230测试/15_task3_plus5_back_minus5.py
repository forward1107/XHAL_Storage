# 钢球检测 + 坐标系 + 步进电机闭环
# 摄像头垂直向下, 距白色管道 25cm
# 基于 13 脚本 + k230_main_1 的电机控制
# 原点锁定后 → 参考滚球/板球控制的绝对目标位置式闭环

from libs.PipeLine import PipeLine
from libs.YOLO import YOLO11
from libs.Utils import *
import os, sys, gc, time
from machine import Pin, UART, FPIOA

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
PIXELS_PER_CM   = 10.5       # 调这个!
TICK_SMALL_H    = 4
TICK_LARGE_H    = 8
# ==========================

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
KP_NEAR = 86.0
KP_MID = 126.0
KP_FAR = 158.0
KP_MID_ERR_CM = 0.75
KP_FAR_ERR_CM = 3.8
# 小积分用于消除最后 1~3cm 的静差，不能太大，否则容易越积越斜。
KI_POS = 18.0
# 速度反馈/提前量：球往正方向跑时输出负方向，先反倾抵消速度。
KD_VEL = 52.0
# 球已经向原点运动时，P 项不要继续猛推，主要交给 D 项提前刹车，减少过冲。
P_TOWARD_SCALE = 0.58
# 静止在 1~3cm 拉不回来时，说明目标倾角太小/静摩擦吃掉了，给一个低速静态补偿。
STATIC_BOOST_MIN_PULSES = 190
STATIC_BOOST_MAX_PULSES = 1200
STATIC_BOOST_RAMP_PER_S = 850
STATIC_BOOST_ERR_CM = 0.30
STATIC_BOOST_VEL_CM_S = 1.0
STATIC_BOOST_DELAY_MS = 220     # ???????????????????????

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
TARGET_SLEW_PULSES_PER_S = 9000 # ???????????????????

# 球位置/速度死区
DEADZONE_CM = 0.10
STOP_VEL_CM_S = 0.55

# 丢球若干帧后回到水平基准
LOST_RETURN_FRAMES = 6

# 调试打印
DEBUG_PID = True
DEBUG_EVERY_N = 1        # 每N帧打印一次 (1=逐帧，方便回传调参日志)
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
TASK3_TURN_ERR_CM = 0.65       # turn back after entering +5cm +/-0.65cm
TASK3_FINAL_ERR_CM = 0.55      # final band, stricter than +/-1cm requirement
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
_pl = None
_yolo = None
_fps = None
_display_w = 320
_display_h = 240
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

# ========== PID 控制 (task3-v1: 绝对目标位置式 P + 速度D) ==========
def pid_control(ball_cx_cm, dt_s, target_cm):
    global _pid_i_pos, _pid_last_err, _pid_last_target_offset, _ball_last_cm, _ball_last_vel, _last_predicted
    global _dbg_cnt, _csv_header_cnt, _static_stuck_ms, _static_last_sign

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

    p_out = kp_now * error_for_p
    if moving_toward:
        p_out *= P_TOWARD_SCALE
    i_out = KI_POS * _pid_i_pos
    d_out = -KD_VEL * ball_vel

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
            static_mag = STATIC_BOOST_MIN_PULSES + int(STATIC_BOOST_RAMP_PER_S * (ramp_ms / 1000.0))
            if static_mag > STATIC_BOOST_MAX_PULSES:
                static_mag = STATIC_BOOST_MAX_PULSES
            static_out = sign * static_mag
    else:
        _static_stuck_ms = 0
        _static_last_sign = 0

    target_offset = (p_out + i_out + d_out + static_out) * CONTROL_DIR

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
            if static_out != 0.0:
                flags += "STATIC "
            if clipped:
                flags += "CLIP "
            if slewed:
                flags += "SLEW "
            now_dbg = time.ticks_ms()
            print("[task3pid]#%d t=%d pos=%.2f tgt=%.2f err=%.2f v=%.1f raw_v=%.1f | "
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
    global _pl, _yolo, _fps, _display_w, _display_h

    try:
        lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd.value(1)
    except:
        pass

    _pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
    _pl.create()
    ds = _pl.get_display_size()
    _display_w = ds[0]
    _display_h = ds[1]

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

    _fps = time.clock()
    print("[init] camera + yolo ready, %dx%d" % (_display_w, _display_h))

def detect_ball():
    global _fps
    _fps.tick()
    os.exitpoint()
    img = _pl.get_frame()
    res = _yolo.run(img)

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
if __name__ == "__main__":
    try:
        init_camera()
        init_uart()
        motor_enable(MOTOR_ADDR, 1)
        time.sleep_ms(30)
        # After reflash/soft reset, driver may still be at the last tilted target.
        # Return to driver zero before visual origin calibration to avoid zero drift.
        try:
            send_motor_abs(MOTOR_ADDR, 0, True)
            time.sleep_ms(300)
            print("[motor] startup return to driver zero before origin calib")
        except:
            pass
        print("[motor] enabled addr=%d rpm=%d acc=%d max_deg=%.0f" %
              (MOTOR_ADDR, MOTOR_RPM, MOTOR_ACC, MAX_DEG))
        print("[task3] mode O -> +%.1fcm -> %.1fcm, timeout=%dms, final_err<=%.1fcm" %
              (TASK3_POS_CM, TASK3_NEG_CM, TASK3_TIMEOUT_MS, TASK3_FINAL_ERR_CM))
        print("[tune] KP=%.1f/%.1f/%.1f KI=%.1f KD=%.1f P_TOWARD=%.2f STATIC=%d~%d ramp=%d/s MAXT=%d" %
              (KP_NEAR, KP_MID, KP_FAR, KI_POS, KD_VEL, P_TOWARD_SCALE,
               STATIC_BOOST_MIN_PULSES, STATIC_BOOST_MAX_PULSES, STATIC_BOOST_RAMP_PER_S,
               MAX_TARGET_OFFSET_PULSES))

        frame_count = 0

        while True:
            ball = detect_ball()

            # ====== 原点标定 (原点锁定前不动电机) ======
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
                                _origin = (cx, cy)
                                _origin_locked = True
                                _motor_active = True
                                _ball_last_cm = 0.0
                                _ball_last_vel = 0.0
                                _pid_i_pos = 0.0
                                _pid_last_err = 0.0
                                _pid_last_target_offset = 0.0
                                _static_stuck_ms = 0
                                _static_last_sign = 0
                                _last_predicted = None
                                _last_frame_ms = time.ticks_ms()
                                _task_state = STATE_TASK3_TO_POS
                                _task_start_ms = _last_frame_ms
                                _task_stable_frames = 0
                                _task_done_printed = False
                                _task_timeout_printed = False
                                target_cm = TASK3_POS_CM
                                try:
                                    motor_stop(MOTOR_ADDR)
                                    time.sleep_ms(10)
                                    motor_clear_position(MOTOR_ADDR)
                                    send_motor_abs(MOTOR_ADDR, 0, True)
                                except:
                                    pass
                                print("[origin] LOCKED (%d,%d) -> abs target motor active!" % (cx, cy))
                                print("[task3] START t=%d target=+%.1fcm" % (_task_start_ms, TASK3_POS_CM))
                        else:
                            _calib_start_ticks = now
                            _calib_last_pos = (cx, cy)
                else:
                    if _calib_last_pos is not None:
                        print("[origin] ball lost, reset")
                    _calib_last_pos = None

            # ====== 电机闭环 (原点锁定后) ======
            if _task_state == STATE_TASK3_TO_POS:
                target_cm = TASK3_POS_CM
            else:
                target_cm = TASK3_NEG_CM
            target_offset_cmd = 0; pulses_cmd = 0; ball_vel = 0; eff_err = 0
            if _motor_active and ball and _origin:
                cx, cy = ball[0], ball[1]
                ox, oy = _origin
                ball_cm = (cx - ox) / PIXELS_PER_CM

                now_task_ms = time.ticks_ms()
                if _task_state == STATE_TASK3_TO_POS and abs(ball_cm - TASK3_POS_CM) <= TASK3_TURN_ERR_CM:
                    elapsed_ms = time.ticks_diff(now_task_ms, _task_start_ms)
                    _task_state = STATE_TASK3_TO_NEG
                    _task_stable_frames = 0
                    _pid_i_pos = 0.0
                    _pid_last_target_offset = 0.0
                    _static_stuck_ms = 0
                    _static_last_sign = 0
                    target_cm = TASK3_NEG_CM
                    print("[task3] TURN t=%d elapsed=%dms pos=%.2f -> target=%.1f" %
                          (now_task_ms, elapsed_ms, ball_cm, TASK3_NEG_CM))

                # [fix] 精确 dt: 用 ticks_ms 差值, 不依赖 fps()
                now_ms = time.ticks_ms()
                dt_s = time.ticks_diff(now_ms, _last_frame_ms) / 1000.0
                _last_frame_ms = now_ms
                if dt_s <= 0 or dt_s > 0.5:
                    dt_s = 0.033  # 异常时用默认值

                target_offset_cmd, ball_vel, eff_err = pid_control(
                    ball_cm, dt_s, target_cm)
                pulses_cmd = abs(target_offset_cmd)
                motor_sent = send_motor_abs(MOTOR_ADDR, target_offset_cmd)
                if DEBUG_CSV and (_dbg_cnt % DEBUG_EVERY_N == 0):
                    try:
                        print("[meas] t=%d cx=%d ox=%d ball_cm=%.3f target=%.3f sent=%d lost=%d" %
                              (time.ticks_ms(), cx, ox, ball_cm, target_cm,
                               1 if motor_sent else 0, _ball_lost))
                    except:
                        pass

                if _task_state == STATE_TASK3_TO_NEG:
                    if abs(ball_cm - TASK3_NEG_CM) <= TASK3_FINAL_ERR_CM and abs(ball_vel) <= TASK3_FINAL_VEL_CM_S:
                        _task_stable_frames += 1
                    else:
                        _task_stable_frames = 0
                    if (not _task_done_printed) and _task_stable_frames >= TASK3_STABLE_FRAMES:
                        done_ms = time.ticks_diff(time.ticks_ms(), _task_start_ms)
                        _task_state = STATE_TASK3_DONE
                        _task_done_printed = True
                        print("[task3] DONE elapsed=%dms pos=%.2f v=%.2f stable_frames=%d" %
                              (done_ms, ball_cm, ball_vel, _task_stable_frames))

                if (not _task_done_printed) and (not _task_timeout_printed) and _task_start_ms != 0:
                    elapsed_ms = time.ticks_diff(time.ticks_ms(), _task_start_ms)
                    if elapsed_ms > TASK3_TIMEOUT_MS:
                        _task_timeout_printed = True
                        print("[task3] TIMEOUT elapsed=%dms state=%d pos=%.2f target=%.1f v=%.2f" %
                              (elapsed_ms, _task_state, ball_cm, target_cm, ball_vel))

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
                    if DEBUG_PID:
                        try:
                            print("[lost] t=%d frames=%d -> return motor zero" % (time.ticks_ms(), _ball_lost))
                        except:
                            pass
                    send_motor_abs(MOTOR_ADDR, 0)

            try:
                _pl.osd_img.clear()
            except:
                pass

            # 坐标系+刻度
            if _origin_locked and _origin:
                ox, oy = _origin
                try:
                    _pl.osd_img.draw_line(0, oy, _display_w - 1, oy,
                                          color=(255, 50, 50, 0), thickness=1)
                    _pl.osd_img.draw_line(ox, 0, ox, _display_h - 1,
                                          color=(255, 50, 50, 0), thickness=1)
                    _pl.osd_img.draw_circle(ox, oy, ORIGIN_RADIUS,
                                            color=(255, 0, 0, 0), thickness=3)
                    _pl.osd_img.draw_cross(ox, oy, color=(255, 0, 0, 0),
                                           size=6, thickness=2)
                    # X轴刻度
                    ppc = PIXELS_PER_CM
                    cm = 0
                    while True:
                        x_tick = int(ox + cm * ppc)
                        if x_tick >= _display_w: break
                        if cm > 0:
                            if cm % 5 == 0:
                                _pl.osd_img.draw_line(x_tick, oy - TICK_LARGE_H,
                                                      x_tick, oy + TICK_LARGE_H,
                                                      color=(255, 100, 100, 0), thickness=1)
                                _pl.osd_img.draw_string_advanced(x_tick - 6, oy + 10, 14,
                                    "%d" % cm, color=(255, 150, 150, 0))
                            else:
                                _pl.osd_img.draw_line(x_tick, oy - TICK_SMALL_H,
                                                      x_tick, oy + TICK_SMALL_H,
                                                      color=(255, 80, 80, 0), thickness=1)
                        cm += 1
                    cm = 1
                    while True:
                        x_tick = int(ox - cm * ppc)
                        if x_tick < 0: break
                        if cm % 5 == 0:
                            _pl.osd_img.draw_line(x_tick, oy - TICK_LARGE_H,
                                                  x_tick, oy + TICK_LARGE_H,
                                                  color=(255, 100, 100, 0), thickness=1)
                            _pl.osd_img.draw_string_advanced(x_tick - 10, oy + 10, 14,
                                "-%d" % cm, color=(255, 150, 150, 0))
                        else:
                            _pl.osd_img.draw_line(x_tick, oy - TICK_SMALL_H,
                                                  x_tick, oy + TICK_SMALL_H,
                                                  color=(255, 80, 80, 0), thickness=1)
                        cm += 1
                except:
                    pass

                # 目标位置标记 (绿色竖线)
                try:
                    target_px = int(ox + target_cm * PIXELS_PER_CM)
                    if 0 <= target_px <= _display_w:
                        _pl.osd_img.draw_line(target_px, oy - 15, target_px, oy + 15,
                                              color=(0, 255, 0, 0), thickness=2)
                        _pl.osd_img.draw_string_advanced(target_px - 8, oy - 22, 14,
                            "T:%.1f" % target_cm, color=(0, 255, 0, 0))
                except:
                    pass

            # 画球
            if ball:
                cx, cy, s, x, y, w, h = ball
                try:
                    _pl.osd_img.draw_rectangle(x, y, w, h,
                                               color=(255, 0, 255, 0), thickness=2)
                    _pl.osd_img.draw_cross(cx, cy,
                                           color=(0, 255, 255, 0), size=8, thickness=2)
                    _pl.osd_img.draw_string_advanced(cx + 10, cy - 35, 14,
                        "(%d,%d)" % (cx, cy), color=(0, 255, 255, 0))
                    if _origin_locked and _origin:
                        ox, oy = _origin
                        dx_cm = (cx - ox) / PIXELS_PER_CM
                        dy_cm = (cy - oy) / PIXELS_PER_CM
                        sign_x = "+" if dx_cm >= 0 else ""
                        sign_y = "+" if dy_cm >= 0 else ""
                        _pl.osd_img.draw_string_advanced(cx + 10, cy - 17, 14,
                            "%s%.1f, %s%.1f cm" % (sign_x, dx_cm, sign_y, dy_cm),
                            color=(255, 255, 0, 0))
                except:
                    pass

            # 左上角状态
            try:
                if _origin_locked:
                    ox, oy = _origin
                    line0 = "O:(%d,%d) T:%.1f err:%.2f" % (ox, oy, target_cm, eff_err)
                    line1 = "HOLD v:%.1f tar:%d ppc:%.1f" % (
                        ball_vel, _motor_target_pulses, PIXELS_PER_CM)
                    _pl.osd_img.draw_string_advanced(5, 5, 18, line0, color=(255, 0, 0, 0))
                    _pl.osd_img.draw_string_advanced(5, 25, 15, line1, color=(255, 180, 0, 0))
                elif _calib_last_pos is not None:
                    elapsed = time.ticks_diff(time.ticks_ms(), _calib_start_ticks) / 1000.0
                    remain = max(0, CALIB_SECONDS - elapsed)
                    _pl.osd_img.draw_string_advanced(5, 5, 20,
                        "calib:%.1fs" % remain, color=(255, 255, 0, 0))
                else:
                    _pl.osd_img.draw_string_advanced(5, 5, 20,
                        "calib:wait...", color=(150, 150, 150, 0))
            except:
                pass

            # FPS
            try:
                _pl.osd_img.draw_string_advanced(5, _display_h - 20, 16,
                    "fps:%d" % int(_fps.fps()), color=(255, 255, 255, 0))
            except:
                pass

            _pl.show_image()
            gc.collect()
            frame_count += 1

    except KeyboardInterrupt:
        print("stopped")
    finally:
        # 停电机
        try:
            try:
                send_motor_abs(MOTOR_ADDR, 0, True)
                time.sleep_ms(80)
            except:
                pass
            motor_enable(MOTOR_ADDR, 0)
            print("[motor] hold current task target + disabled")
        except:
            pass
        try:
            if _yolo: _yolo.deinit()
        except:
            pass
        try:
            if _pl: _pl.destroy()
        except:
            pass
        gc.collect()
        print("[deinit] done")

