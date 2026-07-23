from media.display import *
from media.media import *
from media.sensor import *
import time, os, sys, gc
from machine import TOUCH
from machine import Pin
from machine import FPIOA
from media.sensor import *

# 显示的宽高（屏幕物理分辨率）
DISPLAY_WIDTH = 320
DISPLAY_HEIGHT = 240

# 采集图片的分辨率（传感器gc2093_csi2最大支持1280x960）
VIDEO_WIDTH = 1280
VIDEO_HEIGHT = 960

# 按键配置（根据硬件自动适配）
brd = os.uname()[-1]
if brd == "k230_canmv_01studio":
    PRESS_KEY_NUM = 21
    PRESS_KEY_VAL = 0
elif brd == "k230_canmv_lckfb":
    PRESS_KEY_NUM = 53
    PRESS_KEY_VAL = 1
else:
    PRESS_KEY_NUM = 21
    PRESS_KEY_VAL = 0
del brd

# 保存配置
save_num = 0
IMG_SAVE_PATH = "/sdcard/examples/data/"
IMG_SAVE_NAME_BEGIN = "1_"

# 采集框参数
grab_x = 0
grab_y = 0
grab_w = 0
grab_h = 0

def cal_grab_rect():
    """计算显示层的采集框位置"""
    global grab_x, grab_y, grab_w, grab_h
    frame_w = DISPLAY_WIDTH
    frame_h = DISPLAY_HEIGHT

    if frame_w > frame_h:
        grab_h = int(frame_h * 6 / 7)
        grab_y = int((frame_h - grab_h) / 2)
        grab_w = grab_h
        grab_x = int((frame_w - grab_w) / 2)
    else:
        grab_w = int(frame_w * 6 / 7)
        grab_x = int((frame_w - grab_w) / 2)
        grab_h = grab_w
        grab_y = int((frame_h - grab_h) / 2)
    print(f"采集框位置: x={grab_x}, y={grab_y}, w={grab_w}, h={grab_h}")

def media_init():
    """初始化传感器和显示屏（核心）"""
    global sensor
    # 初始化传感器
    sensor = Sensor(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.reset()

    # 初始化显示屏（适配JD9852）

    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # 采集通道（CAM_CHN_ID_0）：高分辨率保存
    sensor.set_framesize(w=VIDEO_WIDTH, h=VIDEO_HEIGHT, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB888, chn=CAM_CHN_ID_0)

    # 显示通道（CAM_CHN_ID_2）：适配屏幕分辨率
    sensor.set_framesize(w=DISPLAY_WIDTH, h=DISPLAY_HEIGHT, chn=CAM_CHN_ID_2)
    sensor.set_pixformat(Sensor.RGB888, chn=CAM_CHN_ID_2)
    Display.init(type=Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
    sensor.run()
    cal_grab_rect()

def media_deinit():
    """安全释放硬件资源"""
    global sensor
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    try:
        sensor.stop()
    except:
        pass
    time.sleep_ms(50)
    Display.deinit()

def save_file(img_0):
    """保存高分辨率图片到SD卡"""
    global save_num
    try:
        img_jpeg = img_0.to_jpeg()
        img_name = f"{IMG_SAVE_NAME_BEGIN}{save_num}.jpg"
        img_path = f"{IMG_SAVE_PATH}{img_name}"
        img_jpeg.save(img_path, quality=99)
        print(f"保存成功: {img_path} (分辨率: {VIDEO_WIDTH}x{VIDEO_HEIGHT})")
        save_num += 1
        gc.collect()
        return img_name
    except Exception as e:
        print(f"保存失败: {e}")
        return None

def gpio_init():
    """初始化按键GPIO"""
    global KEY
    try:
        fpioa = FPIOA()
        fpioa.set_function(PRESS_KEY_NUM, FPIOA.GPIO0 + PRESS_KEY_NUM)
        if PRESS_KEY_VAL == 0:
            KEY = Pin(PRESS_KEY_NUM, Pin.IN, Pin.PULL_UP)
        else:
            KEY = Pin(PRESS_KEY_NUM, Pin.IN, Pin.PULL_DOWN)
        del fpioa
        print("GPIO初始化成功")
    except Exception as e:
        print(f"GPIO初始化失败: {e}")

def show_start_tips():
    """显示启动提示（适配CanMV：用传感器帧绘制，避免手动创建Image报错）"""
    try:
        # 核心修复：不再手动创建Image，直接获取传感器的显示帧来绘制提示
        img_display = sensor.snapshot(chn=CAM_CHN_ID_2)

        # 绘制半透明白色背景（覆盖整个屏幕）
        img_display.draw_rectangle(0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, color=(255,255,255), fill=True)

        # 绘制启动提示文字
        img_display.draw_string_advanced(10, 80, 28, f"采集分辨率: {VIDEO_WIDTH}x{VIDEO_HEIGHT}", color=(0,0,255))
        img_display.draw_string_advanced(20, 130, 24, "按按键保存图片", color=(0,0,0))
        img_display.draw_string_advanced(20, 180, 20, "保存路径: /sdcard/examples/data/", color=(60,60,60))

        # 显示提示2秒
        Display.show_image(img_display)
        time.sleep(2)
        print("启动提示显示完成")
    except Exception as e:
        # 即使提示显示失败，也不影响核心功能，仅打印提示
        print(f"启动提示显示跳过（不影响采集）: {e}")

def mkdir_p(path):
    """递归创建目录"""
    try:
        parts = path.strip('/').split('/')
        current_path = ""
        for part in parts:
            current_path += f"/{part}"
            try:
                os.mkdir(current_path)
            except OSError as e:
                if e.args[0] == 17:
                    continue
                else:
                    raise
        print(f"目录就绪: {path}")
    except Exception as e:
        print(f"目录创建失败: {e}")

def index_init():
    """初始化保存编号"""
    global save_num
    try:
        os.stat(IMG_SAVE_PATH)
    except:
        mkdir_p(IMG_SAVE_PATH)

    try:
        for file in os.listdir(IMG_SAVE_PATH):
            if file and file.startswith(IMG_SAVE_NAME_BEGIN) and file.endswith('.jpg'):
                try:
                    num_str = file.replace(IMG_SAVE_NAME_BEGIN, '').replace('.jpg', '')
                    num = int(num_str)
                    if save_num <= num:
                        save_num = num + 1
                except:
                    continue
        print(f"起始编号初始化成功: {save_num}")
    except Exception as e:
        print(f"编号初始化失败: {e}")

def key_handle(img_save, img_display):
    """按键处理+采集框绘制"""
    global KEY
    wait_key = False

    if KEY.value() == PRESS_KEY_VAL:
        time.sleep_ms(10)
        if KEY.value() == PRESS_KEY_VAL:
            print("检测到按键按下")
            wait_key = True
            img_name = save_file(img_save)
            if img_name:
                img_display.draw_string_advanced(0, 0, 48, f"Save: {img_name}", color=(0,255,0))
            else:
                img_display.draw_string_advanced(0, 0, 48, "Save Failed!", color=(255,0,0))

    # 绘制红色采集框
    img_display.draw_rectangle(grab_x, grab_y, grab_w, grab_h, color=(255,0,0), thickness=2, fill=False)
    Display.show_image(img_display)

    if wait_key:
        time.sleep(0.5)
        while KEY.value() == PRESS_KEY_VAL:
            pass

# 主程序
if __name__ == "__main__":
    try:
        print("开始初始化硬件...")
        media_init()
        gpio_init()
        index_init()
        show_start_tips()

        print("开始采集画面...")
        while True:
            lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
            lcd_backlight.value(1)
            img_save = sensor.snapshot(chn=CAM_CHN_ID_0)
            img_display = sensor.snapshot(chn=CAM_CHN_ID_2)
            key_handle(img_save, img_display)
            time.sleep_ms(10)
            gc.collect()

    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except BaseException as e:
        print(f"\n程序运行出错: {e}")
        print(f"   异常类型: {type(e).__name__}")
    finally:
        print("释放硬件资源...")
        media_deinit()
        gc.collect()
        print("程序正常结束")
