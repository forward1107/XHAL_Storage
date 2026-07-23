# 人脸检测示例

'''
K230视觉模块(WonderMK)屏幕：jd9852
分辨率：320x240

说明：1.本示例检测摄像头图像中的人脸并用绿色识别框标记，显示在 LCD 屏或CanMV-IDE上
    2.K230 可选择配备 1 路 MIPI-DSI（1x4 lane）驱动 MIPI 屏幕，将图像显示其上
    3.K230 还支持虚拟显示器(VIRT 输出设备)，即使没有 HDMI 显示器或 LCD 屏幕, 也可在 CanMV-IDE 中进行图像预览
    4.display库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/mpp/K230_CanMV_Display%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#display-api
    5.PipeLine库(管道-获取摄像头2路原始图像，一路送给Display模块，一路推送至AI推理)API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/aidemo/PipeLine%20%E6%A8%A1%E5%9D%97%20API%20%E6%89%8B%E5%86%8C.html#pipeline-api
    6.Ai2d库API(对推送至AI镜像推理的原始图像作预处理)参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/aidemo/Ai2d%20%E6%A8%A1%E5%9D%97%20API%20%E6%89%8B%E5%86%8C.html#ai2d-api
    7.Utils库(AI Demo 时使用的一些共用处理方法，本例程主要使用计时模块 ScopedTiming)API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/aidemo/Utils%20%E6%A8%A1%E5%9D%97%20API%20%E6%89%8B%E5%86%8C.html#utils-api
    8.AIBase库（封装单模型的推理过程，开发 AI 应用时只需关注预处理配置和后处理过程）API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/aidemo/AIBase%20%E6%A8%A1%E5%9D%97%20API%20%E6%89%8B%E5%86%8C.html#aibase-api
    9.以上部分库内容在官方源码存在部分重构和二次开发，具体库源码请见“/sdcard/lib”
'''

from machine import Pin
from libs.PipeLine import PipeLine
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
from libs.Utils import *
import os,sys,ujson,gc
import ujson
from media.media import *
import nncase_runtime as nn
import ulab.numpy as np
import image
import aidemo

# face detect
class FaceDetectionApp(AIBase):
    def __init__(self, kmodel_path, model_input_size, confidence_threshold=0.5, nms_threshold=0.2,top_k=50, rgb888p_size=[224,224], display_size=[1920,1080], debug_mode=0):
        super().__init__(kmodel_path, model_input_size, rgb888p_size, debug_mode)
        self.kmodel_path = kmodel_path  # kmodel path
        self.model_input_size = model_input_size  # model input size
        self.confidence_threshold = confidence_threshold  # confidence threshold
        self.nms_threshold = nms_threshold  # nms threshold
        self.top_k=top_k # topk boxes
        self.rgb888p_size = [ALIGN_UP(rgb888p_size[0], 16), rgb888p_size[1]]
        self.display_size = [ALIGN_UP(display_size[0], 16), display_size[1]]
        self.scale=1.0 # process ratio
        self.debug_mode = debug_mode  # debug mode
        self.ai2d = Ai2d(debug_mode)  # init ai2d for preprocess
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT, np.uint8, np.uint8)

    # preprocess with pad and resize (letterbox)
    def config_preprocess(self, input_image_size=None):
        with ScopedTiming("set preprocess config", self.debug_mode > 0):
            ai2d_input_size = input_image_size if input_image_size else self.rgb888p_size
            top, bottom, left, right, self.scale = letterbox_pad_param(self.rgb888p_size,self.model_input_size)
            self.ai2d.pad([0, 0, 0, 0, top, bottom, left, right], 0, [114, 114, 114])
            self.ai2d.resize(nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
            self.ai2d.build([1,3,ai2d_input_size[1],ai2d_input_size[0]],[1,3,self.model_input_size[1],self.model_input_size[0]])

    # postprocess
    def postprocess(self, results):
        with ScopedTiming("postprocess", self.debug_mode > 0):
            strides=[8,16,32]
            dets_out=aidemo.yunet_postprocess(results,[self.rgb888p_size[1],self.rgb888p_size[0]],[self.model_input_size[1],self.model_input_size[0]],[self.display_size[1],self.display_size[0]],strides,self.confidence_threshold,self.nms_threshold,self.top_k)
            return dets_out

    # 绘制结果
    def draw_result(self,pl,dets):
        with ScopedTiming("display_draw",self.debug_mode >0):
            if dets:
                pl.osd_img.clear()
                for i in range(len(dets[0])):
                    x, y, w, h = map(lambda x: int(round(x, 0)), dets[0][i])
                    pl.osd_img.draw_rectangle(x,y, w, h, color=(0,255,0),thickness=4)
            else:
                pl.osd_img.clear()

if __name__ == "__main__":
    # 添加显示模式，默认hdmi，可选hdmi/lcd/lt9611/st7701/hx8399/nt35516,其中hdmi默认置为lt9611，分辨率1920*1080；lcd默认置为st7701，分辨率800*480
    display_mode="jd9852"

    #如果图像输出设备为LCD屏，在显示前打开屏幕背光灯
    lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    rgb888p_size = [640, 640]
    kmodel_path = "/sdcard/examples/kmodel/yunet_640.kmodel"
    confidence_threshold = 0.6
    nms_threshold = 0.3
    top_k=50
    # init PipeLine
    pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
    pl.create()
    display_size=pl.get_display_size()
    # init FaceDetectionApp
    face_det = FaceDetectionApp(kmodel_path, model_input_size=[640, 640], confidence_threshold=confidence_threshold, nms_threshold=nms_threshold, top_k=top_k,rgb888p_size=rgb888p_size, display_size=display_size, debug_mode=0)
    face_det.config_preprocess()
    while True:
        with ScopedTiming("total",1):
            img = pl.get_frame()            # get a frame
            res = face_det.run(img)         # inference
            face_det.draw_result(pl,res)    # draw result
            pl.show_image()                 # show result on display
            gc.collect()
    face_det.deinit()
    pl.destroy()

