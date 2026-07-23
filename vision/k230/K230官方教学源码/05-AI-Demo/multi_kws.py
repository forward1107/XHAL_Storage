# 多种关键词检测示例

'''
K230视觉模块(WonderMK)屏幕：jd9852
分辨率：320x240

说明：1.本示例检测麦克风录制环境音频，检测是否包含关键词“xiaonanxiaonan（小楠小楠）”、“go”、“stop”、“wow”，若有则打印至串口并播报对应回复语（注：需外接扬声器才能播放，不接不影响程序运行）
    2.K230 可选择配备 1 路 MIPI-DSI（1x4 lane）驱动 MIPI 屏幕，将图像显示其上
    3.K230 还支持虚拟显示器(VIRT 输出设备)，即使没有 HDMI 显示器或 LCD 屏幕, 也可在 CanMV-IDE 中进行图像预览
    4.音频库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/example/media/audio.html#audio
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

from libs.PipeLine import ScopedTiming
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
from media.pyaudio import *                     # 音频模块
from media.media import *                       # 软件抽象模块，主要封装媒体数据链路以及媒体缓冲区
import media.wave as wave                       # wav音频处理模块
import nncase_runtime as nn                     # nncase运行模块，封装了kpu（kmodel推理）和ai2d（图片预处理加速）操作
import ulab.numpy as np                         # 类似python numpy操作，但也会有一些接口不同
import aidemo                                   # aidemo模块，封装ai demo相关前处理、后处理等操作
import time                                     # 时间统计
import struct                                   # 字节字符转换模块
import gc                                       # 垃圾回收模块
import os,sys                                   # 操作系统接口模块
from machine import Pin

# 自定义关键词唤醒类，继承自AIBase基类
class KWSApp(AIBase):
    def __init__(self, kmodel_path, threshold, debug_mode=0):
        super().__init__(kmodel_path)  # 调用基类的构造函数
        self.kmodel_path = kmodel_path  # 模型文件路径
        self.threshold=threshold
        self.debug_mode = debug_mode  # 是否开启调试模式
        self.cache_np = np.zeros((1, 256, 105), dtype=np.float)

    # 自定义预处理，返回模型输入tensor列表
    def preprocess(self,pcm_data):
        pcm_data_list=[]
        # 获取音频流数据
        for i in range(0, len(pcm_data), 2):
            # 每两个字节组织成一个有符号整数，然后将其转换为浮点数，即为一次采样的数据，加入到当前一帧（0.3s）的数据列表中
            int_pcm_data = struct.unpack("<h", pcm_data[i:i+2])[0]
            float_pcm_data = float(int_pcm_data)
            pcm_data_list.append(float_pcm_data)
        # 将pcm数据处理为模型输入的特征向量
        mp_feats = aidemo.kws_preprocess(fp, pcm_data_list)[0]
        mp_feats_np = np.array(mp_feats).reshape((1, 30, 40))
        audio_input_tensor = nn.from_numpy(mp_feats_np)
        cache_input_tensor = nn.from_numpy(self.cache_np)
        return [audio_input_tensor,cache_input_tensor]

    # 自定义当前任务的后处理，results是模型输出array列表
    def postprocess(self, results):
        with ScopedTiming("postprocess", self.debug_mode > 0):
            logits_np = results[0]
            self.cache_np= results[1]
            max_logits = np.max(logits_np, axis=1)[0]
            max_p = np.max(max_logits)
            idx = np.argmax(max_logits)
            # 如果分数大于阈值，且idx==1(即包含唤醒词)，播放回复音频
            if max_p > self.threshold:
                return idx
            else:
                return -1


if __name__ == "__main__":
    os.exitpoint(os.EXITPOINT_ENABLE)
    nn.shrink_memory_pool()
    # 设置模型路径和其他参数
    kmodel_path = "/sdcard/examples/kmodel/multi_kws.kmodel"
    # 其它参数
    THRESH = 0.5                # 检测阈值
    SAMPLE_RATE = 16000         # 采样率16000Hz,即每秒采样16000次
    CHANNELS = 1                # 通道数 1为单声道，2为立体声
    FORMAT = paInt16            # 音频输入输出格式 paInt16
    CHUNK = int(0.3 * 16000)    # 每次读取音频数据的帧数，设置为0.3s的帧数16000*0.3=4800

    # 初始化音频预处理接口
    fp = aidemo.kws_fp_create()
    # 初始化音频流
    p = PyAudio()
    # 用于采集实时音频数据
    input_stream = p.open(format=FORMAT,channels=CHANNELS,rate=SAMPLE_RATE,input=True,frames_per_buffer=CHUNK)
    # 用于播放回复音频
    output_stream = p.open(format=FORMAT,channels=CHANNELS,rate=SAMPLE_RATE,output=True,frames_per_buffer=CHUNK)
    # 初始化自定义关键词唤醒实例
    kws = KWSApp(kmodel_path,threshold=THRESH,debug_mode=0)
    last_idx=0

    try:

        while True:
            os.exitpoint()                      # 检查是否有退出信号
            with ScopedTiming("total",1):
                pcm_data=input_stream.read()
                res=kws.run(pcm_data)
                if last_idx!=1 and res==1:
                    print("====Detected XiaonanXiaonan!====")
                    wf = wave.open("/sdcard/examples/utils/wozai.wav", "rb")
                    wav_data = wf.read_frames(CHUNK)
                    while wav_data:
                        output_stream.write(wav_data)
                        wav_data = wf.read_frames(CHUNK)
                    time.sleep(1) # 时间缓冲，用于播放回复声音
                    wf.close()
                elif last_idx!=2 and res==2:
                    print("====Detected Go!====")
                    wf = wave.open("/sdcard/examples/utils/go_new.wav", "rb")
                    wav_data = wf.read_frames(CHUNK)
                    while wav_data:
                        output_stream.write(wav_data)
                        wav_data = wf.read_frames(CHUNK)
                    time.sleep(1.5) # 时间缓冲，用于播放回复声音
                    wf.close()
                elif last_idx!=3 and res==3:
                    print("====Detected Stop!====")
                    wf = wave.open("/sdcard/examples/utils/stop_new.wav", "rb")
                    wav_data = wf.read_frames(CHUNK)
                    while wav_data:
                        output_stream.write(wav_data)
                        wav_data = wf.read_frames(CHUNK)
                    time.sleep(2.5) # 时间缓冲，用于播放回复声音
                    wf.close()
                elif last_idx!=4 and res==4:
                    print("====Detected Wow!====")
                    wf = wave.open("/sdcard/examples/utils/wow_new.wav", "rb")
                    wav_data = wf.read_frames(CHUNK)
                    while wav_data:
                        output_stream.write(wav_data)
                        wav_data = wf.read_frames(CHUNK)
                    time.sleep(2.5) # 时间缓冲，用于播放回复声音
                    wf.close()
                else:
                    print("Deactivated!")
                last_idx=res
                gc.collect()                    # 垃圾回收
    except Exception as e:
        import sys
        sys.print_exception(e)                  # 打印异常信息
    finally:
        input_stream.stop_stream()
        output_stream.stop_stream()
        input_stream.close()
        output_stream.close()
        aidemo.kws_fp_destroy(fp)
        kws.deinit()                       # 反初始化


