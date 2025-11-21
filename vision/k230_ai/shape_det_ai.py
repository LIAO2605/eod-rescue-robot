from machine import UART, FPIOA
import os
import ujson
import aicube
from media.sensor import *
from media.display import *
from media.media import *
from time import *
import nncase_runtime as nn
import ulab.numpy as np
import time
import utime
import image
import random
import gc
import utime

# 新增：初始化串口3
fpioa = FPIOA()
fpioa.set_function(50, FPIOA.UART3_TXD)  # GPIO50作为TX
fpioa.set_function(51, FPIOA.UART3_RXD)  # GPIO51作为RX
uart3 = UART(UART.UART3, baudrate=115200, bits=UART.EIGHTBITS, parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

# 在全局变量部分新增
SHAPE_DETECT_IDLE = 0      # 空闲状态
SHAPE_DETECT_RUNNING = 1   # 识别中状态
SHAPE_DETECT_PAUSED = 2    # 暂停状态

current_state = SHAPE_DETECT_IDLE
detection_count = 0        # 连续检测计数器
CONFIRM_THRESHOLD = 5     # 需连续10次相同结果

# 新增：中心区域检测参数
CENTER_REGION_WIDTH = 600
CENTER_REGION_HEIGHT = 720
CENTER_REGION_X1 = (1080 - CENTER_REGION_WIDTH) // 2  # 中心区域左边界
CENTER_REGION_Y1 = (720 - CENTER_REGION_HEIGHT) // 2  # 中心区域上边界
CENTER_REGION_X2 = CENTER_REGION_X1 + CENTER_REGION_WIDTH  # 中心区域右边界
CENTER_REGION_Y2 = CENTER_REGION_Y1 + CENTER_REGION_HEIGHT  # 中心区域下边界

# 新增：形状检测结果存储变量
global labels, rescue_task_code, detected_shape
labels = []
detected_shape = None
rescue_task_code = None  # 存储接收到的救援任务号码

display_mode="lcd"     # lcd or hdmi
if display_mode=="lcd":
    DISPLAY_WIDTH = ALIGN_UP(800, 16)
    DISPLAY_HEIGHT = 480
else:
    DISPLAY_WIDTH = ALIGN_UP(1920, 16)
    DISPLAY_HEIGHT = 1080

OUT_RGB888P_WIDTH = ALIGN_UP(1080, 16)
OUT_RGB888P_HEIGH = 720

# 颜色盘
color_four = [(255, 220, 20, 60), (255, 119, 11, 32), (255, 0, 0, 142), (255, 0, 0, 230),
        (255, 106, 0, 228), (255, 0, 60, 100), (255, 0, 80, 100), (255, 0, 0, 70),
        (255, 0, 0, 192), (255, 250, 170, 30), (255, 100, 170, 30), (255, 220, 220, 0),
        (255, 175, 116, 175), (255, 250, 0, 30), (255, 165, 42, 42), (255, 255, 77, 255),
        (255, 0, 226, 252), (255, 182, 182, 255), (255, 0, 82, 0), (255, 120, 166, 157),
        (255, 110, 76, 0), (255, 174, 57, 255), (255, 199, 100, 0), (255, 72, 0, 118),
        (255, 255, 179, 240), (255, 0, 125, 92), (255, 209, 0, 151), (255, 188, 208, 182),
        (255, 0, 220, 176), (255, 255, 99, 164), (255, 92, 0, 73), (255, 133, 129, 255),
        (255, 78, 180, 255), (255, 0, 228, 0), (255, 174, 255, 243), (255, 45, 89, 255),
        (255, 134, 134, 103), (255, 145, 148, 174), (255, 255, 208, 186),
        (255, 197, 226, 255), (255, 171, 134, 1), (255, 109, 63, 54), (255, 207, 138, 255),
        (255, 151, 0, 95), (255, 9, 80, 61), (255, 84, 105, 51), (255, 74, 65, 105),
        (255, 166, 196, 102), (255, 208, 195, 210), (255, 255, 109, 65), (255, 0, 143, 149),
        (255, 179, 0, 194), (255, 209, 99, 106), (255, 5, 121, 0), (255, 227, 255, 205),
        (255, 147, 186, 208), (255, 153, 69, 1), (255, 3, 95, 161), (255, 163, 255, 0),
        (255, 119, 0, 170), (255, 0, 182, 199), (255, 0, 165, 120), (255, 183, 130, 88),
        (255, 95, 32, 0), (255, 130, 114, 135), (255, 110, 129, 133), (255, 166, 74, 118),
        (255, 219, 142, 185), (255, 79, 210, 114), (255, 178, 90, 62), (255, 65, 70, 15),
        (255, 127, 167, 115), (255, 59, 105, 106), (255, 142, 108, 45), (255, 196, 172, 0),
        (255, 95, 54, 80), (255, 128, 76, 255), (255, 201, 57, 1), (255, 246, 0, 122),
        (255, 191, 162, 208)]

root_path="/sdcard/mp_deployment_source/"
config_path=root_path+"deploy_config.json"
deploy_conf={}
debug_mode=1

class ScopedTiming:
    def __init__(self, info="", enable_profile=True):
        self.info = info
        self.enable_profile = enable_profile

    def __enter__(self):
        if self.enable_profile:
            self.start_time = time.time_ns()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        if self.enable_profile:
            elapsed_time = time.time_ns() - self.start_time
            print(f"{self.info} took {elapsed_time / 1000000:.2f} ms")

# 新增：判断检测框是否在中心区域内
def is_in_center_region(det_box):
    """判断检测框是否在中心区域内"""
    x1, y1, x2, y2 = det_box[2], det_box[3], det_box[4], det_box[5]
    box_cx = (x1 + x2) / 2  # 检测框中心X坐标
    box_cy = (y1 + y2) / 2  # 检测框中心Y坐标

    # 判断中心点是否在中心区域内
    if (CENTER_REGION_X1 <= box_cx <= CENTER_REGION_X2 and
        CENTER_REGION_Y1 <= box_cy <= CENTER_REGION_Y2):
        return True
    return False

# 新增：形状检测函数
def detect_rescue_shape(det_boxes):
    global detected_shape, labels
    # 形状映射字典
    shape_mapping = {
        'cylinder': 1,  # 圆柱 -> 任务码1
        'cone': 2,      # 圆锥 -> 任务码2
        'drum': 3       # 腰鼓 -> 任务码3
    }

    if det_boxes:  # 假设det_boxes是检测结果
        for det_box in det_boxes:
            # 获取模型输出的标签（假设labels是类别名称列表）
            label = labels[det_box[0]].lower()  # 转换为小写

            # 检查标签是否在映射表中
            if label in shape_mapping:
                detected_shape = shape_mapping[label]
                print(f"检测到形状: {label} -> 映射为任务码: {detected_shape}")
                return True

    print("未检测到有效形状")
    return False

def handle_uart_commands():
    global current_state, detection_count, rescue_task_code

    while uart3.any():
        data = uart3.read()
        try:
            cmd = data.decode('ascii').strip()

            # 任务码接收（3位数字）
            if len(cmd) == 3 and cmd.isdigit():
                rescue_task_code = int(cmd[-1])
                print(f"更新任务码: {rescue_task_code}")

            # 控制指令处理
            elif cmd == "START":
                if current_state != SHAPE_DETECT_RUNNING:
                    current_state = SHAPE_DETECT_RUNNING
                    detection_count = 0
                    print("进入识别状态")

            elif cmd == "STOP":
                if current_state != SHAPE_DETECT_PAUSED:
                    current_state = SHAPE_DETECT_PAUSED
                    print("暂停识别状态")

        except UnicodeDecodeError:
            print("非ASCII指令忽略")

def wait_for_rescue_code():
    global rescue_task_code
    print("等待救援任务码...")

    while True:
        if uart3.any():
            data = uart3.read()
            try:
                # 解码为ASCII并去除空白字符
                code_str = data.decode('ascii').strip()

                # 严格验证格式（3位数字）
                if len(code_str) == 3 and code_str.isdigit():
                    # 只取最后一位数字作为任务码
                    rescue_task_code = int(code_str[-1])
                    print(f"收到有效任务码: {code_str} -> 提取最后一位: {rescue_task_code}")
                    return True
                else:
                    print(f"无效格式: {code_str}，期待3位数字")

            except UnicodeDecodeError:
                print("非ASCII数据接收错误")
            except Exception as e:
                print(f"数据接收异常: {e}")

        utime.sleep_ms(100)  # 降低CPU占用

def read_deploy_config(config_path):
    # 打开JSON文件以进行读取deploy_config
    with open(config_path, 'r') as json_file:
        try:
            # 从文件中加载JSON数据
            config = ujson.load(json_file)

            # 打印数据（可根据需要执行其他操作）
            #print(config)
        except ValueError as e:
            print("JSON 解析错误:", e)
    return config

def detection():
    global labels, rescue_task_code, current_state, detection_count, detected_shape
    print("det_infer start")

    # 阻塞式等待任务码
    wait_for_rescue_code()  # 新增

    # 使用json读取内容初始化部署变量
    deploy_conf=read_deploy_config(config_path)
    kmodel_name=deploy_conf["kmodel_path"]
    labels=deploy_conf["categories"]
    confidence_threshold= deploy_conf["confidence_threshold"]
    nms_threshold = deploy_conf["nms_threshold"]
    img_size=deploy_conf["img_size"]
    num_classes=deploy_conf["num_classes"]
    nms_option = deploy_conf["nms_option"]
    model_type = deploy_conf["model_type"]
    if model_type == "AnchorBaseDet":
        anchors = deploy_conf["anchors"][0] + deploy_conf["anchors"][1] + deploy_conf["anchors"][2]
    kmodel_frame_size = img_size
    frame_size = [OUT_RGB888P_WIDTH,OUT_RGB888P_HEIGH]
    strides = [8,16,32]

    # 计算padding值
    ori_w = OUT_RGB888P_WIDTH;
    ori_h = OUT_RGB888P_HEIGH;
    width = kmodel_frame_size[0];
    height = kmodel_frame_size[1];
    ratiow = float(width) / ori_w;
    ratioh = float(height) / ori_h;
    if ratiow < ratioh:
        ratio = ratiow
    else:
        ratio = ratioh
    new_w = int(ratio * ori_w);
    new_h = int(ratio * ori_h);
    dw = float(width - new_w) / 2;
    dh = float(height - new_h) / 2;
    top = int(round(dh - 0.1));
    bottom = int(round(dh + 0.1));
    left = int(round(dw - 0.1));
    right = int(round(dw - 0.1));

    # init kpu and load kmodel
    kpu = nn.kpu()
    ai2d = nn.ai2d()
    kpu.load_kmodel(root_path+kmodel_name)
    ai2d.set_dtype(nn.ai2d_format.NCHW_FMT,
                                   nn.ai2d_format.NCHW_FMT,
                                   np.uint8, np.uint8)
    ai2d.set_pad_param(True, [0,0,0,0,top,bottom,left,right], 0, [114,114,114])
    ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel )
    ai2d_builder = ai2d.build([1,3,OUT_RGB888P_HEIGH,OUT_RGB888P_WIDTH], [1,3,height,width])

    # 初始化并配置sensor
    sensor = Sensor()
    sensor.reset()
    # 设置镜像
    sensor.set_hmirror(False)
    # 设置翻转
    sensor.set_vflip(False)
    # 通道0直接给到显示VO，格式为YUV420
    sensor.set_framesize(width = DISPLAY_WIDTH, height = DISPLAY_HEIGHT)
    sensor.set_pixformat(PIXEL_FORMAT_YUV_SEMIPLANAR_420)
    # 通道2给到AI做算法处理，格式为RGB888
    sensor.set_framesize(width = OUT_RGB888P_WIDTH , height = OUT_RGB888P_HEIGH, chn=CAM_CHN_ID_2)
    sensor.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)
    # 绑定通道0的输出到vo
    sensor_bind_info = sensor.bind_info(x = 0, y = 0, chn = CAM_CHN_ID_0)
    Display.bind_layer(**sensor_bind_info, layer = Display.LAYER_VIDEO1)
    if display_mode=="lcd":
        # 设置为ST7701显示，默认800x480
        Display.init(Display.ST7701, to_ide = True)
    else:
        # 设置为LT9611显示，默认1920x1080
        Display.init(Display.LT9611, to_ide = True)

    #创建OSD图像
    osd_img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.ARGB8888)
    try:
        # media初始化
        MediaManager.init()
        # 启动sensor
        sensor.run()
        rgb888p_img = None
        ai2d_input_tensor = None
        data = np.ones((1,3,width,height),dtype=np.uint8)
        ai2d_output_tensor = nn.from_numpy(data)
        while  True:
            handle_uart_commands()  # 优先处理指令

            with ScopedTiming("total",debug_mode > 0):
                rgb888p_img = sensor.snapshot(chn=CAM_CHN_ID_2)
                # for rgb888planar
                if rgb888p_img.format() == image.RGBP888:
                    ai2d_input = rgb888p_img.to_numpy_ref()
                    ai2d_input_tensor = nn.from_numpy(ai2d_input)
                    ai2d_builder.run(ai2d_input_tensor, ai2d_output_tensor)

                    # set input
                    kpu.set_input_tensor(0, ai2d_output_tensor)
                    # run kmodel
                    kpu.run()
                    # get output
                    results = []
                    for i in range(kpu.outputs_size()):
                        out_data = kpu.get_output_tensor(i)
                        result = out_data.to_numpy()
                        result = result.reshape((result.shape[0]*result.shape[1]*result.shape[2]*result.shape[3]))
                        del out_data
                        results.append(result)
                    gc.collect()

                    # postprocess
                    if model_type == "AnchorBaseDet":
                        det_boxes = aicube.anchorbasedet_post_process( results[0], results[1], results[2], kmodel_frame_size, frame_size, strides, num_classes, confidence_threshold, nms_threshold, anchors, nms_option)
                    elif model_type == "GFLDet":
                        det_boxes = aicube.gfldet_post_process( results[0], results[1], results[2], kmodel_frame_size, frame_size, strides, num_classes, confidence_threshold, nms_threshold, nms_option)
                    else:
                        det_boxes = aicube.anchorfreedet_post_process( results[0], results[1], results[2], kmodel_frame_size, frame_size, strides, num_classes, confidence_threshold, nms_threshold, nms_option)
                    osd_img.clear()

                    # 绘制中心区域边框（用于可视化）
                    center_region_display_x1 = CENTER_REGION_X1 * DISPLAY_WIDTH // OUT_RGB888P_WIDTH
                    center_region_display_y1 = CENTER_REGION_Y1 * DISPLAY_HEIGHT // OUT_RGB888P_HEIGH
                    center_region_display_width = CENTER_REGION_WIDTH * DISPLAY_WIDTH // OUT_RGB888P_WIDTH
                    center_region_display_height = CENTER_REGION_HEIGHT * DISPLAY_HEIGHT // OUT_RGB888P_HEIGH
                    osd_img.draw_rectangle(center_region_display_x1, center_region_display_y1,
                                         center_region_display_width, center_region_display_height,
                                         color=(0, 255, 0), thickness=2)

                    if det_boxes:
                        for det_boxe in det_boxes:
                            x1, y1, x2, y2 = det_boxe[2],det_boxe[3],det_boxe[4],det_boxe[5]
                            w = float(x2 - x1) * DISPLAY_WIDTH // OUT_RGB888P_WIDTH
                            h = float(y2 - y1) * DISPLAY_HEIGHT // OUT_RGB888P_HEIGH

                            # 判断检测框是否在中心区域内，用不同颜色区分
                            if is_in_center_region(det_boxe):
                                # 中心区域内的检测框用绿色
                                box_color = (0, 255, 0)
                            else:
                                # 中心区域外的检测框用红色
                                box_color = (255, 0, 0)

                            osd_img.draw_rectangle(int(x1 * DISPLAY_WIDTH // OUT_RGB888P_WIDTH) ,
                                                int(y1 * DISPLAY_HEIGHT // OUT_RGB888P_HEIGH) ,
                                                int(w) , int(h) , color=box_color)
                            label = labels[det_boxe[0]]
                            score = str(round(det_boxe[1],2))
                            osd_img.draw_string_advanced( int(x1 * DISPLAY_WIDTH // OUT_RGB888P_WIDTH) ,
                                                        int(y1 * DISPLAY_HEIGHT // OUT_RGB888P_HEIGH)-50,32,
                                                        label + " " + score , color=box_color)
                    Display.show_image(osd_img, 0, 0, Display.LAYER_OSD3)
                    gc.collect()

                if current_state == SHAPE_DETECT_RUNNING:
                    # 优先处理中心区域内的目标
                    center_region_boxes = []
                    if det_boxes:
                        for det_boxe in det_boxes:
                            if is_in_center_region(det_boxe):
                                center_region_boxes.append(det_boxe)

                    # 如果中心区域内有目标，优先处理中心区域内的目标
                    if center_region_boxes and detect_rescue_shape(center_region_boxes):
                        detection_count += 1
                        print(f"检测到中心区域内目标，计数: {detection_count}")

                        # 取第一个在中心区域内的目标框
                        det_boxe = center_region_boxes[0]
                        x1, y1, x2, y2 = det_boxe[2], det_boxe[3], det_boxe[4], det_boxe[5]
                        box_cx = (x1 + x2) / 2
                        box_cy = (y1 + y2) / 2
                        cam_cx = OUT_RGB888P_WIDTH / 2
                        cam_cy = OUT_RGB888P_HEIGH / 2
                        dx = box_cx - cam_cx
                        dy = box_cy - cam_cy
                        offset_str = f"{dx},{dy}\n"
                        uart3.write(offset_str.encode('ascii'))
                        print(f"发送偏移量: {offset_str.strip()}")

                        # === 等待小车动作完成信号 ===
                        while True:
                            if uart3.any():
                                data = uart3.read()
                                try:
                                    resp = data.decode('ascii').strip()
                                    if resp == "DONE":
                                        print("收到小车动作完成信号")
                                        break
                                except Exception as e:
                                    print(f"串口数据解析异常: {e}")
                            time.sleep(0.01)  # 防止CPU占用过高

                        # 达到确认阈值时发送结果
                        if detection_count >= CONFIRM_THRESHOLD:
                            match_result = "1" if detected_shape == rescue_task_code else "0"
                            uart3.write(match_result.encode('ascii'))
                            print(f"发送最终结果: {match_result} (检测:{detected_shape}, 任务:{rescue_task_code})")
                            current_state = SHAPE_DETECT_IDLE

                    # 如果中心区域内没有目标，但全局检测到目标，则使用原有功能
                    elif det_boxes and detect_rescue_shape(det_boxes):
                        detection_count += 1
                        print(f"中心区域内无目标，使用全局检测，计数: {detection_count}")

                        # 取第一个目标框（原有逻辑）
                        det_boxe = det_boxes[0]
                        x1, y1, x2, y2 = det_boxe[2], det_boxe[3], det_boxe[4], det_boxe[5]
                        box_cx = (x1 + x2) / 2
                        box_cy = (y1 + y2) / 2
                        cam_cx = OUT_RGB888P_WIDTH / 2
                        cam_cy = OUT_RGB888P_HEIGH / 2
                        dx = box_cx - cam_cx
                        dy = box_cy - cam_cy
                        offset_str = f"{dx},{dy}\n"
                        uart3.write(offset_str.encode('ascii'))
                        print(f"发送偏移量: {offset_str.strip()}")

                        # === 等待小车动作完成信号 ===
                        while True:
                            if uart3.any():
                                data = uart3.read()
                                try:
                                    resp = data.decode('ascii').strip()
                                    if resp == "DONE":
                                        print("收到小车动作完成信号")
                                        break
                                except Exception as e:
                                    print(f"串口数据解析异常: {e}")
                            time.sleep(0.01)  # 防止CPU占用过高

                        # 达到确认阈值时发送结果
                        if detection_count >= CONFIRM_THRESHOLD:
                            match_result = "1" if detected_shape == rescue_task_code else "0"
                            uart3.write(match_result.encode('ascii'))
                            print(f"发送最终结果: {match_result} (检测:{detected_shape}, 任务:{rescue_task_code})")
                            current_state = SHAPE_DETECT_IDLE

                    else:
                        detection_count = 0  # 结果不一致时重置计数器
                        print("未检测到有效目标")

                elif current_state == SHAPE_DETECT_PAUSED:
                    time.sleep(0.1)  # 暂停状态下降低CPU占用
                rgb888p_img = None
    except Exception as e:
        print(f"An error occurred during buffer used: {e}")
    finally:
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        del ai2d_input_tensor
        del ai2d_output_tensor
        #停止摄像头输出
        sensor.stop()
        #去初始化显示设备
        Display.deinit()
        #释放媒体缓冲区
        MediaManager.deinit()
        gc.collect()
        time.sleep(1)
        nn.shrink_memory_pool()
    print("det_infer end")
    return 0


if __name__=="__main__":
    detection()
