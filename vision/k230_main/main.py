from machine import Pin
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *
import time, os, sys, math, gc

# 调试模式开关
DEBUG_MODE = True

# 小车模式选择枚举类
class Mode:
    x_distance = 1
    y_distance = 2
    rotate = 3
    qrcode = 4
    x_dis_mm = 5
    y_dim_mm = 6
    grub_1 = 7                  #抓取排爆物
    grub_2 = 8                  #将机械臂调转到排爆通方向
    down_1 = 9                  #放置排爆物
    down_2 = 10                 #将抓住人质的机械臂抬起
    adjust_height = 11          #调整机械臂到二维码高度
    arm_turn_back = 12          #机械臂回转到复位位置
    adjust_height_light = 13    #调整机械臂到靶心识别高度
    adjust_height_color = 14    #调整机械臂到排爆物颜色识别高度
    grub_3 = 15                 #抓取救援人质
    anti_terror = 16            # 靶心任务
    obstacle_crossing = 25      # 越障模式
    hostage_rescue = 26         # 救援模式
    laser_control = 27          # 激光控制
    shape_detection = 28        # 形状识别模式

# 输入一个十进制的[-128, 127]范围内的整数，获取它补码的十进制
def get_int8(num: float) -> int:
    assert 127 >= num >= -128, "int8类型范围为[-128, 127]"
    return int(num) if num >= 0 else int(255 + num + 1)

# 运动控制类
class MoveControl:
    def __init__(self, uart_id=2, baudrate=115200):
        # 配置GPIO为UART功能
        fpioa = FPIOA()
        fpioa.set_function(49, FPIOA.GPIO49)  # 将物理引脚49映射到GPIO49功能
        fpioa.set_function(11, FPIOA.UART2_TXD)  # GPIO11作为TX
        fpioa.set_function(12, FPIOA.UART2_RXD)  # GPIO12作为RX

        self.align_start_time = 0
        self.stable_count = 0  # 稳定状态计数器
        self.last_position = (0, 0)  # 上次识别的位置

        # 初始化GPIO49为输出模式
        self.gpio49 = Pin(49, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        self.gpio49.value(1)  # 设置GPIO49为高电平
        time.sleep(0.1)  # 等待100ms确保稳定

        # 初始化UART
        self.serial = UART(
            uart_id,
            baudrate=baudrate,
            bits=UART.EIGHTBITS,
            parity=UART.PARITY_NONE,
            stop=UART.STOPBITS_ONE
        )
        self.serial.init(baudrate=baudrate)

        # 新增：初始化UART3用于形状识别通信
        fpioa.set_function(50, FPIOA.UART3_TXD)  # GPIO50作为TX
        fpioa.set_function(51, FPIOA.UART3_RXD)  # GPIO51作为RX
        self.uart3 = UART(
            UART.UART3,
            baudrate=115200,
            bits=UART.EIGHTBITS,
            parity=UART.PARITY_NONE,
            stop=UART.STOPBITS_ONE
        )
        self.uart3.init(baudrate=115200)

        # 初始化数据帧 [头帧，模式，X方向，Y方向，角度，二维码1，二维码2，尾帧]
        self.send_buffer = [0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0xFE]

        # 新增状态变量
        self._shape_detection_state = False  # 当前检测状态
        self._last_cmd_time = 0             # 最后指令时间戳
        self._cmd_lock = False              # 指令发送锁

        # 新增救援任务相关变量
        self.rescue_search_offset = 0  # 累计搜索偏移量(mm)
        self.RESCUE_BASE_DISTANCE = 1660  # 救援起点到基地的固定距离(mm)

        # 摄像头参数
        self.picture_width = 800
        self.picture_height = 480
        self.sensor_id = 2

        # 初始化传感器
        self.sensor = None
        self.init_sensor()

        # 场地布局 (单位:mm)
        self.field_size = 3500
        self.zone_positions = {
            'start': (0, 0),
            'qrcode': (300, 0),
            'obstacle': (600, 0),
            'explosive': (900, 0),
            'anti_terror': (1200, 0),
            'rescue': (1500, 0),
            'return': (3000, 0)
        }

        # 更新颜色阈值 - 根据比赛现场的参考色值重新调整
        # 红色 (C0 M100 Y100 K0) -> LAB阈值调整
        # 绿色 (C80 MO Y100 KO) -> LAB阈值调整
        # 蓝色 (C100 MO YO KO) -> LAB阈值调整
        self.color_thresholds = {
            'red': [
                (2, 77, 11, 127, -9, 65),
                (8, 87, 8, 120, -4, 99),
                (6, 86, 8, 114, -16, 63),
                # 可添加更多红色阈值
            ],
            'green': [
                (17, 75, -121, -16, -22, 67),
                (6, 86, -75, -17, -74, 100),
                (24, 62, -78, -17, 23, 127),
            ],
            'blue': [
                (0, 100, -128, 64, -128, -11),
                (3, 62, -85, 57, -87, -11),
                (0, 100, -128, 64, -128, -11),
                # 可添加更多蓝色阈值
            ]
        }

        # 形状参数 (根据俯视图的半径范围)
        self.shape_params = {
            1: ('cylinder', 25, 35),  # 圆柱形（直径50，半径约25）
            2: ('cone', 15, 25),      # 圆锥形（直径30，半径约15）
            3: ('drum', 15, 25)       # 腰鼓形（最大直径约30，半径约15-25）
        }

    def init_sensor(self):
        """初始化摄像头传感器"""
        self.sensor = Sensor(id=self.sensor_id)
        self.sensor.reset()
        self.sensor.set_framesize(width=self.picture_width,
                                 height=self.picture_height,
                                 chn=CAM_CHN_ID_0)
        self.sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)

        Display.init(Display.ST7701, width=self.picture_width,
                    height=self.picture_height, to_ide=True)
        MediaManager.init()
        self.sensor.run()
        print("摄像头初始化完成")

    # 生成串口数据、发送数据并等待回传结果
    def __send_serial_msg(self, mode, x_dis=None, y_dis=None, angel=None):
        if mode == Mode.x_distance:
            self.send_buffer[1] = mode
            self.send_buffer[2] = (x_dis >> 8) & 0xFF
            self.send_buffer[3] = x_dis & 0xFF

        elif mode == Mode.y_distance:
            self.send_buffer[1] = mode
            self.send_buffer[2] = (y_dis >> 8) & 0xFF
            self.send_buffer[3] = y_dis & 0xFF

        elif mode == Mode.rotate:
            self.send_buffer[1] = mode
            self.send_buffer[4] = get_int8(angel)

        elif mode == Mode.x_dis_mm:
            self.send_buffer[1] = mode
            self.send_buffer[2] = get_int8(x_dis)

        elif mode == Mode.y_dim_mm:
            self.send_buffer[1] = mode
            self.send_buffer[3] = get_int8(y_dis)

        elif mode in [Mode.grub_1, Mode.grub_2, Mode.grub_3, Mode.down_1, Mode.down_2,
                     Mode.obstacle_crossing, Mode.laser_control, Mode.adjust_height, Mode.arm_turn_back, Mode.adjust_height_light, Mode.adjust_height_color, Mode.anti_terror]:
            self.send_buffer[1] = mode

        self.serial.write(bytes(self.send_buffer))
        self.__wait_for_movement_done()
        time.sleep(0.05)

    # 等待动作完成
    def __wait_for_movement_done(self):
        """等待下位机返回动作完成信号"""
        start_time = time.ticks_ms()
        timeout = 30000  # 30秒超时

        while True:
            # 超时检查
            if time.ticks_diff(time.ticks_ms(), start_time) > timeout:
                print("等待动作完成超时")
                return False

            data = self.serial.read()
            if data:
                if DEBUG_MODE:
                    print(f"收到串口响应: {bytes(data).hex()}")

                if len(data) >= 3 and data[0] == 0xFF and data[1] == 0x01:
                    return True
                elif len(data) == 1 and data[0] == 0xFF:
                    data2 = self.serial.read(2)
                    if data2 and data2[0] == 0x01:
                        return True
            time.sleep(0.01)  # 防止过高的CPU占用

    # 程序启动后，需要等待下位机启动指令
    def wait_for_start_cmd(self):
        """等待下位机启动指令 [0xFF, 0x02, 0xFE]"""
        print("等待下位机启动指令")
        start_time = time.ticks_ms()
        timeout = 60000  # 60秒超时

        while True:
            # 超时检查
            if time.ticks_diff(time.ticks_ms(), start_time) > timeout:
                print("等待启动指令超时")
                return False

            data = self.serial.read()
            if data:
                if DEBUG_MODE:
                    print(f"收到串口响应: {bytes(data).hex()}")

                if len(data) >= 3 and data[0] == 0xFF and data[1] == 0x02:
                    print("接收到下位机启动指令")
                    return True
                elif len(data) == 1 and data[0] == 0xFF:
                    data2 = self.serial.read(2)
                    if data2 and data2[0] == 0x02:
                        print("接收到下位机启动指令")
                        return True
            time.sleep(0.01)  # 防止过高的CPU占用

    def __send_rescue_task_code(self, task_code):
        """发送救援任务码到形状识别模块"""
        if not isinstance(task_code, str) or len(task_code) != 3:
            print("错误：任务码必须是3位字符串")
            return False

        try:
            self.uart3.write(task_code.encode('ascii'))
            time.sleep(1.0)
            print(f"已发送救援任务码: {task_code}")
            return True
        except Exception as e:
            print(f"发送任务码失败: {e}")
            return False

    def __send_shape_detection_cmd(self, start=True):
        """线程安全的指令发送方法"""
        # 状态检查（避免重复发送相同指令）
        if start == self._shape_detection_state:
            return True

        # 指令间隔保护（最小100ms）
        if time.ticks_diff(time.ticks_ms(), self._last_cmd_time) < 100:
            return False

        # 获取指令锁
        if self._cmd_lock:
            return False
        self._cmd_lock = True

        try:
            # 清空缓冲区
            while self.uart3.any():
                self.uart3.read()

            # 发送指令
            cmd = "START" if start else "STOP"
            self.uart3.write(cmd.encode('ascii'))
            print(f"已发送{'开始' if start else '停止'}检测指令")

            # 更新状态
            self._shape_detection_state = start
            self._last_cmd_time = time.ticks_ms()

            # 等待硬件响应（新增）
            time.sleep(0.05)
            return True
        except Exception as e:
            print(f"指令发送异常: {e}")
            return False
        finally:
            self._cmd_lock = False

    def __execute_grab_sequence(self):
        """执行抓取动作序列"""
        try:
            print("形状匹配!")

            # 执行抓取动作
            self.move_in_mm(x=8)
            self.__send_serial_msg(mode=Mode.grub_3)
            print("救援目标抓取成功!")
            time.sleep(1.0)

            self.__send_serial_msg(mode=Mode.down_2)
            print("机械臂抓住人质抬起!")
            time.sleep(1.0)
            self.set_distance(y=-0.03)
            time.sleep(0.5)
            return True
        except Exception as e:
            print(f"抓取执行失败: {e}")
            return False

    def __wait_for_shape_confirmation(self):
        """
        持续等待形状识别模块返回确认信号（取消超时限制）
        :return: True-匹配成功（收到'1'信号）
        """
        while True:  # 无限循环等待
            if self.uart3.any():
                data = self.uart3.read()
                try:
                    response = data.decode('ascii').strip()
                    if response == '1':
                        print("收到形状匹配确认信号")
                        return True
                    elif response == '0':
                        print("收到不匹配信号，继续等待...")
                    else:
                        print(f"收到未知信号: {response}")
                except UnicodeDecodeError:
                    print("警告：接收到非ASCII数据")
                except Exception as e:
                    print(f"数据解析异常: {e}")

            # 适度休眠避免CPU过载
            time.sleep(0.1)

    # 基本运动控制 ========================================

    def set_distance(self, x: float = 0, y: float = 0):
        """距离控制 (单位:米)"""
        if abs(x) > 0:
            x_dis = int(x * 100)
            self.__send_serial_msg(mode=Mode.x_distance, x_dis=x_dis)
        if abs(y) > 0:
            y_dis = int(y * 100)
            self.__send_serial_msg(mode=Mode.y_distance, y_dis=y_dis)

    def move_in_mm(self, x: int = 0, y: int = 0):
        """毫米级移动控制"""
        if abs(x) > 0:
            x = max(min(int(x), 127), -128)
            self.__send_serial_msg(mode=Mode.x_dis_mm, x_dis=x)
        if abs(y) > 0:
            y = max(min(int(y), 127), -128)
            self.__send_serial_msg(mode=Mode.y_dim_mm, y_dis=y)

    def rotate(self, angle: int):
        """旋转控制"""
        assert -127 <= angle <= 128, "角度应在[-127, 128]之间"
        self.__send_serial_msg(mode=Mode.rotate, angel=angle)

    def turn_right(self):
        """右转90度"""
        self.rotate(-90)

    def turn_left(self):
        """左转90度"""
        self.rotate(90)

    def cross_obstacle(self, count=3):
        """
        越过障碍物区的减速带
        :param count: 需要越过的减速带数量
        """
        print(f"开始越过{count}个减速带")
        for i in range(count):
            self.__send_serial_msg(mode=Mode.obstacle_crossing)
            print(f"已越过第{i+1}个减速带")
            time.sleep(0.5)

    # 任务执行方法 ========================================

    def scan_qrcode(self, retry=60):
        """扫描二维码获取任务信息"""
        print("开始扫码...")
        task_code = None

        for attempt in range(retry):
            img = self.sensor.snapshot(chn=CAM_CHN_ID_0)
            # 始终显示当前画面
            Display.show_image(img, x=0, y=0)

            codes = img.find_qrcodes()

            if codes:
                code = codes[0].payload()
                print(f"二维码内容: {code}")
                if len(code) == 3 and code.isdigit():
                    task_code = code
                    print(f"任务码已存储: {task_code}")
                    img.draw_rectangle(codes[0].rect(), color=(255, 0, 0), thickness=3)
                    img.draw_string_advanced(50, 50, 32, task_code)
                    Display.show_image(img, x=0, y=0)
                    break
                else:
                    print("二维码格式错误，需为三位数字")
            else:
                print(f"未检测到二维码，重试 {attempt+1}/{retry}")
                time.sleep(0.5)

        if not task_code:
            print("二维码扫描失败，使用默认任务: 111")
            task_code = "111"

        return task_code

    def detect_color_object(self, target_color, retry=20, interval=0.3):
        """
        识别特定颜色的物体（带重试机制）
        修改：始终显示摄像头画面
        :param target_color: 目标颜色 ('red', 'green', 'blue')
        :param retry: 重试次数
        :param interval: 重试间隔(秒)
        :return: (中心x, 中心y, 宽度, 高度) 或 None
        """
        thresholds = self.color_thresholds[target_color]
        for attempt in range(retry):
            img = self.sensor.snapshot(chn=CAM_CHN_ID_0)
            display_img = img.copy()  # 创建用于显示的副本

            # 图像预处理
            img = img.histeq()  # 直方图均衡化增强对比度
            img = img.gaussian(1)  # 高斯模糊降噪

            for idx, th in enumerate(thresholds):
                blobs = img.find_blobs([th],
                                    pixels_threshold=3000,
                                    area_threshold=4000,
                                    merge=True, margin=10)

                if blobs:
                    center_x = self.picture_width // 2
                    center_y = self.picture_height // 2
                    def distance_to_center(b):
                        return math.sqrt((b.cx() - center_x)**2 + (b.cy() - center_y)**2)
                    closest_blob = min(blobs, key=distance_to_center)
                    display_img.draw_rectangle(closest_blob.rect())
                    display_img.draw_cross(closest_blob.cx(), closest_blob.cy())
                    Display.show_image(display_img)
                    print(f"成功识别目标颜色：{target_color}，使用第{idx+1}组阈值")
                    return (closest_blob.cx(), closest_blob.cy(),
                            closest_blob.w(), closest_blob.h())
            # 如果所有阈值都没识别到
            Display.show_image(display_img)
            if attempt < retry - 1:
                print(f"识别失败，第 {attempt+1}/{retry} 次重试...（已切换所有阈值）")
                time.sleep(interval)
        print(f"多次识别失败: {target_color}")
        return None

    def detect_shape(self, shape_code, retry=20, interval=0.3):
        """
        优化后的形状识别方法 - 结合边缘检测和轮廓分析
        :param shape_code: 形状代码 (1:圆柱, 2:圆锥, 3:腰鼓)
        :param retry: 重试次数
        :param interval: 重试间隔(秒)
        :return: (中心x, 中心y) 或 None
        """
        # 根据形状代码获取对应的半径范围
        shape_name, min_radius, max_radius = self.shape_params[shape_code]

        for attempt in range(retry):
            img = self.sensor.snapshot(chn=CAM_CHN_ID_0)
            display_img = img.copy()

            # 图像预处理
            img = img.to_grayscale()  # 转换为灰度图像
            img = img.histeq()        # 直方图均衡化
            img = img.gaussian(1)     # 高斯模糊降噪

            # 圆形检测
            circles = img.find_circles(threshold=6000)

            if circles:
                valid_circles = []
                for circle in circles:
                    radius = circle.r()
                    if min_radius <= radius <= max_radius:
                        valid_circles.append(circle)

                if valid_circles:
                    # 选择最接近画面中心的圆
                    center_x = self.picture_width // 2
                    center_y = self.picture_height // 2

                    def distance_to_center(c):
                        return math.sqrt((c.cx() - center_x)**2 + (c.cy() - center_y)**2)

                    closest_circle = min(valid_circles, key=distance_to_center)

                    # 绘制识别结果
                    display_img.draw_circle(closest_circle.circle(), color=(0, 255, 0), thickness=3)
                    Display.show_image(display_img)

                    return closest_circle.cx(), closest_circle.cy()

            # 显示当前画面
            Display.show_image(display_img)
            if attempt < retry - 1:
                print(f"未找到{shape_name}形状，第{attempt+1}/{retry}次重试...")
                time.sleep(interval)

        print(f"多次尝试未检测到{shape_name}形状")
        return None

    def align_to_target(self, target_color, threshold=2):  # 增大阈值到30像素
        img_center_x = self.picture_width // 2
        # 计算图像中心点的x坐标（图像宽度除以2）

        img_center_y = self.picture_height // 2
        # 计算图像中心点的y坐标（图像高度除以2）

        self.align_start_time = time.ticks_ms()
        # 记录对准开始的时间（用于后续超时判断）

        self.stable_count = 0
        # 稳定计数器归零（用于判断对准是否稳定）

        max_stable_count = 3  # 增加稳定确认次数
        # 设定连续多少次检测到位置变化很小才算真正对准

        print(f"开始对准 {target_color} 目标...")
        # 打印开始对准的提示信息

        # 初始检测
        target_pos = self.detect_color_object(target_color, retry=30)
        # 检测目标颜色物体的位置，最多重试20次

        if not target_pos:
            print("初始位置未发现目标")
            # 如果没检测到目标，打印提示并返回False
            return False

        dx = target_pos[0] - img_center_x
        # 计算目标中心与图像中心的x方向偏差

        dy = target_pos[1] - img_center_y
        # 计算目标中心与图像中心的y方向偏差

        while abs(dx) > threshold or abs(dy) > threshold:
            # 只要x或y方向的偏差大于阈值，就持续调整

            # 动态计算移动比例（非线性调整）
            distance = math.sqrt(dx**2 + dy**2)
            # 计算目标与中心的欧氏距离

            if distance > 150:
                move_scale = 0.2
            elif distance > 80:
                move_scale = 0.1
            elif distance > 40:
                move_scale = 0.05
            else:  # 精细调整
                move_scale = 0.01
            # 根据距离远近，调整移动比例，距离越远移动越多，越近越小

            # 限制单次最大移动量
            move_x = max(min(int(dx * move_scale), 30), -30)
            move_y = -1 * max(min(int(dy * move_scale), 30), -30)
            # 计算本次移动的x、y距离，并限制最大移动量为±30

            if abs(dx) > threshold:
                print(f"移动X: {move_x}mm")
                self.move_in_mm(x=move_x)
                # 如果x方向偏差大于阈值，执行x方向移动


            if abs(dy) > threshold:
                print(f"移动Y: {move_y}mm")
                self.move_in_mm(y=move_y)
                # 如果y方向偏差大于阈值，执行y方向移动


            time.sleep(0.6)  # 增加等待时间确保运动完成
            # 等待0.6秒，确保移动动作完成

            # 重新检测
            new_pos = self.detect_color_object(target_color, retry=30)
            # 再次检测目标位置，最多重试50次
            print(f"重新检测目标位置: {new_pos}")

            if not new_pos:
                print("目标丢失")
                # 如果检测不到目标，打印提示并跳出循环
                break

            new_dx = new_pos[0] - img_center_x
            new_dy = new_pos[1] - img_center_y
            # 计算新的目标偏差

            # 稳定判断：位置变化小于5像素视为稳定
            if abs(new_dx - dx) < 5 and abs(new_dy - dy) < 5:
                self.stable_count += 1
                # 如果本次与上次偏差变化很小，稳定计数器加1
                print("稳定状态加1")

                if self.stable_count >= max_stable_count:
                    print(f"稳定状态确认 (连续{max_stable_count}次)")
                    # 连续多次稳定，认为对准完成，跳出循环
                    return True
                    break
            else:
                self.stable_count = max(0, self.stable_count - 1)  # 渐变重置
                # 如果不稳定，稳定计数器减1但不小于0

            dx, dy = new_dx, new_dy
            # 更新当前偏差

            # 超时处理（延长到900秒）
            if time.ticks_diff(time.ticks_ms(), self.align_start_time) > 900000:
                print(f"对准超时，最终偏差 X:{dx}, Y:{dy}")
                # 如果对准时间超过100秒，打印超时信息并跳出循环
                break

        # 最终判断（放宽成功条件）
        success = abs(dx) <= threshold*1.55 and abs(dy) <= threshold*1.55
        # 最终只要偏差在阈值的1.5倍以内就算成功

        if success:
            img = self.sensor.snapshot(chn=CAM_CHN_ID_0)
            img.draw_cross(img_center_x, img_center_y, color=(0, 255, 0), size=50)
            Display.show_image(img)
            print(f"对准成功! 偏差 X:{dx}, Y:{dy}")
            time.sleep(1.5)
            return True
            # 对准成功，显示绿色十字，提示成功，等待1.5秒后返回True
        else:
            print(f"对准失败! 偏差 X:{dx}, Y:{dy}")
            return False
            # 对准失败，打印偏差并返回False
    def move_to_zone(self, zone_name):
        """
        移动到指定区域
        :param zone_name: 区域名称 ('start', 'qrcode', 'obstacle', etc.)
        """
        if zone_name in self.zone_positions:
            x, y = self.zone_positions[zone_name]
            print(f"移动到 {zone_name} 区域 ({x}mm, {y}mm)")
            self.move_in_mm(x=x, y=y)

            # 添加移动完成后的稳定时间
            print("等待位置稳定...")
            time.sleep(1.5)  # 1.5秒稳定时间

            # 如果是障碍区，则执行越障
            if zone_name == 'obstacle':
                self.cross_obstacle(count=3)
        else:
            print(f"未知区域: {zone_name}")

    def detect_any_color(self, retry=10, interval=0.2):
            """
            在单帧或多帧中检测任意已配置颜色。
            返回第一个检测到的颜色和位置信息： (color_name, cx, cy, w, h) 或 None
            """
            for attempt in range(retry):
                img = self.sensor.snapshot(chn=CAM_CHN_ID_0)
                proc = img.histeq()
                proc = proc.gaussian(1)
                display = img.copy()
                # 逐颜色、逐阈值检测
                for color_name, th_list in self.color_thresholds.items():
                    for idx, th in enumerate(th_list):
                        blobs = proc.find_blobs([th],
                                                pixels_threshold=3000,
                                                area_threshold=4000,
                                                merge=True, margin=10)
                        if blobs:
                            # 选最近中心的 blob
                            center_x = self.picture_width // 2
                            center_y = self.picture_height // 2
                            def distance_to_center(b):
                                return (b.cx() - center_x)**2 + (b.cy() - center_y)**2
                            closest = min(blobs, key=distance_to_center)
                            display.draw_rectangle(closest.rect())
                            display.draw_cross(closest.cx(), closest.cy())
                            Display.show_image(display)
                            print(f"检测到颜色 {color_name}，使用第{idx+1}组阈值")
                            return (color_name, closest.cx(), closest.cy(), closest.w(), closest.h())
                # 未检测到，显示画面并重试
                Display.show_image(display)
                if attempt < retry - 1:
                    print(f"未检测到任何颜色，重试 {attempt+1}/{retry}")
                    time.sleep(interval)
            print("多次尝试未检测到任意颜色")
            return None

    def complete_explosive_task(self, color_code):
        """
        完成排爆任务 (根据图5爆炸物示意图)
        :param color_code: 爆炸物颜色 (1:红, 2:绿, 3:蓝)
        :return: 是否成功
        """
        color_map = {1: 'red', 2: 'green', 3: 'blue'}
        target_color = color_map.get(color_code, 'red')
        print(f"开始排爆任务 - 目标颜色: {target_color}")

        detected_objs = []
        target_index = -1
        grab_index = -1  # 记录抓取时是第几个排爆物

        self.__send_serial_msg(mode=Mode.adjust_height_color)
        print("机械臂转到识别排爆物位置!")
        time.sleep(1.0)  # 等待转向完成

        # 依次识别和对准3个排爆物
        for i in range(3):
            print(f"识别并对准第{i+1}个排爆物...")
            # 检测任意颜色（优先单帧内检测所有颜色）
            detect_result = self.detect_any_color(retry=8, interval=0.2)
            if not detect_result:
                print(f"第{i+1}个排爆物未检测到任何颜色，移动到下一个")
                detected_objs.append({'index': i+1, 'is_target': False})
            else:
                detected_color, cx, cy, w, h = detect_result
                print(f"第{i+1}个排爆物检测到颜色: {detected_color}，开始对准...")
                # 对准检测到的颜色
                if self.align_to_target(detected_color):
                    print(f"第{i+1}个排爆物对准成功")
                    # 对准成功后判断是否为目标颜色
                    if detected_color == target_color:
                        print(f"第{i+1}个排爆物是目标排爆物，准备抓取")
                        detected_objs.append({'index': i+1, 'is_target': True})
                        target_index = i
                        grab_index = i
                        break
                    else:
                        print(f"第{i+1}个排爆物不是目标颜色（{detected_color}），继续搜索")
                        detected_objs.append({'index': i+1, 'is_target': False})
                else:
                    print(f"第{i+1}个排爆物对准失败，跳过")
                    detected_objs.append({'index': i+1, 'is_target': False})

            # 移动到下一个排爆物（第1、2个识别后才移动）
            if i < 2:
                self.set_distance(x=0.15)
                print(f"移动到下一个排爆物位置")
                time.sleep(1.0)

        if target_index == -1:
           print("未找到目标排爆物，任务失败")
           # 兜底策略：未找到目标颜色时，抓取当前位置（假设为第三个），将其移到2号位并放置
           print("未找到目标排爆物，执行兜底抓取并放置到2号位")
           # 设定为第三个位置抓取
           grab_index = 2

           # 直接抓取（尝试）
           self.__send_serial_msg(mode=Mode.grub_1)
           print("兜底抓取：已尝试抓取当前位置排爆物")
           time.sleep(1.0)

           # 调整机械臂到放置方向
           self.__send_serial_msg(mode=Mode.grub_2)
           print("机械臂转到放置方向")
           time.sleep(1.0)

           # 将物体移动到2号位（从第3位左移到第2位）
           move_to_2nd = -0.15
           print(f"移动到2号位，位移: {move_to_2nd} m")
           self.set_distance(x=move_to_2nd)
           time.sleep(1.0)

           # 微调纵向并放置
        #    self.set_distance(y=-0.02)
           time.sleep(1.0)
           self.__send_serial_msg(mode=Mode.down_1)
           print("兜底放置完成，爆炸物已放入排爆桶")
           time.sleep(1.0)
           
           # 机械臂复位
           self.__send_serial_msg(mode=Mode.arm_turn_back)
           print("机械臂已回转到复位位置")
           time.sleep(1.0)
           self.set_distance(y=-0.02)
           time.sleep(0.5)
           # 返回成功以便继续后续任务（如反恐）
           return True

        print(f"目标排爆物在第{target_index+1}个位置")

        self.__send_serial_msg(mode=Mode.grub_1)
        print("爆炸物抓取成功!")
        time.sleep(1.0)
        self.__send_serial_msg(mode=Mode.grub_2)
        print("机械臂转到了排爆桶方向!")
        time.sleep(1.0)

        # 计算回到2号位需要移动的距离
        move_to_2nd = 0
        if grab_index == 0:
            move_to_2nd = 0.15
            print("目标在第1个，右移到2号位放球")
        elif grab_index == 2:
            move_to_2nd = -0.15
            print("目标在第3个，左移到2号位放球")
        else:
            print("目标在第2个，直接放球")

        if move_to_2nd != 0:
            self.set_distance(x=move_to_2nd)
            time.sleep(1.0)

        # # 对准2号位排爆物
        # if not self.align_to_target(target_color):
        #     print("放球前对准2号位失败，任务终止")
        #     return False


        self.set_distance(y=-0.01)
        time.sleep(1.0)
        self.__send_serial_msg(mode=Mode.down_1)
        print("爆炸物已放入排爆桶")
        time.sleep(1.0)
        self.__send_serial_msg(mode=Mode.arm_turn_back)
        print("机械臂已回转到复位位置")
        time.sleep(1.0)
        return True


    def complete_anti_terror_task(self, color_code):
        """
        完成反恐任务 (根据靶标示意图)
        :param color_code: 靶标颜色 (1:红, 2:绿, 3:蓝)
        :return: 是否成功
        """
        #反恐任务移动
        self.set_distance(x=0.5)
        time.sleep(1.0)
        self.set_distance(x=0.5)
        time.sleep(1.0)
        self.set_distance(x=0.51)
        time.sleep(0.8)
        self.set_distance(y=-0.01)
        time.sleep(1.0)

        # 扩展反恐任务专用颜色阈值 - 每个颜色4组阈值
        anti_terror_color_thresholds = {
            'red': [
                (99, 4, 96, 20, 120, -25),    # 第1组红色阈值
                (25, 45, 25, 127, 0, 127),    # 第2组红色阈值
                (35, 95, 122, 22, 120, 6),    # 第3组红色阈值
                (32, 88, 90, 28, 95, -5)      # 第4组红色阈值
            ],
            'green': [
                (9, 86, -61, -27, 35, -36),   # 第1组绿色阈值
                (5, 90, -65, -20, 30, -40),   # 第2组绿色阈值
                (10, 80, -60, -30, 40, -30),  # 第3组绿色阈值
                (0, 100, -70, -10, 20, -50)   # 第4组绿色阈值
            ],
            'blue': [
                (38, 69, 19, -37, -97, -13),  # 第1组蓝色阈值
                (30, 50, -25, 15, -128, -20), # 第2组蓝色阈值
                (50, 72, 127, -36, -73, -1),  # 第3组蓝色阈值
                (50, 66, 21, -55, -83, -1)    # 第4组蓝色阈值
            ]
        }

        color_map = {1: 'red', 2: 'green', 3: 'blue'}
        target_color = color_map.get(color_code, 'red')
        print(f"开始反恐任务 - 目标颜色: {target_color}")

        # 初始化位移记录变量
        task_displacement = 0  # 记录任务过程中的位移（单位：毫米）

        self.__send_serial_msg(mode=Mode.adjust_height_light)
        print("机械臂已调整到靶心识别高度")
        time.sleep(1.0)

        # 初始化对准参数
        img_center_x = self.picture_width // 2
        img_center_y = self.picture_height // 2
        alignment_threshold = 7
        align_start_time = time.ticks_ms()
        stable_count = 0
        max_stable_count = 3

        # 新增：记录每个颜色成功使用的阈值索引
        success_thresholds = {
            'red': None,
            'green': None,
            'blue': None
        }

        print(f"开始对准 {target_color} 靶心...")

        # 主对准循环
        aligned = False
        search_attempt = 0
        max_search_attempts = 15

        while search_attempt < max_search_attempts:
            # 获取当前图像
            img = self.sensor.snapshot(chn=CAM_CHN_ID_0)
            display_img = img.copy()

            # 存储检测到的颜色区域
            color_areas = {}
            target_found = False
            threshold_index = -1

            # 检查是否已经有成功的阈值
            if success_thresholds[target_color] is not None:
                # 使用之前成功的阈值
                threshold_idx = success_thresholds[target_color]
                color_threshold = anti_terror_color_thresholds[target_color][threshold_idx]
                print(f"使用之前成功的第{threshold_idx + 1}组{target_color}阈值")

                # 检测特定颜色的区域
                blobs = img.find_blobs([color_threshold],
                                    pixels_threshold=1500,
                                    area_threshold=500,
                                    merge=True)

                if blobs:
                    # 检查每个区域是否为圆形
                    valid_blobs = []
                    for blob in blobs:
                        w = blob.w()
                        h = blob.h()

                        # 尺寸限制
                        min_size = 20
                        max_size = 350

                        if w < min_size or h < min_size:
                            continue
                        if w > max_size or h > max_size:
                            continue

                        if blob.area() > 25000:
                            continue

                        aspect_ratio = w / h if h != 0 else 1.0
                        if 0.7 <= aspect_ratio <= 1.3:
                            valid_blobs.append(blob)

                    if valid_blobs:
                        # 选择最接近画面中心的圆形区域
                        def distance_to_center(b):
                            return math.sqrt((b.cx() - img_center_x)**2 + (b.cy() - img_center_y)**2)

                        closest_blob = min(valid_blobs, key=distance_to_center)
                        color_areas[target_color] = closest_blob
                        threshold_index = threshold_idx
                        target_found = True
                    else:
                        print("使用成功阈值但未找到有效区域，尝试重新搜索所有阈值")
                        # 重置成功阈值，重新尝试所有阈值
                        success_thresholds[target_color] = None
                else:
                    print("使用成功阈值但未找到任何区域，尝试重新搜索所有阈值")
                    # 重置成功阈值，重新尝试所有阈值
                    success_thresholds[target_color] = None

            # 如果没有成功阈值或成功阈值失效，尝试所有阈值
            if not target_found:
                # 快速切换阈值检测
                for threshold_idx, color_threshold in enumerate(anti_terror_color_thresholds[target_color]):
                    print(f"尝试第{threshold_idx + 1}组{target_color}阈值")

                    # 检测特定颜色的区域
                    blobs = img.find_blobs([color_threshold],
                                        pixels_threshold=1500,
                                        area_threshold=500,
                                        merge=True)

                    if blobs:
                        # 检查每个区域是否为圆形
                        valid_blobs = []
                        for blob in blobs:
                            w = blob.w()
                            h = blob.h()

                            # 尺寸限制
                            min_size = 20
                            max_size = 350

                            if w < min_size or h < min_size:
                                continue
                            if w > max_size or h > max_size:
                                continue

                            if blob.area() > 25000:
                                continue

                            aspect_ratio = w / h if h != 0 else 1.0
                            if 0.7 <= aspect_ratio <= 1.3:
                                valid_blobs.append(blob)

                        if valid_blobs:
                            # 选择最接近画面中心的圆形区域
                            def distance_to_center(b):
                                return math.sqrt((b.cx() - img_center_x)**2 + (b.cy() - img_center_y)**2)

                            closest_blob = min(valid_blobs, key=distance_to_center)
                            color_areas[target_color] = closest_blob
                            threshold_index = threshold_idx
                            target_found = True
                            # 记录成功的阈值
                            success_thresholds[target_color] = threshold_idx
                            print(f"找到有效阈值: 第{threshold_idx + 1}组{target_color}阈值")
                            break  # 找到目标后跳出阈值循环

                    # 每组阈值尝试后短暂延迟
                    time.sleep(0.1)

            # 绘制目标区域和中心点
            if target_found and target_color in color_areas:
                target_blob = color_areas[target_color]
                color_val = (255, 0, 0) if target_color == 'red' else (
                    (0, 255, 0) if target_color == 'green' else (0, 0, 255))

                # 绘制圆形区域
                display_img.draw_ellipse(
                    target_blob.x() + target_blob.w() // 2,
                    target_blob.y() + target_blob.h() // 2,
                    target_blob.w() // 2,
                    target_blob.h() // 2,
                    0, 0, 360,
                    color=color_val, thickness=2
                )

                # 绘制中心点
                center_x = target_blob.cx()
                center_y = target_blob.cy()
                display_img.draw_cross(center_x, center_y, color=color_val, size=10, thickness=2)

                display_img.draw_string_advanced(10, 10, 20,
                                            f"Threshold: {threshold_index + 1}",
                                            color=(255, 255, 255))
                display_img.draw_string_advanced(10, 40, 20,
                                            f"Center: ({center_x}, {center_y})",
                                            color=(255, 255, 255))

            # 绘制图像中心
            display_img.draw_cross(img_center_x, img_center_y, color=(255, 255, 255),
                                size=20, thickness=2)

            # 显示图像
            Display.show_image(display_img)

            # 检查是否找到目标颜色区域
            if not target_found:
                search_attempt += 1
                print(f"第{search_attempt}次搜索: 所有阈值均未检测到{target_color}靶心")

                if search_attempt < max_search_attempts:
                    # 向前搜索移动
                    search_distance = 40
                    print(f"向前移动{search_distance}mm进行搜索")
                    self.move_in_mm(x=search_distance)
                    task_displacement += search_distance
                    time.sleep(1.0)
                    continue
                else:
                    print("多次搜索未找到目标，尝试默认位置移动")
                    # 执行默认前进并转向
                    print("向前移动10厘米")
                    self.set_distance(y=3)
                    time.sleep(1.0)
                    print("向右转90度")
                    self.turn_right()
                    time.sleep(1.0)
                    self.__send_serial_msg(mode=Mode.arm_turn_back)
                    print("机械臂已回转到复位位置")
                    time.sleep(1.0)
                    return False

            # 找到目标后的对准逻辑
            target_blob = color_areas[target_color]
            center_x = target_blob.cx()
            center_y = target_blob.cy()
            dx = center_x - img_center_x
            dy = center_y - img_center_y

            print(f"检测到圆形靶心，中心坐标: ({center_x}, {center_y})")
            print(f"偏移量: dx={dx}, dy={dy}")

            # 检查是否对准
            if abs(dx) <= alignment_threshold:
                stable_count += 1
                print(f"稳定状态 {stable_count}/{max_stable_count}")

                if stable_count >= max_stable_count:
                    print("成功对准靶心!")
                    aligned = True
                    break
                else:
                    time.sleep(0.5)
                    continue
            else:
                stable_count = 0

            print(f"使用第{threshold_index + 1}组阈值，偏移量: dx={dx}, dy={dy}")

            # 动态计算移动比例
            distance = math.sqrt(dx**2 + dy**2)
            if distance > 150:
                move_scale = 0.15
            elif distance > 80:
                move_scale = 0.08
            elif distance > 40:
                move_scale = 0.04
            else:
                move_scale = max(0.03, 1.0 / abs(dx) if dx != 0 else 0.03)

            # 像素转毫米
            move_x_mm = int(round(dx * move_scale))
            move_y_mm = int(round(dy * move_scale))

            max_move = 15
            move_x_mm = max(min(move_x_mm, max_move), -max_move)
            move_y_mm = max(min(move_y_mm, max_move), -max_move)

            # 发送移动指令
            try:
                if abs(dx) > alignment_threshold:
                    print(f"X方向移动: {move_x_mm}mm")
                    self.move_in_mm(x=move_x_mm)
                    task_displacement += move_x_mm

            except Exception as e:
                print(f"移动指令异常: {e}")

            time.sleep(0.5)

            # 超时处理
            if time.ticks_diff(time.ticks_ms(), align_start_time) > 90000:
                print("对准超时")
                break

        # 对准后发射激光
        if aligned:
            try:
                self.move_in_mm(x=8)
                time.sleep(0.5)
                self.__send_serial_msg(mode=Mode.anti_terror)
                time.sleep(1.0)
                print("机械臂转到发射位置!")
                self.gpio49.low()
                print("激光已发射，反恐任务完成!")
                time.sleep(5.0)
                self.gpio49.high()
                time.sleep(1.0)

                # 计算剩余距离并移动到转弯处
                remaining_distance = 750 - task_displacement
                remaining_distance = remaining_distance / 1000.0
                print(f"移动到转弯处，剩余距离: {remaining_distance*1000}mm")
                self.set_distance(x=remaining_distance)

                # 机械臂回转到复位位置
                self.__send_serial_msg(mode=Mode.arm_turn_back)
                print("机械臂已回转到复位位置")
                time.sleep(1.0)

                return True
            except Exception as e:
                print(f"激光控制异常: {e}")
                return False
        else:
            print("对准失败")
            return False

    def complete_rescue_task(self, shape_code):
        """
        完成救援任务（与形状识别模块协同工作）
        持续等待形状匹配结果，无超时限制
        :param shape_code: 目标形状代码 (1:圆柱, 2:圆锥, 3:腰鼓)
        :return: 是否成功
        """
        print(f"开始救援任务 - 目标形状: {self.shape_params[shape_code][0]}")

        #移动到救援区
        # self.set_distance(y=-0.04)
        # time.sleep(1.0)  # 等待位置稳定
        # self.rotate(-0.005)
        self.set_distance(y=-0.04)
        time.sleep(1.0)  # 等待位置稳定
        self.turn_right()
        time.sleep(1.0)  # 等待位置稳定
        # self.set_distance(y=0.04)
        # time.sleep(1.0)  # 等待位置稳定
        self.set_distance(x=0.64)
        time.sleep(1.0)  # 等待位置稳定
        self.set_distance(x=0.21)
        time.sleep(1.0)  # 等待位置稳定
        

        # 阶段1：初始化任务码
        task_code = f"00{shape_code}"  # 前两位保留位

        # 阶段2：发送任务码（带重试机制）
        for retry in range(3):
            if self.__send_rescue_task_code(task_code):
                break
            elif retry == 2:
                print("任务码发送失败，终止任务")
                return False

        # 阶段3：形状识别循环 - 无限等待匹配结果
        search_params = {
            'step': 148,        # 搜索步长(mm)
            'max_steps': 3,    # 最大搜索次数
            'expand_ratio': 1   # 每次扩大搜索范围的比例
        }

        # 重置搜索偏移量
        self.rescue_search_offset = 0
        attempt = 0
        
        # 新增：记录初始位置和微调距离
        initial_position = 0  # 假设初始位置为0
        fine_tune_displacement = 0  # 记录微调移动的总距离

        while attempt < search_params['max_steps']:
            # 发送开始指令（带重试机制）
            cmd_retry = 0
            while cmd_retry < 3:
                if self.__send_shape_detection_cmd(start=True):
                    break
                cmd_retry += 1
                time.sleep(0.1)
            else:
                print("启动检测指令发送失败")
                return False

            # 无限等待形状确认（移除超时限制）
            confirmation = None
            while confirmation is None:
                # 优先处理偏移量指令
                if self.uart3.any():
                    line = self.uart3.readline()
                    if line:
                        try:
                            msg = line.decode('ascii').strip()
                            # 判断是否为偏移量数据（格式为 dx,dy）
                            if ',' in msg and all([s.replace('.', '', 1).replace('-', '', 1).isdigit() for s in msg.split(',')]):
                                dx_str, dy_str = msg.split(',')
                                dx = int(float(dx_str))
                                dy = int(float(dy_str))
                                # ====== 动态比例缩放 ======
                                distance = math.sqrt(dx**2 + dy**2)
                                if distance > 150:
                                    move_scale = 0.2
                                elif distance > 80:
                                    move_scale = 0.1
                                elif distance > 40:
                                    move_scale = 0.07
                                else:
                                    move_scale = 0.01
                                # ====== 先限制偏移再计算移动量 ======
                                max_move = 30
                                dx_clamped = max(min(dx, max_move), -max_move)
                                dy_clamped = max(min(dy, max_move), -max_move)
                                # 先 clamp 再 scale，四舍五入为整数毫米
                                move_x = int(round(dx_clamped * move_scale))
                                move_y = int(round(dy_clamped * move_scale))
                                print(f"收到偏移量: raw(dx,dy)=({dx},{dy}) -> clamp(dx,dy)=({dx_clamped},{dy_clamped}),实际移动: x={move_x}, y={move_y}")
                                
                                # 新增：记录微调移动距离
                                fine_tune_displacement += move_x
                                
                                # ====== 新增：5mm以内不移动 ======
                                if abs(dx_clamped) <= 3:
                                    print("偏移量在5mm以内，无需移动，直接回DONE")
                                    self.uart3.write(b'DONE\n')
                                else:
                                    # 同步执行 X 和 Y 方向的毫米级移动（按需分别调用）
                                    if abs(move_x) > 0:
                                        print(f"移动 X: {move_x} mm")
                                        self.move_in_mm(x=move_x)
                                    # if abs(move_y) > 0:
                                    #     print(f"移动 Y: {-move_y} mm")
                                    #     self.move_in_mm(y=-move_y)
                                    time.sleep(1.0)  # 等待移动完成
                                    self.uart3.write(b'DONE\n')
                                continue  # 继续等待下一个指令或匹配结果
                            elif msg in ['1', '0']:
                                confirmation = msg
                                break
                            else:
                                print(f"收到未知信号: {msg}")
                        except Exception as e:
                            print(f"解析串口3数据异常: {e}")
                time.sleep(0.05)  # 避免CPU过载

            if confirmation == '1':  # 形状匹配
                if self.__execute_grab_sequence():
                    return True
                else:
                    # 抓取失败，继续搜索
                    attempt += 1
            elif confirmation == '0':  # 不匹配
                print("形状不匹配，执行系统化搜索...")
                # 系统性搜索
                current_step = int(search_params['step'] * (search_params['expand_ratio']**attempt))
                print(f"第{attempt+1}次搜索，步长: {current_step}mm")
                self.rescue_search_offset += current_step  # 记录正向移动距离

                # 停止检测（严格时序控制）
                if not self.__send_shape_detection_cmd(start=False):
                    print("停止检测指令发送失败")
                    return False
                time.sleep(0.3)  # 确保指令完全发送
                # 执行移动
                print(f"移动 {current_step} mm 进行搜索")
                self.move_in_mm(x=current_step)
                time.sleep(0.3)  # 等待移动完成
                # 重新启动检测
                if not self.__send_shape_detection_cmd(start=True):
                    print("重启检测失败")
                    return False

                attempt += 1

        # 新增：如果第3次搜索都找不到物料，返回初始位置重新开始
        print("第3次搜索未找到目标，返回初始位置重新开始")
        
        # 计算需要返回的总距离 = 搜索总偏移量 + 微调总距离
        total_return_distance = self.rescue_search_offset + fine_tune_displacement
        
        if total_return_distance != 0:
            print(f"返回初始位置，移动距离: {-total_return_distance}mm")
            
            # 分步返回，避免单次移动距离过大
            max_step = 500  # 单次最大返回距离
            remaining_distance = abs(total_return_distance)
            direction = -1 if total_return_distance > 0 else 1
            
            while remaining_distance > 0:
                step = min(remaining_distance, max_step)
                actual_step = direction * step
                
                print(f"单步返回: {actual_step}mm")
                self.set_distance(x=(actual_step/1000+0.08))
                time.sleep(1.0)  # 等待移动完成
                
                remaining_distance -= step
            
            # 重置位移记录
            self.rescue_search_offset = 0
            fine_tune_displacement = 0
            
            print("已返回初始位置，重新开始救援任务")
            
            # 重新开始救援任务（递归调用）
            return self.complete_rescue_task(shape_code)
        else:
            print("无需移动，已在初始位置")
            return False


    def return_to_base(self):
        """返回基地（带距离补偿）"""
        print("开始返回基地")

        # 计算需要移动的总距离（基础距离 - 搜索偏移量）
        total_distance = self.RESCUE_BASE_DISTANCE - self.rescue_search_offset

        if total_distance != 0:
            print(f"执行距离补偿: 基础距离1600mm - 搜索偏移{self.rescue_search_offset}mm = {total_distance}mm")

            # 分步移动（每步最大0.5米=500mm）
            max_step = 500  # 单次最大移动量(mm)
            remaining = abs(total_distance)
            direction = -1 if total_distance < 0 else 1

            while remaining > 0:
                step = min(remaining, max_step)
                # 转为米（float），保留2位小数
                step_meter = round(direction * step / 1000, 2)
                self.set_distance(x=step_meter)
                remaining -= step
                time.sleep(0.5)  # 每次移动后稳定时间
        else:
            print("无需距离补偿")

        print("已安全返回基地")
        return True

    def run_full_mission(self):
        """执行完整比赛任务"""
        # 等待下位机就绪
        '''
        if not self.wait_for_start_cmd():
            print("下位机未就绪，任务终止")
            return
        '''
        #一键启动
        print("等待一键启动...")
        self.wait_for_start_cmd()
        time.sleep(1.0)

        #移动到二维码区
        self.set_distance(x=0.65)
        time.sleep(1.0)
        self.rotate(90)
        time.sleep(1.0)
        self.set_distance(y=-0.04)
        time.sleep(1.0)
        self.set_distance(x=0.08)
        time.sleep(1.0)

        #将机械臂抬到二维码高度
        self.__send_serial_msg(mode=Mode.adjust_height)
        time.sleep(1.0)  # 等待抬升完成

        # 扫码获取任务
        task_code = self.scan_qrcode()
        print(f"任务代码: {task_code}")
        self.__send_serial_msg(mode=Mode.arm_turn_back)
        print("机械臂已回转到复位位置")
        time.sleep(1.0)  # 等待回转完成

        self.set_distance(x=0.52)
        time.sleep(1.0)
        self.set_distance(y=-0.02)
        time.sleep(1.0)
        self.turn_right()
        time.sleep(1.0)
        self.set_distance(x=0.04)
        time.sleep(1.0)
        self.move_in_mm(y=53)
        time.sleep(1.5)
        self.move_in_mm(x=90)
        time.sleep(1.0)
        self.set_distance(x=0.76)
        time.sleep(1.0)
        self.turn_left()
        time.sleep(1.0)
        self.rotate(-0.01)
        time.sleep(0.5)
        self.move_in_mm(x=40)
        time.sleep(1.0)
        self.move_in_mm(y=-80)
        time.sleep(1.0)
        self.set_distance(x=0.80)
        time.sleep(1.0)
        self.set_distance(y=-0.01)
        self.turn_right()
        time.sleep(1.0)
        self.set_distance(y=0.02)
        time.sleep(0.5)
        self.set_distance(0.90)
        time.sleep(1.0)
        self.move_in_mm(y=-30)
        time.sleep(1.0)
        self.turn_right()
        time.sleep(1.0)
        self.set_distance(y=0.07)
        time.sleep(1.0)
        self.set_distance(x=0.51)
        time.sleep(1.0)


        # 解析任务码
        explosive_color = int(task_code[0])  # 排爆物颜色
        target_color = int(task_code[1])     # 反恐靶颜色
        hostage_shape = int(task_code[2])    # 救援目标形状

        # 执行任务序列
        task_steps = [
            ("排爆任务", self.complete_explosive_task, explosive_color),
            ("反恐任务", self.complete_anti_terror_task, target_color),
            ("救援任务", self.complete_rescue_task, hostage_shape),
            ("返回基地", self.return_to_base, None)
        ]

        # 执行任务
        for name, task_func, arg in task_steps:
            print(f"=== 开始{name} ===")
            start_time = time.ticks_ms()

            try:
                success = task_func(arg) if arg is not None else task_func()
            except Exception as e:
                print(f"任务执行异常: {e}")
                success = False

            cost_time = time.ticks_diff(time.ticks_ms(), start_time) / 1000
            status = "成功" if success else "失败"
            print(f"{name} {status}, 耗时: {cost_time:.2f}秒")

            if not success:
                print(f"{name}失败，终止任务")
                break

        print("=== 任务完成 ===")

    def cleanup(self):
        """清理资源"""
        print("清理资源...")
        try:
            if self.uart3:
                self.uart3.deinit()
        except Exception as e:
            print(f"关闭串口3错误: {e}")

        if self.sensor:
            self.sensor.stop()
        Display.deinit()
        MediaManager.deinit()
        gc.collect()
        print("资源清理完成")

# 主程序
def main():
    print("反恐排爆救援机器人启动")

    mover = None
    try:
        # 初始化运动控制系统
        mover = MoveControl(uart_id=UART.UART2, baudrate=115200)

        # 执行完整任务
        mover.run_full_mission()

    except Exception as e:
        import sys
        sys.print_exception(e)
        print(f"发生错误: {e}")

    finally:
        if mover:
            mover.cleanup()
        print("系统关闭")

if __name__ == "__main__":
    main()
