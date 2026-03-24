#!/usr/bin/env python3
# encoding: utf-8
# @data:2023/07/13
# @author:aiden
# 绕障碍
import time
import rospy
import signal
from ainex_sdk import pid, misc, common
from ainex_kinematics.gait_manager import GaitManager
from ainex_example.color_common import Common
from ainex_interfaces.srv import SetString
from ainex_interfaces.msg import ObjectsInfo, ColorDetect, ROI


class ObstacleNode(Common):
    # 按顺序检测三个roi，如果检测到黑线立刻跳出
    # y_min, y_max, x_min, x_max分别表示占图像的比例, 即实际大小为y_min*height
    line_roi = [(4 / 12, 6 / 12, 0, 1 ),
                (7 / 12, 9 / 12, 0, 1 ),
                (10 / 12, 12 / 12, 0, 1 )
                ]

    column_roi = [0, 4 / 5, 0, 1]
    hurdles_roi = [1 / 5, 1, 0, 1]
    ball_roi = [0, 1, 0, 1]
    # 所需动作的名称
    hurdles_action_name = 'hurdles'
    climb_stairs_action_name = 'climb_stairs_competition_2'
    descend_stairs_action_name = 'descend_stairs'
    back = 'go_back'
    go = 'forward_step'

    # 图像处理时缩放到这个分辨率， 不建议修改
    image_process_size = [160, 120]

    def __init__(self, name):
        rospy.init_node(name)
        self.name = name
        self.current_color_1 = None
        self.current_color_2 = None
        self.current_color_3 = None
        self.gait_manager = GaitManager()
        self.go_gait_param = self.gait_manager.get_gait_param()
        self.go_gait_param['body_height'] = 0.018
        self.go_gait_param['step_height'] = 0.018
        self.go_gait_param['hip_pitch_offset'] = 15
        self.go_gait_param['z_swap_amplitude'] = 0.005
        self.go_gait_param['init_roll_offset'] = 0
        self.go_gait_param['init_y_offset'] = 0
        self.go_dsp = [250, 0.2, 0.02]
        self.go_arm_swap = 32
        self.count = 0
        self.line_data = None
        self.column_data = None
        self.turn = 7.95
        self.running = True
        self.current_state = "look"
        self.init_column = {}
        self.state = {
            'look': [[500, 500], ['red', self.column_roi, self.image_process_size, self.set_column_color], False],
            'walk': [[500, 342], ['white', self.line_roi, self.image_process_size, self.set_visual_patrol_color],
                     False],
            'red': [[500, 320], ['red', self.column_roi, self.image_process_size, self.set_column_color], False],
            'yellow': [[500, 320], ['yellow', self.column_roi, self.image_process_size, self.set_column_color], False],
            'blue': [[500, 320], ['blue', self.column_roi, self.image_process_size, self.set_column_color], False],
            }
        self.head_pan_init = 500  # 左右舵机的初始值
        self.head_tilt_init = 500  # 上下舵机的初始值
        super().__init__(name, self.head_pan_init, self.head_tilt_init)

        self.calib_config = common.get_yaml_data('/home/ubuntu/ros_ws/src/ainex_example/config/calib.yaml')

        signal.signal(signal.SIGINT, self.shutdown)

        # 订阅颜色识别结果
        rospy.Subscriber('/object/pixel_coords', ObjectsInfo, self.get_color_callback)
        self.motion_manager.run_action('walk_ready')
        
        self.state_init_look(self.current_state)
        if rospy.get_param('~start', True):
            # 通知颜色识别准备，此时只显示摄像头原画
            self.enter_func(None)
            self.start_srv_callback(None)
            common.loginfo('start ombination')

    def shutdown(self, signum, frame):
        self.running = False
        common.loginfo('%s shutdown' % self.name)

    def set_visual_patrol_color(self, color, roi, image_process_size):
        # 设置巡线颜色
        line_param = ColorDetect()
        line_param.color_name = color
        line_param.use_name = True
        line_param.detect_type = 'line'
        line_param.image_process_size = image_process_size
        line_param.line_roi.up.y_min = int(roi[0][0] * image_process_size[1])
        line_param.line_roi.up.y_max = int(roi[0][1] * image_process_size[1])
        line_param.line_roi.up.x_min = int(roi[0][2] * image_process_size[0])
        line_param.line_roi.up.x_max = int(roi[0][3] * image_process_size[0])

        line_param.line_roi.center.y_min = int(roi[1][0] * image_process_size[1])
        line_param.line_roi.center.y_max = int(roi[1][1] * image_process_size[1])
        line_param.line_roi.center.x_min = int(roi[1][2] * image_process_size[0])
        line_param.line_roi.center.x_max = int(roi[1][3] * image_process_size[0])

        line_param.line_roi.down.y_min = int(roi[2][0] * image_process_size[1])
        line_param.line_roi.down.y_max = int(roi[2][1] * image_process_size[1])
        line_param.line_roi.down.x_min = int(roi[2][2] * image_process_size[0])
        line_param.line_roi.down.x_max = int(roi[2][3] * image_process_size[0])

        line_param.min_area = 1
        line_param.max_area = image_process_size[0] * image_process_size[1]

        return line_param

    def set_column_color(self, color, roi, image_process_size):
        # 设置柱子标志颜色
        stairs_param = ColorDetect()
        stairs_param.color_name = color
        stairs_param.detect_type = 'side'
        stairs_param.use_name = True
        stairs_param.image_process_size = image_process_size
        stairs_param.roi.y_min = int(roi[0] * image_process_size[1])
        stairs_param.roi.y_max = int(roi[1] * image_process_size[1])
        stairs_param.roi.x_min = int(roi[2] * image_process_size[0])
        stairs_param.roi.x_max = int(roi[3] * image_process_size[0])
        stairs_param.min_area = 10 * 10
        stairs_param.max_area = image_process_size[0] * image_process_size[1]

        return stairs_param

    def get_color_callback(self, msg):
        # 获取颜色识别结果
        self.line_data = None
        self.column_data = None
        for color in msg.data:
            if color.type == 'line':
                self.line_data = color
            if color.type == 'side':
                self.column_data = color
            if self.current_state == 'look':
                if color.type == 'side':
                    # self.init_column[color.label] = [color.x, color.y]
                    self.current_color_1 = color.label  
                if self.current_color_1 is not None:
                    self.current_state = 'walk'
            if self.current_state == 'walk':     
                if color.type == 'side':   
                    if color.label != self.current_color_1 and self.current_color_2 is None:
                        self.current_color_2 = color.label
                    if self.current_color_2 is not None and self.current_color_3 is None:
                        if self.current_color_1 == 'red' and self.current_color_2 == 'yellow':
                            self.current_color_3 = 'blue'
                        if self.current_color_1 == 'red' and self.current_color_2 == 'blue':
                            self.current_color_3 = 'yellow'
                        if self.current_color_1 == 'yellow' and self.current_color_2 == 'blue':
                            self.current_color_3 = 'red'
                        if self.current_color_1 == 'yellow' and self.current_color_2 == 'red':
                            self.current_color_3 = 'blue'
                        if self.current_color_1 == 'blue' and self.current_color_2 == 'yellow':
                            self.current_color_3 = 'red'
                        if self.current_color_1 == 'blue' and self.current_color_2 == 'red':
                            self.current_color_3 = 'yellow' 
            self.current_state = 'walk'

    def state_init_look(self, current_state):
        # 不同阶段的初始化
        if self.state[current_state][2] == False:
            self.state[current_state][2] = True
            self.init_action(self.state[current_state][0][0], self.state[current_state][0][1])  # 头部姿态
            param2 = self.state['red'][1][3](self.state['red'][1][0], self.state['red'][1][1], self.state['red'][1][2])
            param3 = self.state['yellow'][1][3](self.state['yellow'][1][0], self.state['yellow'][1][1],
                                                self.state['yellow'][1][2])
            param4 = self.state['blue'][1][3](self.state['blue'][1][0], self.state['blue'][1][1],
                                              self.state['blue'][1][2])
            self.detect_pub.publish([param2, param3, param4])  # 颜色检测设置
            common.loginfo(current_state + ' init')

    def state_init_walk(self, current_state):
        # 不同阶段的初始化
        if self.state[current_state][2] == False:
            self.state[current_state][2] = True
            self.init_action(self.state[current_state][0][0], self.state[current_state][0][1])  # 头部姿态
            param1 = self.state[current_state][1][3](self.state[current_state][1][0], self.state[current_state][1][1],
                                                     self.state[current_state][1][2])
            param2 = self.state['red'][1][3](self.state['red'][1][0], self.state['red'][1][1], self.state['red'][1][2])
            param3 = self.state['yellow'][1][3](self.state['yellow'][1][0], self.state['yellow'][1][1],
                                                self.state['yellow'][1][2])
            param4 = self.state['blue'][1][3](self.state['blue'][1][0], self.state['blue'][1][1],
                                              self.state['blue'][1][2])
            self.detect_pub.publish([param1, param2, param3, param4])  # 颜色检测设置
            common.loginfo(current_state + ' init')

    # 主循环函数
    def run(self):
        end_color = True
        while self.running:
            if self.start:
                # 如果有识别结果,巡线控制
                column_data = self.column_data
                line_data = self.line_data
                # print(self.current_color_1, self.current_color_2, self.current_color_3)
                if self.current_state == 'walk':
                    # if end_color is None and column_data.label =='red':
                        # self.gait_manager.set_step(self.go_dsp, 0.023, 0, 0, self.go_gait_param, arm_swap=self.go_arm_swap, step_num=0)
                        # print('5')                         
                    if column_data is not None:
                        if self.current_color_1 == column_data.label or self.current_color_3 == column_data.label:
                            self.gait_manager.set_step(self.go_dsp, 0.021, 0, self.turn, self.go_gait_param, arm_swap=self.go_arm_swap, step_num=0)
                            print('1')
                            if column_data.label == self.current_color_3:
                                end_color = False
                        elif self.current_color_2 == column_data.label:
                            self.gait_manager.set_step(self.go_dsp, 0.021, 0, -self.turn, self.go_gait_param, arm_swap=self.go_arm_swap, step_num=0)
                            print('2')
                    elif line_data is not None:
                        if 67 < line_data.x < 360 or line_data.x < 180 and 80 > line_data.angle > 40:
                            yaw = -8.35
                            x = 0.018
                            print('right')
                        elif 545 > line_data.x > 360 or line_data.x> 640 and line_data.angle < 40:
                            yaw = 9.15
                            x = 0.015
                            print('left')
                        else:
                            print('go')
                            yaw = 0
                            x = 0.023
                        print(line_data.x, line_data.angle)
                        self.gait_manager.set_step(self.go_dsp, x, 0, yaw, self.go_gait_param, arm_swap=self.go_arm_swap, step_num=0)
                    elif line_data is None and column_data is None:
                        self.gait_manager.set_step(self.go_dsp, 0.023, 0, 0, self.go_gait_param, arm_swap=self.go_arm_swap, step_num=0)
                        print('3')
                time.sleep(0.01)
                if self.current_state == 'walk':
                    self.state_init_walk(self.current_state)
            else:
                time.sleep(0.01)
            # if line_data is not None:

        # 退出前动作
        self.stop_srv_callback(None)
        rospy.signal_shutdown('shutdown')

if __name__ == "__main__":
    ObstacleNode('obstacle').run()
