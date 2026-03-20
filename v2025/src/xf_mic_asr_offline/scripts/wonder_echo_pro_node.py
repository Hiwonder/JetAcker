#!/usr/bin/env python3
# encoding: utf-8
# @Author: Aiden
# @Date: 2024/11/18
import os
import time
import rclpy
import binascii
import threading
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from speech import awake
from speech import speech

zh_asr_dict = {
    "aa550300fb": '唤醒成功(wake-up-success)',  
    "aa550200fb": '休眠(Sleep)',                  
    "aa550001fb": '拔个萝卜',
    "aa550002fb": '拿给我',
    "aa550003fb": '开启颜色识别',
    "aa550004fb": '关闭颜色识别',
    "aa550005fb": '开启颜色分拣',
    "aa550006fb": '关闭颜色分拣',
    "aa550007fb": '追踪红色',
    "aa550008fb": '追踪绿色',
    "aa550009fb": '追踪蓝色',
    "aa55000afb": '停止追踪',
    "aa55000bfb": '夹取红色',
    "aa55000cfb": '夹取绿色',
    "aa55000dfb": '夹取蓝色',
    "aa55000efb": '夹取橙色',
    "aa55000ffb": '夹取紫色',
    "aa550010fb": '开启夹取',
    "aa550011fb": '关闭夹取',
    "aa550012fb": '开启垃圾分类',
    "aa550013fb": '关闭垃圾分类',
    "aa550014fb": '前进',
    "aa550015fb": '后退',
    "aa550016fb": '左转',
    "aa550017fb": '右转',
    "aa550018fb": '停下',
    "aa550019fb": '漂移',
    "aa55001afb": '过来',
    "aa55001bfb": "去'A'点",
    "aa55001cfb": "去'B'点",
    "aa55001dfb": "去'C'点",
    "aa55001efb": '回原点',
    "aa55001ffb": '导航搬运',
}

en_asr_dict = {
    "aa550300fb": '唤醒成功(wake-up-success)',   # HELLO-HI-WONDER 唤醒词
    "aa550200fb": '休眠(Sleep)',
    "aa550001fb": 'pick a carrot',               # PICK-A-CARROT
    "aa550002fb": 'pass me please',              # PASS-ME-PLEASE
    "aa550003fb": 'start color recognition',     # START-COLOR-RECOGNITION
    "aa550004fb": 'stop color recognition',      # STOP-COLOR-RECOGNITIO
    "aa550005fb": 'start color sorting',          # START-COLOR-SORTING
    "aa550006fb": 'stop color sorting',          # STOP-COLOR-SORTING
    "aa550007fb": 'track red object',            # TRACK-RED-OBJECT
    "aa550008fb": 'track green object',          # TRACK-GREEN-OBJECT
    "aa550009fb": 'track blue object',           # TRACK-BLUE-OBJECT
    "aa55000afb": 'stop tracking',               # STOP-TRACKING
    "aa55000bfb": 'gripping red',                # GRIPPING-RED
    "aa55000cfb": 'gripping green',              # GRIPPING-GREEN
    "aa55000dfb": 'gripping blue',               # GRIPPING-BLUE
    "aa55000efb": 'gripping the sphere',        # GRIPPING-THE-SPHERE
    "aa55000ffb": 'gripping the cylinder',       # GRIPPING-THE-CYLINDER
    "aa550010fb": 'gripping the cuboid',        # GRIPPING-THE-CUBOID
    "aa550011fb": 'stop gripping',               # STOP-GRIPPING
    "aa550012fb": 'sort waste',                  # SORT-WASTE
    "aa550013fb": 'stop sort waste',              # STOP-SORT-WASTE
    "aa550014fb": 'go forward',                  # GO-FORWARD
    "aa550015fb": 'go backward',                 # GO-BACKWARD
    "aa550016fb": 'turn left',                   # TURN-LEFT
    "aa550017fb": 'turn right',                  # TURN-RIGHT
    "aa550018fb": 'stop',                        # stop
    "aa550019fb": 'drift',                       # drift
    "aa55001afb": 'come here',                   # COME-HERE
    "aa55001bfb": 'go to A point',               # GO-TO-A-POINT
    "aa55001cfb": 'go to B point',               # GO-TO-B-POINT
    "aa55001dfb": 'go to C point',               # GO-TO-C-POINT
    "aa55001efb": 'go back to the start',        # GO-BACK-TO-THE-START
    "aa55001ffb": 'navigate and transport',     # NAVIGATE-AND-TRANSPORT
}

class ASRNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name)

        self.running = True

        # 声明参数
        self.declare_parameter('port', '/dev/ring_mic')
        port = self.get_parameter('port').value
        self.kws = awake.WonderEchoPro(port) 
        self.language = os.environ['ASR_LANGUAGE']
        self.asr_pub = self.create_publisher(String, '~/voice_words', 1)
        threading.Thread(target=self.pub_callback, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        return response

    def pub_callback(self):
        while self.running:
            self.kws.start()
            result = self.kws.detect()
            result = binascii.hexlify(result).decode('utf-8')
            # print(result)
            if result:
                asr_msg = String()
                asr_result = result
                if self.language == 'Chinese':
                    if result in zh_asr_dict:
                        asr_result = zh_asr_dict[result]
                else:
                    if result in en_asr_dict:
                        asr_result = en_asr_dict[result]
                asr_msg.data = asr_result
                self.asr_pub.publish(asr_msg)
            else:
                time.sleep(0.02)
        rclpy.shutdown()

def main():
    node = ASRNode('asr_node')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('shutdown')
    finally:
        rclpy.shutdown() 

if __name__ == "__main__":
    main()
