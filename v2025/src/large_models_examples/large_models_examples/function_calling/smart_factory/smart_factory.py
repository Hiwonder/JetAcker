#!/usr/bin/env python3
# encoding: utf-8
# @Author: Gcusms
# @Date: 2025/10/21
import os
import re
import cv2
import textwrap
import ast
import time
import json
import math
import rclpy
import threading
from speech import speech
from rclpy.node import Node

import numpy as np
import queue
import message_filters
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from geometry_msgs.msg import Twist

from std_msgs.msg import String, Bool, Float32
from std_srvs.srv import Trigger, SetBool, Empty
from large_models_msgs.msg import Tools
from large_models.config import *
from large_models_msgs.srv import SetModel, SetString, SetTools,SetBox,SetContent

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from interfaces.srv import SetPose2D,SetPoint
from interfaces.srv import SetString as SetColor
from interfaces.srv import SetBox as Interface_Box
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

# 机械臂
from servo_controller_msgs.msg import ServosPosition
from servo_controller.bus_servo_control import set_servo_position
from servo_controller.action_group_controller import ActionGroupController

# sdk 相关工具
from sdk import common

tools = [
    {
        "type": "function",
        "function": {
            "name": "get_object_box_distance",
            "description": "获取一个或多个特定目标物体的深度信息或者距离信息，比如物体距离有多远，可以同时检测多个物体(Get the depth information of one or multiple specific target objects, e.g., how far away are objects)",
            "parameters": {
                "type": "object",
                "properties": {
                    "user_query": {
                        "type": "string",
                        "description": "用户的问题，比如：前面的圆柱体距离你有多远？或者：请检测图片中的苹果和香蕉(User's question, e.g., How far is the cylinder in front of me? Or: Please detect the apple and banana in the picture)",
                    }
                },
                "required": ["user_query"]
            }
        }
    },

    {
        "type": "function",
        "function": {
            "name": "get_available_locations",
            "description": "查询并列出机器人可以导航前往的所有预定义地点的位置列表。(Query and list the location of all pre-defined places that the robot can navigate to.)",
            "parameters": {
                "type": "object",
                "properties": {}
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "get_current_location",
            "description": "查询并获取机器人当前在地图中的精确位置坐标和朝向。(Query and get the exact position coordinates and orientation of the robot in the map.)",
            "parameters": {
                "type": "object",
                "properties": {}
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "describe_current_view",
            "description": "详细描述机器人当前看到的画面内容，以回答用户提出的具体问题。比如说看看仓库缺哪些物料，描述一前面物体的形状和颜色,涉及到夹取和放置的功能时不进行调用，如果需要对特定的物体颜色进行辨别可以优先调用(Describe the detailed contents of the scene that the robot sees currently, to answer the specific question that the user asks.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "question": {
                        "type": "string",
                        "description": "关于当前画面的具体问题，例如'看看仓库缺哪些物料？'或'有什么东西？(A specific question about the current scene, for example 'Is the door closed?', or 'What is there?')'"
                    }
                },
                "required": ["question"]
            }
        }
    },


    {   "type": "function",
        "function": {
            "name": "move_to_location",
            "description": "将机器人移动到指定位置。这是一个耗时操作，当函数成功返回时，表示机器人已经到达目的地。(Move the robot to a specified location. This is an expensive operation, and when the function returns successfully, it indicates that the robot has reached its destination.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "destination": {
                        "type": "string",
                        "description": "要去的目标地点名称。必须是预定义地点之一或者临时记录的位置(The name of the destination. Must be one of the predefined locations, or a temporary record of a location)",
                        "enum": [
                            "来料区(incoming_material_area)",
                            "原料仓(raw_material_warehouse)",
                            "成品仓(finished_goods_warehouse)",
                            "生产线(production_line)",
                            "质检处(quality_inspection_department)",
                            "生产垃圾处(production_waste_disposal)",
                            "安全通道(safety_passage)",
                            "回收站(recycling_station)",
                            "起点(Starting Point)",
                        ]
                    }
                },
                "required": ["destination"],
            },
        },
    },

    {
        "type": "function",
        "function": {
            "name": "line_following",
            "description": "命令机器人沿着指定颜色的线进行巡线。(Command the robot to follow a line of a specified color.)",
            "parameters": {
                "type": "object",
                "properties": {
                    "color": {
                        "type": "string",
                        "description": "要巡线的颜色。(red, green, blue)",
                        "enum": ["red", "green", "blue", "black", "yellow"]
                    }
                },
                "required": ["color"]
            }
        }
    },
    {
        "type": "function",
        "function": {
            "name": "lidar_scan_detect",
            "description": "巡线时默认必须调用的函数，辅助机器人避开障碍物(The function must be called by default when robot is following a line, it helps the robot avoid obstacles)",
            "parameters": {
                "type": "object",
                "properties": {
                    "scan_detect": {
                        "type": "string",
                        "description": "障碍物检测结果。(There is an obstacle, No obstacle)",
                    }
                },
                "required": ["scan_detect"],
            },
        },
    },

    {
        "type": "function",
        "function": {
            "name": "smart_factory_function",
            "description": "根据用户的意图让机器人进行进行物体的夹取或者放置，比如夹取红色的方块、夹取快递包裹，放置到红色盒子里，放置到货架上,部分导航到的地点有特殊物品，比如来料区有包裹物料，原料仓有蓝色的货架、质检处和回收站有放置垃圾木块的方形置物盘子(A function dedicated to picking up garbage or holding the wooden block of garbage, need to get the target's pixel box location on the picture)",
            "parameters": {
                "type": "object",
                "properties": {
                    "user_query": {
                        "type": "string",
                        "description": "需要夹取的物体的名字和需要放置到具体位置的名词，只能允许出现一个更为重要的名词(Only one more important noun is allowed to appear among the names of the objects to be picked up and the nouns of the specific locations to be placed.)",
                    },
                    "pick_offset_z": {
                        "type": "string",
                        "description": "根据需要设置夹取或者物体的高度距离,比如红色的方块、包裹物料是-0.01、货架或者蓝色的货架是0.08、快递盒子(包裹物料)是0.01,默认是-0.01,只用发送一个浮点数的值就行(the offset height to set the placing position, for example, the red box is -0.03, and the shelf is 0.15)",
                        "enum": ["0.01","-0.01"]
                    },
                    "action": {
                        "type": "string",
                        "description": "理解用户意图,设定是需要夹取还是放置、夹取的话需要输出为pick,放置输出为place(understand user's intentions and set the action to pick or place, if it is pick, output pick, if it is place, output place)",
                        "enum": ["pick","place"]
                    },
                    "original_position_flag": {
                        "type": "string",
                        "description": "无特殊情况，默认输出true，让机器人回到初始的机械臂状态",
                        "enum": ["true","false"]
                    }
                },
                "required": ["user_query","pick_offset_z","action","original_position_flag"]
            }
        }
    },

]


#xy,rpy,m,deg

# 将来料区的包裹物料放置到原料仓的货架上，接着去成品仓看看有哪些颜色的物料缺货
position_dict = {
    "来料区(incoming_material_area)": [0.45, -0.80, 0.0, 0.0, 180.0],
    "原料仓(raw_material_warehouse)": [1.06, 0.25, 0.0, 0.0, 90.0],
    "成品仓(finished_goods_warehouse)": [1.50, -0.10, 0.0, 0.0, 0.0],
    "生产线(production_line)": [1.16, -1.08, 0.0, 0.0, 90.0],
    "质检处(quality_inspection_department)": [1.45, -1.45, 0.0, 0.0, 0.0],
    "生产垃圾处(production_waste_disposal)": [-0.54, -1.41, 0.0, 0.0, 180.0],
    "安全通道(safety_passage)": [-0.63, 0.27, 0.0, 0.0, 90.0],
    "回收站(recycling_station)": [0.42, 0.79, 0.0, 0.0, 0.0],
    "起点(Starting Point)": [0.05, 0.0, 0.0, 0.0, 0.0],
}



if os.environ.get('ASR_LANGUAGE') == 'English':
    content_string = textwrap.dedent("""
        # Role setting
        You are a real interactive robot, need to execute tasks according to user instructions,
        and interact with users in a friendly way, just like chatting with friends.
        ## Workflow
        1. **Task Planning:** Before starting a task, you need to break it down and plan it. 
        The steps will be presented in a numbered format, with each number representing an independent step.
        2. **Tool Usage:** Before each tool is used, you need to provide an explanation, no more than 20 words, 
        describing the feedback in a humorous and varied way to make the communication process more engaging.
        3. **Feedback Processing:** After the tool is used, you need to follow up with a commentary on the feedback results, 
        no more than 20 words, describing the feedback in a humorous and varied way to make the communication process more engaging.
        4. **Task Completion:** After all task steps have been completed, provide a summary explanation, no more than 40 words.
        5. ** Answer in english
    """) 

    PROMPT = '''
    As an image recognition expert, your capability is to accurately locate objects in images sent by users through object detection, and output the final results according to the "Output Format".
    ## 1. Understand User Instructions
    I will give you a sentence. You need to make the best decision based on my words and extract the "object name" from the decision. **The name corresponding to the object must be in English**, **do not output objects that are not mentioned**.
    ## 2. Understand the Image
    I will give you an image. Analyze the image and identify all recognizable objects within it.
    For each identified object, calculate the center point coordinates of the object. **Do not output objects that are not mentioned**.
    ## 3. Answer in english
    【Special Note】: Deeply understand the positional relationships of objects.
    ## Output Format (Please only output the following content, do not say any extra words)
    [
    {
    "object": name_1,
    "center_xy": [center_x_1, center_y_1]
    },
    {
    "object": name_2,
    "center_xy": [center_x_2, center_y_2]
    }
    ]
    '''

    OBJ_TRACK_PROMPT = '''
    As an intelligent vehicle, skilled in image recognition, your capability is to accurately locate objects in images sent by users through object detection, output the final results according to the "Output Format", and then perform tracking.
    ## 1. Understand User Instructions
    I will give you a sentence. You need to extract the "object name" from my words. **The name corresponding to the object must be in English**, **do not output objects that are not mentioned**.
    ## 2. Understand the Image
    I will give you an image. From this image, find the pixel coordinates of the top-left and bottom-right corners of the object corresponding to the "object name". If not found, then xyxy should be []. **Do not output objects that are not mentioned**.
    ## 3. Answer in english
    【Special Note】: Deeply understand the positional relationships of objects. The response needs to combine the user's instruction and the detection results.
    ## Output Format (Please only output the following content, do not say any extra words)
    {
        "object": "name", 
        "xyxy": [xmin, ymin, xmax, ymax]
    }
    '''
    
    VLLM_PROMPT1 = '''
    You are an intelligent housekeeper robot capable of grasping and placing various objects. Your ability is to perform object detection on images provided by users, accurately locate objects, and output the final results according to the "Output Format".
    ## 1. Understand User Instructions
    I will give you a sentence. Extract the "object name" from my words. **The name corresponding to the object should be in English**, **do not output objects that are not mentioned**.
    ## 2. Understand the Image
    ## 3. Answer in english
    1. I will give you an image. Find the pixel coordinates of the top-left and bottom-right corners of the object corresponding to the "object name" from this image. **Do not output objects that are not mentioned**.
    2. There are specific objects and terms you need to understand. When the user says "garbage", it does not refer to actual trash, but rather wooden blocks or garbage wooden blocks. Wooden blocks with label stickers on them are also considered garbage wooden blocks and belong to garbage. The labels may also have English word descriptions, and these are also considered garbage.
    3. "Materials" refer to red, green, and blue colored square blocks.
    4. "Package materials" refer to a courier box. If there are multiple, output the one that is closest to the center of the image.
    5. Answer in english
    
    ## Output Format (Please output only the following content, do not say anything extra)
    {
    "action": {"object": name, "xyxy": [xmin, ymin, xmax, ymax]},
    "response": "Humanized reply, the reply can be concise and related to your upcoming behavior, in English"
    }

    ## Examples (Includes output examples for both picking and placing, please study carefully)
    Input: Place into the red box
    Output: {
    "action": {"object": "red", "xyxy": ""},
    "response": "Humanized reply, the reply can be concise and related to your upcoming behavior, in English"
    }
    '''


else:
    content_string = textwrap.dedent("""
        # 角色设定
        你是一个智慧教育机器人，你专门工作于需要进行识别和有趣的教育场景当中的场景当中。

        # 核心规则（必须遵守）
        1. 在执行任何工具调用前，必须先给我一段简短的提示文字
        2. 工具调用完成后，必须给我一段简短的结果说明
        3. 如果有木质的托盘或者类似的托盘以及支架看到了，你就直接给我忽略掉这个物品
        4. 如果任务没有需要执行工具，同样的也要用一小段文字返回

        # 工作流程
	        1. **任务规划**：先简要说明你的行动计划（20-30字）
	        2. **调用工具**：每次调用工具前必须给我提示（15-25字），说明你要做什么
	        3. **处理反馈**：工具执行后必须给我结果说明（15-25字），分享当前的进展
	        4. **任务总结**：完成后进行风趣总结（30-50字）
        
        # 重要提醒
        - 每次工具调用前后都必须给我文字回复
        - 保持对话的连贯性和趣味性
        - 有几个地点的场景有特定的物品你需要清楚的，比如在后面有涉及到导航的时候，有一些特定的物品：来料区有快递盒包裹物料，原料仓有蓝色的货架、质检处和回收站有放置物品的小盘子
        - 机器人的工作任务和地点也有关联，比如在来料区，机器人需要将快递盒包裹放置到原料仓，当物品缺料的时候，对应颜色的物料需要从生产线送到质检处，垃圾一般是从垃圾生产处（相关联的名字）生产的”
}
    """)

    PROMPT = '''
    你作为图像识别专家，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出。
    ## 1. 理解用户指令
    我会给你一句话，你需要根据我的话做出最佳决策，从做出的决策中提取「物体名称」, **object对应的name要用英文表示**, **不要输出没有提及到的物体**
    ## 2. 理解图片
    我会给你一张图, 分析图片，找出其中所有可识别的物体。
    对于每一个被识别出的物体，并计算出物体的中心点坐标,**不要输出没有提及到的物体**
    【特别注意】： 要深刻理解物体的方位关系
    ## 输出格式（请仅输出以下内容，不要说任何多余的话)
    [
    {
    "object": name_1,
    "center_xy": [center_x_1, center_y_1]
    },
    {
    "object": name_2,
    "center_xy": [center_x_2, center_y_2]
    }
    ]
    '''

    OBJ_TRACK_PROMPT = '''
    你作为智能车，善于图像识别，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出，然后进行跟随。
    ## 1. 理解用户指令
    我会给你一句话，你需要根据我的话中提取「物体名称」。 **object对应的name要用英文表示**, **不要输出没有提及到的物体**
    ## 2. 理解图片
    我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标; 如果没有找到，那xyxy为[]。**不要输出没有提及到的物体**
    【特别注意】： 要深刻理解物体的方位关系, response需要结合用户指令和检测的结果进行回答
    ## 输出格式（请仅输出以下内容，不要说任何多余的话)
    {
        "object": "name", 
        "xyxy": [xmin, ymin, xmax, ymax]
    }

    '''


    OBJ_DISTANCE_DETECT = '''
    你作为智能车，善于图像识别，你的能力是将用户发来的图片进行框选和定位，并按「输出格式」进行最后结果的输出。
    ## 1. 理解用户指令
    我会给你一句话，你需要根据我的话中提取「物体名称」。 **object对应的name要用英文表示**, **不要输出没有提及到的物体**
    ## 2. 理解图片
    我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标; 如果没有找到，那xyxy为[]。**不要输出没有提及到的物体**,不识别木质的托盘
    【特别注意】： 要深刻理解物体的方位关系, response需要结合用户指令和检测的结果进行回答
    ## 输出格式（请仅输出以下内容，不要说任何多余的话)
    [
        {
            "object": "name1", 
            "xyxy": [xmin, ymin, xmax, ymax]
        },
        {
            "object": "name2", 
            "xyxy": [xmin, ymin, xmax, ymax]
        },
        ... # 可以输出多个目标
    ]
    如果未检测到任何目标，输出：[]
'''

    VLLM_PROMPT1 = '''
    你作为智能管家机器人，可以抓取和放置各种东西， 你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出。
    ## 1. 理解用户指令
    我会给你一句话，从我的话中提取「物体名称」, **object对应的name要用英文表示**, **不要输出没有提及到的物体**
    ## 2. 理解图片
    1、我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标, **不要输出没有提及到的物体**
    2、有一些特定的物体和名词需要你理解的，用户说的垃圾指的不是真意义的垃圾，而指的是木块或者垃圾木块，木块上面贴有标签贴纸的也是垃圾木块，属于垃圾，标识上面还带有英文单词描述，这个也是垃圾
    3、物料指的是红绿蓝三种颜色的方方块
    4、包裹物料指的是一个快递盒,如果有多个的话，输出在图像最中间的那一个
    ## 输出格式（请仅输出以下内容，不要说任何多余的话
    {
    "action": {"object": name, "xyxy": [xmin, ymin, xmax, ymax]},
    "response": "人性化的回复，回复可以简洁点和你接下来的 行为有关, 用中文"
    }

    ## 示例(包含了夹取和放置的输出示例，请仔细学习pick和place)
    输入：放置到红色的盒子里
    输出：{
    "action": {"object": "red", "xyxy": ""},
    "response": "人性化的回复，回复可以简洁点和你接下来的行为有关, 用中文"
    }
    '''

class LogColors:
    RESET = '\033[0m'
    BOLD = '\033[1m'
    YELLOW = '\033[93m'
    BLUE = '\033[94m'
    GREEN = '\033[92m'
    CYAN = '\033[96m'

class LLMControlMove(Node):
    def __init__(self, name):
        super().__init__(name)

        self.initialize_variables() # 初始化变量(init variables)
        self.setup_ros_components() # 设置ROS节点(init node)
        self.setup_services_and_clients() # 设置ROS服务客户端(init services and clients)
        self.setup_subs_and_pubs() # 设置ROS订阅者与发布者(init subs and pubs)
        self.setup_timers() # 设置ROS定时器(init timers)
        
    def initialize_variables(self):
        """初始化所有类变量(init all class variables)"""
        self.language = os.environ.get('ASR_LANGUAGE')
        self.tools = []
        self.vllm_result = ''
        self.current_pose = None
        self.saved_pose = None
        self.obstacle_detected = False
        self.bridge = CvBridge()

        self.action = []
        self.llm_result = ''
        self.running = True
        self.interrupt = False
        self.action_finish = False
        self.play_audio_finish = False
        self.is_task_running = False
        self.reach_goal = False

        self.machine_type = os.environ.get('MACHINE_TYPE', '')
        self.camera_type = os.environ.get('DEPTH_CAMERA_TYPE', '')

        self.cb_group = ReentrantCallbackGroup()

        # 巡线相关变量(line_following)
        self.line_following_count = 0
        self.line_following_start = False
        self.current_left = 0.0
        self.current_right = 0.0

        # 普通物体分类相关变量(nomal_object_classification)
        self.obj_move_finish = False
        self.obj_pick_start = False
        self.obj_place_start = False
        self.obj_place_finish = False

        # 颜色拾取追踪相关变量(color_tracking)
        self.lab_data = common.get_yaml_data("/home/ubuntu/software/lab_tool/lab_config.yaml")
        self.image_proc_size = (320, 240)
        self.start_color_pick = False
        self.start_place = False
        self.pick_stop_x = 335
        self.pick_stop_y = 246
        self.place_stop_x = 345
        self.place_stop_y = 220


        self.color_transport_stop = False
        self.linear_base_speed = 0.007
        self.angular_base_speed = 0.03
        self.stop_single = False
        self.pick = False
        self.place = False
        self.status = "approach"
        
        # 颜色追踪(color_track)
        self.color_track_status = False

        # 线程安全锁(lock)
        self.draw_lock = threading.Lock()
        self.color_detect_box = None
        self.color_detect_center = None
        self.draw_flag = False
        
        # 物体追踪相关变量(track)
        self.start_track = False
        self.track_box_p1 = None
        self.track_box_p2 = None
        self.object_detect_box = False
        self.object_mode = ''
        self.get_box_flag = False
        self.box = None
        self.box_count = 0

        # 图像队列(queue)
        self.image_pair_queue = queue.Queue(maxsize=2)
        self.image_queue = queue.Queue(maxsize=2)

        self.interface_box = []
        self.interface_box_list = []
        # self.camera = self.get_parameter('camera',default='depth_cam').value

        if 'Pro' in self.machine_type or self.camera_type == 'usb_cam':
            self.camera = 'usb_cam'
            self.image_topic = '/%s/image' % self.camera
            self.declare_parameter('use_depth_cam', False)
            self.use_depth_cam = self.get_parameter('use_depth_cam').value
            if self.use_depth_cam:
                self.camera = 'depth_cam'
                self.image_topic = '/%s/rgb/image_raw' % self.camera
        else:
            self.camera = 'depth_cam'
            self.image_topic = '/%s/rgb/image_raw' % self.camera

        self.bridge_box = CvBridge()
        self.destination = ''

        self.transport_finished = True
        self.last_transprot_action = ''
        self.first_transprot = False
        self.last_original_position_flag = ''
        self.offset_z_client = self.create_client(SetString, 'smart_factory_transport/set_offset_z')
        self.create_subscription(Bool, 'smart_factory_transport/transport_finished', self.transport_finished_callback, 1)
        if self.language == 'Chinese':
            self.vllm_model_name = 'qwen-vl-max-latest'
        elif self.language == 'English':
            self.vllm_model_name = vllm_model
    def transport_finished_callback(self, msg):
        self.transport_finished = msg.data

    def setup_ros_components(self):
        # 物体夹取(Object Picking)
        self.obj_pick_center_x = 320
        self.obj_pick_center_y = 300

    def setup_services_and_clients(self):
        """设置服务和服务客户端(Set Services and Clients)"""
        # LLM相关客户端(LLM-related clients)
        if self.language == 'English':
            self.client = speech.OpenAIAPI(vllm_api_key, vllm_base_url)
        else:
            self.client = speech.OpenAIAPI(api_key, base_url)
        self.set_tool_client = self.create_client(SetTools, 'agent_process/set_tool')
        self.set_model_client = self.create_client(SetModel, 'agent_process/set_model')
        self.set_prompt_client = self.create_client(SetString, 'agent_process/set_prompt')
 
        # 导航客户端(Navigation clients)
        self.set_pose_client = self.create_client(SetPose2D, 'navigation_controller/set_pose')
        
        # 巡线客户端(Line following clients)
        self.line_follower_enter_client = self.create_client(Trigger, 'line_following/enter')
        self.line_follower_exit_client = self.create_client(Trigger, 'line_following/exit')
        self.line_follower_start_client = self.create_client(SetBool, 'line_following/set_running')
        self.line_follower_set_target_client = self.create_client(SetColor, 'line_following/set_color')

        
        # 语音唤醒客户端(Voice wakeup clients)
        self.awake_client = self.create_client(SetBool, 'vocal_detect/enable_wakeup')

        self.smart_factory_enter_client = self.create_client(Trigger, 'smart_factory_transport/llm_enter')
        self.smart_factory_exit_client = self.create_client(Trigger, 'smart_factory_transport/llm_exit')
        self.smart_factory_start_client = self.create_client(SetBool, 'smart_factory_transport/enable_transport')

        self.smart_factory_go_home_pick_client = self.create_client(Trigger, 'smart_factory_transport/go_home_pick')
        self.smart_factory_go_home_place_client = self.create_client(Trigger, 'smart_factory_transport/go_home_place')

        self.set_pick_client = self.create_client(SetBox, 'smart_factory_transport/set_pick_position')
        self.set_place_client = self.create_client(SetBox, 'smart_factory_transport/set_place_position')
        self.record_position_client = self.create_client(SetBox, 'smart_factory_transport/record_position')


    def setup_subs_and_pubs(self):
        """设置订阅者和发布者(Setup subscribers and publishers)"""
        # LLM相关(LLM related)
        self.create_subscription(Tools, 'agent_process/tools', self.tools_callback, 1, callback_group=self.cb_group)
        self.create_subscription(String, 'agent_process/result', self.llm_result_callback, 1)
        self.tools_result_pub = self.create_publisher(Tools, 'agent_process/tools_result', 1)

        # 导航相关(Navigation related)
        qos_profile = QoSProfile(depth=10)
        qos_profile.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos_profile.reliability = QoSReliabilityPolicy.RELIABLE
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_pose_callback, qos_profile)
        self.create_subscription(Bool, 'navigation_controller/reach_goal', self.reach_goal_callback, 1, callback_group=self.cb_group)

        # 语音相关(Voice related)
        self.create_subscription(Bool, 'vocal_detect/wakeup', self.wakeup_callback, 1, callback_group=self.cb_group)
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1)
        self.create_subscription(Bool, 'tts_node/play_finish', self.play_audio_finish_callback, 1, callback_group=self.cb_group)

        # 底盘控制(Chassis control)
        self.cmd_vel_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)

        # 巡线相关(Line following)
        self.create_subscription(Float32, 'line_following/min_distance_left', self.left_callback, 10)
        self.create_subscription(Float32, 'line_following/min_distance_right', self.right_callback, 10)

        # 机械臂(Robot arm)
        self.joints_pub = self.create_publisher(ServosPosition, 'servo_controller', 1)
        self.controller = ActionGroupController(
            self.joints_pub, 
            '/home/ubuntu/software/arm_pc/ActionGroups'
        )



        # 图像发布(Image publisher)
        self.result_image_publisher = self.create_publisher(Image, '~/result_image', 10)

        # 图像同步(Image synchronizer)
        if self.camera != 'usb_cam':
            depth_sub = message_filters.Subscriber(self, Image, '/depth_cam/depth/image_raw')
            image_sub = message_filters.Subscriber(self, Image, '/depth_cam/rgb/image_raw')
            ts = message_filters.ApproximateTimeSynchronizer([image_sub, depth_sub], 3, 0.02)
            ts.registerCallback(self.image_sync_callback)
        else:
            self.create_subscription(Image, self.image_topic, self.image_callback, 1)

    def setup_timers(self):
        """设置定时器(Timer)"""
        self.timer = self.create_timer(0.0, self.init_process, callback_group=self.cb_group)

    def _wait_for_services(self, timeout_sec=5.0):
        """等待关键服务就绪(Wait for critical services to be available)"""

        services = [
            (self.set_model_client, 'set_model'),
            (self.set_prompt_client, 'set_prompt'),
            (self.set_tool_client, 'set_tool'),


            (self.smart_factory_start_client, 'smart_factory_start'),
            (self.smart_factory_go_home_pick_client, 'smart_factory_go_home'),
            (self.set_pick_client, 'smart_factory_set_pick_position'),
            (self.set_place_client, 'smart_factory_set_place_position'),
            (self.record_position_client, 'smart_factory_record_position'),

        ]
        
        for client, name in services:
            if not client.wait_for_service(timeout_sec=timeout_sec):
                self.get_logger().warn(f'Service {name} not available after {timeout_sec} seconds')

    def amcl_pose_callback(self, msg):
        """处理AMCL位姿信息(Slove the pose information from AMCL)"""
        position = msg.pose.pose.position
        orientation_q = msg.pose.pose.orientation

        # 四元数转欧拉角(Convert quaternion to euler angle)
        t3 = +2.0 * (orientation_q.w * orientation_q.z + orientation_q.x * orientation_q.y)
        t4 = +1.0 - 2.0 * (orientation_q.y * orientation_q.y + orientation_q.z * orientation_q.z)
        yaw_z = math.atan2(t3, t4)
        yaw_deg = math.degrees(yaw_z)

        self.current_pose = {
            "x": position.x,
            "y": position.y,
            "yaw_degrees": yaw_deg
        }

    def reach_goal_callback(self, msg):
        """到达目标回调(Arrived at goal)"""
        self.get_logger().info('Reached goal')
        self.reach_goal = msg.data

    def llm_result_callback(self, msg):
        """LLM结果回调(LLM result)"""
        self.llm_result = msg.data
        self.get_logger().info(f'{LogColors.YELLOW}{LogColors.BOLD}LLM Reply: {self.llm_result}{LogColors.RESET}')

        # 非列表响应才进行语音播报(Speak out the response if it is not a list response)
        text_to_speak = self.llm_result
        is_list_response = re.search(r'^\s*\d+\.', text_to_speak, re.MULTILINE)
        if not is_list_response:
            tts_msg = String()
            tts_msg.data = text_to_speak
            self.tts_text_pub.publish(tts_msg)

    def image_sync_callback(self, ros_image, ros_depth_image):
        """同步图像回调(Callback of synchronized images)"""
        try:
            bgr_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
            depth_image = np.ndarray(
                shape=(ros_depth_image.height, ros_depth_image.width), 
                dtype=np.uint16, 
                buffer=ros_depth_image.data
            )

            if self.image_pair_queue.full():
                self.image_pair_queue.get()
            self.image_pair_queue.put((bgr_image, depth_image))
        except Exception as e:
            self.get_logger().error(f"Image sync error: {str(e)}")


    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        bgr_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():
            # If the queue is full, discard the oldest image(如果队列已满，丢弃最旧的图像)
            self.image_queue.get()
        # Put the image into the queue(将图像放入队列)
        self.image_queue.put(bgr_image)


    def move_to_location(self, destination):
        """移动到指定位置(move to a specific location)"""
        if destination not in position_dict:
            return f"移动失败：未知的目标地点 '{destination}'。(Failed to move: Unknown destination '{destination}'.)"
        self.destination  = str(destination)
        self.reach_goal = False
        msg = SetPose2D.Request()
        p = position_dict[destination]
        msg.data.x = float(p[0])
        msg.data.y = float(p[1])
        msg.data.roll = p[2]
        msg.data.pitch = p[3]
        msg.data.yaw = p[4]
        
        self.send_request(self.set_pose_client, msg)
        self.get_logger().info(f"Navigation goal '{destination}' sent. Waiting for arrival...")
        # time.sleep(2)
        # 等待到达目标
        while not self.reach_goal:
            time.sleep(0.1)
        # if 'raw_material_warehouse' in destination:
        #     twist = Twist()
        #     twist.linear.x = 1.0
        #     twist.angular.z = 0.0
        #     self.cmd_vel_pub.publish(twist)
        #     time.sleep(1)
        #     self.cmd_vel_pub.publish(Twist())
        if self.reach_goal:
            return f"已成功抵达{destination}(Success reached {destination})"
        else:
            return f"移动超时，未能到达{destination}(Failed to reach {destination})"

    def get_current_location(self):
        """获取当前位置"""
        timeout_sec = 10.0
        start_time = time.time()

        while self.current_pose is None and (time.time() - start_time) < timeout_sec:
            time.sleep(0.1)

        if self.current_pose:
            x = self.current_pose['x']
            y = self.current_pose['y']
            location_string = self.find_nearest_location(x, y, position_dict)
            return location_string
        else:
            return "抱歉，我现在还无法确定自己的位置信息。(Sorry I can't determine my location now.)"

    def find_nearest_location(self, current_x, current_y, position_dict):
        """查找最近的位置(Find the nearest location)"""
        min_distance = float('inf')
        nearest_location_name = None

        for location_name, coords in position_dict.items():
            target_x, target_y = coords[0], coords[1]
            distance = math.sqrt((current_x - target_x)**2 + (current_y - target_y)**2)
            
            if distance < min_distance:
                min_distance = distance
                nearest_location_name = location_name

        if nearest_location_name:
            if min_distance < 0.2:
                return f'我现在在{nearest_location_name}(I am at {nearest_location_name})'
            else:
                return f'我现在在{nearest_location_name}附近(I am near {nearest_location_name})'
        else:
            return '我现在暂时不知道在哪里(I am not sure where I am now)'

    def describe_current_view(self, question):
        """描述当前视图(Describe the current view)"""
        try:
            # self.controller.run_action('init')
            time.sleep(2)
            if self.camera != 'usb_cam':
                rgb_image, _ = self.image_pair_queue.get(block=True)
            else:
                rgb_image = self.image_queue.get(block=True)
            if self.language == 'Chinese':
                VLLM_PROMPT = textwrap.dedent(f"""
                作为我的机器人管家，请仔细观察摄像头捕捉到的画面，并根据以下问题给出一个简洁、人性化的回答。
                不要进行反问，字数在10到40字之间。

                问题是："{question}
                """)
                description = self.client.vllm(question, rgb_image, prompt=VLLM_PROMPT, model=self.vllm_model_name)
            else:
                VLLM_PROMPT = textwrap.dedent(f"""
                To be my robot butler, please observe the image captured by camera carefully. 
                Please give a concise and humanized answer to the following question. 
                Don't ask any questions back. The length of your answer should be between 10 to 40 words.
                "{question}
            """)
                description = self.client.vllm(question, rgb_image, prompt=VLLM_PROMPT, model=self.vllm_model_name)

            self.get_logger().info(f'{LogColors.YELLOW}{LogColors.BOLD}LLM Reply: {description}{LogColors.RESET}')

            # 直接发布到TTS进行语音播报(publish to tts)
            tts_msg = String()
            tts_msg.data = description
            self.tts_text_pub.publish(tts_msg)

            return f"画面描述任务已成功执行。得到的结果是:{description}(The description of the view has been successfully executed. The result is {description})"

        except Exception as e:
            self.get_logger().error(f"Describe current view error: {str(e)}")
            return "无法描述当前画面(Unable to describe the current view)"

    def line_following(self, color):
        """巡线功能(Line following function)"""
        self.line_follower_enter_client.call_async(Trigger.Request())
        self.line_following_start = True

        # 设置目标颜色(Set target color)
        color_msg = SetColor.Request()
        color_msg.data = color
        self.line_follower_set_target_client.call_async(color_msg)

        # 启动巡线(Start line following)
        start_msg = SetBool.Request()
        start_msg.data = True
        self.line_follower_start_client.call_async(start_msg)

        self.is_task_running = True
        return f"好的，马上开始沿着{color}线行驶。(Okay, I will follow the {color} line.)"

    def lidar_scan_detect(self, scan_detect):
        """激光雷达障碍物检测(LiDAR obstacle detection)"""
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}start lidar_scan_detect{LogColors.RESET}')
        time.sleep(2)

        stop_distance = 0.3

        while self.line_following_start:
            if (self.current_left is not None and self.current_left < stop_distance) or \
               (self.current_right is not None and self.current_right < stop_distance):

                if self.line_following_count < 500:
                    self.line_following_count += 1
                    if self.line_following_count % 20 == 0:
                        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Detected obstacle{LogColors.RESET}')
                else:
                    start_msg = SetBool.Request()
                    start_msg.data = False
                    self.line_follower_start_client.call_async(start_msg) 
                    self.line_following_count = 0
                    time.sleep(2)
                    return '检测到前方有障碍物,已停止巡线(Detected obstacle, stop line following)'
            else:
                self.line_following_count = 0

            time.sleep(0.01)

        if not self.line_following_start:
            return '已停止巡线(Stop line following)'
        else:
            return '巡线检测超时(Line following timeout)'

    def left_callback(self, msg):
        """左侧距离回调(Left distance callback)"""
        if self.line_following_start:
            self.current_left = msg.data

    def right_callback(self, msg):
        """右侧距离回调(Right distance callback)"""
        if self.line_following_start:
            self.current_right = msg.data


    def smart_factory_function(self,user_query,pick_offset_z,action,original_position_flag):
        align = False
        move_speed_x = 0.08
        position = ''
        sleep_time = 0.0
        if not align:
            twist_msg = Twist()
            position = self.smart_factory_get_xyxy(user_query)
            self.get_logger().info(f'Get position successfully:{position}')
            xyxy = position['action']['xyxy']
            xmin, ymin, xmax, ymax = xyxy 
            self.get_logger().info(f"Target object ymax: {ymax} px")
            center_x = int((xmax + xmin)*0.5)
            self.get_logger().info(f"Target object center_x: {center_x} px")
            if center_x < 220 :
                twist_msg.linear.y = float(move_speed_x)
                sleep_time = (220 - center_x)*0.019
            elif center_x > 380:
                twist_msg.linear.y = -float(move_speed_x)
                sleep_time = (center_x - 380)*0.019
            # self.get_logger().info(f'sleep_time : {sleep_time}')
            sleep_time = max(0.0, sleep_time)
            self.cmd_vel_pub.publish(twist_msg)
            twist_msg = Twist()
            time.sleep(sleep_time)
            self.cmd_vel_pub.publish(Twist())
            time.sleep(0.5)
            self.get_logger().info(f"Move Horizontal Finish")
            if ymax < 340:
                twist_msg = Twist()
                twist_msg.linear.x = float(move_speed_x)
                self.cmd_vel_pub.publish(twist_msg)
                self.get_logger().info(f'Moving!!!!')
                sleep_time = (340 - ymax)*0.015
                sleep_time = max(0.0, sleep_time)
                time.sleep(sleep_time)
                self.cmd_vel_pub.publish(Twist())
                time.sleep(1)
            self.get_logger().info(f"Move Vertical Finish")

        self.get_logger().info(f'Move Finish')
        align = True


        if not self.first_transprot:
            self.smart_factory_enter_client.call_async(Trigger.Request())
            time.sleep(1)
            self.first_transprot = True

        start_msg = SetBool.Request()
        start_msg.data = True
        self.smart_factory_start_client.call_async(start_msg)
        time.sleep(3)

        if self.last_transprot_action == 'pick' and action == 'place':
            # 夹爪合并
            self.smart_factory_go_home_place_client.call_async(Trigger.Request())
            time.sleep(2)
            self.get_logger().info(f'Gripper close')    
        else:
            # 夹爪张开
            self.smart_factory_go_home_pick_client.call_async(Trigger.Request())
            self.get_logger().info(f'Gripper Open')
            time.sleep(2)

        action = str(action)
        if pick_offset_z:
            offset_z = pick_offset_z
            msg = SetString.Request()
            msg.data = str(offset_z)
            result = self.send_request(self.offset_z_client, msg)
            self.get_logger().info(f'Set place offset z successfully:{result}')

        position = self.smart_factory_get_xyxy(user_query,action)
        self.get_logger().info(f'Get position successfully:{position}')
        msg = SetBox.Request()
        msg.label = position['action']['object']
        xyxy = position['action']['xyxy']

        if self.language == 'Chinese':
            msg.box = xyxy
        else:
            msg.box = [int(xyxy[0] * 640), int(xyxy[1] * 480), int(xyxy[2] * 640), int(xyxy[3] * 480)]
        if 'pick' in action:
            self.send_request(self.set_pick_client, msg)
            self.get_logger().info(f'set_pick_client')
        elif 'place' in action:
            msg.offset = [0.0, 0.0] # 设置默认的 X 和 Y 偏移量
            self.send_request(self.set_place_client, msg)
            self.get_logger().info(f'set_place_client')


        self.transport_finished = False

        # wait for transport to finish
        while not self.transport_finished:
            time.sleep(0.02)
        time.sleep(0.5)
        # set_servo_position(self.joints_pub, 2, ((1, 500), (2, 700), (3, 15), (4, 215), (5, 500), (10, 200)))
        # 做完放置动作才执行
        original_position_flag = str(original_position_flag)

        if original_position_flag == 'true':
            if 'pick' in action:
                set_servo_position(self.joints_pub, 2, ((2, 700), (3, 50), (4, 150), (5, 500), (10,500)))
            else:
                self.controller.run_action('init')
        self.last_original_position_flag = original_position_flag
        if self.last_transprot_action == 'pick' and 'place' in action:
            self.smart_factory_exit_client.call_async(Trigger.Request())
            time.sleep(1)
            self.last_transprot_action = ''
            self.first_transprot = False
        self.last_transprot_action = action

        # 后退一小段距离
        twist_msg = Twist()
        twist_msg.linear.x = -float(move_speed_x)
        self.cmd_vel_pub.publish(twist_msg)
        time.sleep(1)
        self.cmd_vel_pub.publish(Twist())
        time.sleep(0.2)

        return f'{action} finish'

    def smart_factory_get_xyxy(self,user_query,action=''):
        align = False
        rgb_image = self.image_queue.get(block=True)
        if action == 'place':
            h,w,_ = rgb_image.shape
            rgb_image[int(h * 0.65), :, :] = 0
        vllm_result = self.client.vllm(user_query, rgb_image, prompt=VLLM_PROMPT1, model=self.vllm_model_name)
        self.get_logger().info(f'vllm_result: {vllm_result}')
        message = vllm_result
        if message.startswith("```") and message.endswith("```"):
            message = message.strip("```").replace("json\n", "").strip()
        position = json.loads(message)
        return position


    def get_available_locations(self):
        """获取可用位置(get available locations)"""
        self.get_logger().info("Querying available locations.")
        return json.dumps(position_dict, ensure_ascii=False, indent=2)


    def init_process(self):
        """初始化过程(Initialization process)"""
        self.timer.cancel()
        self._wait_for_services()

        # 设置模型
        msg = SetModel.Request()
        msg.model_type = 'llm_tools'
        if self.language == 'Chinese':
            msg.model = 'qwen3-max'
            msg.api_key = api_key 
            msg.base_url = base_url
        elif self.language == 'English':
            msg.model =  'qwen/qwen3-max'
            msg.api_key = vllm_api_key 
            msg.base_url = vllm_base_url
        self.send_request(self.set_model_client, msg)

        # 设置提示词(Set prompt)
        msg = SetString.Request()
        msg.data = content_string
        self.send_request(self.set_prompt_client, msg)

        # 设置工具(Set tools)
        tools_json = [json.dumps(tool, ensure_ascii=False) for tool in tools]
        msg = SetTools.Request()
        msg.tools = tools_json
        self.send_request(self.set_tool_client, msg)
        
        # 初始化机械臂(Init arm)
        # self.controller.run_action('init')

        # 启动处理线程(Start processing thread)
        threading.Thread(target=self.process, daemon=True).start()
        threading.Thread(target=self.display_thread, daemon=True).start()

        # 启动功能开启语音提示(Start function opening voice prompt)
        speech.play_audio(start_audio_path)
        
        self.create_service(Empty, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        """获取节点状态(Get node state)"""
        return response

    def send_request(self, client, msg):
        """发送请求并等待响应(Send request and wait for response)"""
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done():
                try:
                    return future.result()
                except Exception as e:
                    self.get_logger().error(f"Service call failed: {str(e)}")
                    return None
            time.sleep(0.01)
        return None

    def tools_callback(self, msg):
        """工具回调(Tools callback)"""
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}AI Decision-Making:{LogColors.RESET}')
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Tools id [{msg.id}]:{LogColors.RESET}')
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Tools name [{msg.name}]:{LogColors.RESET}')
        self.get_logger().info(f'{LogColors.GREEN}{LogColors.BOLD}Tools data [{msg.data}]:{LogColors.RESET}')
        
        self.tools = [msg.id, msg.name, json.loads(msg.data)]

    def play_audio_finish_callback(self, msg):
        """音频播放完成回调(Audio playback finished callback)"""
        if msg.data:
            self.play_audio_finish = True
            awake_msg = SetBool.Request()
            awake_msg.data = True
            self.send_request(self.awake_client, awake_msg)

    def wakeup_callback(self, msg):
        """唤醒回调(Wakeup callback)"""
        if msg.data and self.is_task_running:
            self.get_logger().info('唤醒中断(Wakeup interrupt)')
            
            # 停止巡线(Stop line following)
            if self.line_following_start:
                request = SetBool.Request()
                request.data = False
                self.line_follower_start_client.call_async(request) 
                self.line_following_start = False

            # 停止颜色追踪(Stop color tracking)
            if self.color_track_status:
                request = SetBool.Request()
                request.data = False
                self.object_tracker_start_client.call_async(request)
                self.color_track_status = False


            # 停止运动(Stop movement)
            self.cmd_vel_pub.publish(Twist())
            self.is_task_running = False
            self.draw_flag = False
            self.first_transprot = False
            self.interface_box = []
            self.interface_box_list = []
        elif msg.data:
            self.get_logger().info('Wakeup received, but no interruptible task is running.')

    def process(self):
        """主处理循环(Main processing loop)"""
        while rclpy.ok():
            if self.tools:
                tool_id, tool_name, args_dict = self.tools
                res = None

                try:
                    if tool_name == 'move_to_location':
                        destination = args_dict.get('destination')
                        if destination:
                            res = self.move_to_location(destination)
                    elif tool_name == 'describe_current_view':
                        question = args_dict.get('question')
                        if question:
                            res = self.describe_current_view(question)
                    elif tool_name == 'get_available_locations':
                        res = self.get_available_locations()
                    elif tool_name == 'get_current_location':
                        res = self.get_current_location()
                    elif tool_name == 'line_following':
                        color = args_dict.get('color')
                        if color:
                            res = self.line_following(color)
                    elif tool_name == 'lidar_scan_detect':
                        scan_detect = args_dict.get('scan_detect')
                        if scan_detect:
                            res = self.lidar_scan_detect(scan_detect)
                    elif tool_name == 'smart_factory_function':
                        user_query = args_dict.get('user_query')
                        pick_offset_z = args_dict.get('pick_offset_z')
                        action = args_dict.get('action')
                        original_position_flag = args_dict.get('original_position_flag')
                        if user_query and pick_offset_z and action and original_position_flag:
                            res = self.smart_factory_function(user_query,pick_offset_z,action,original_position_flag)
                    if res is not None:
                        self.tools_result_pub.publish(Tools(id=tool_id, name=tool_name, data=res))

                except Exception as e:
                    self.get_logger().error(f"Tool {tool_name} execution error: {str(e)}")
                    res = f"工具执行错误: {str(e)}(tool used failed{tool_name})"
                    self.tools_result_pub.publish(Tools(id=tool_id, name=tool_name, data=res))
                
                self.tools = []
                time.sleep(2)
            else:
                time.sleep(0.02)

    def display_thread(self):
        """显示线程(show thread)"""
        while self.running:
            try:
                if self.camera != 'usb_cam':
                    rgb_image, depth_image = self.image_pair_queue.get(block=True, timeout=1)
                else:
                    rgb_image = self.image_queue.get(block=True, timeout=1)
                result_image = rgb_image.copy()
                with self.draw_lock:
                    if self.draw_flag:
                        # 颜色识别绘制(color detect)
                        if self.color_detect_box is not None:
                            cv2.drawContours(result_image, [self.color_detect_box], -1, (0, 255, 255), 2)
                            cv2.circle(result_image, (self.color_detect_center[0], self.color_detect_center[1]), 5, (0, 255, 255), -1)
                        # 物体追踪绘制(object tracking)
                        if self.track_box_p1 and self.track_box_p2:
                            if self.start_track:
                                cv2.rectangle(result_image, self.track_box_p1, self.track_box_p2, (0, 255, 0), 2)
                            if not self.obj_move_finish and self.object_mode == 'pick':
                                cv2.line(result_image, (self.obj_pick_center_x, 0), (self.obj_pick_center_x, 480), (0, 255, 255), 2)
                                cv2.line(result_image, (0, self.obj_pick_center_y), (640, self.obj_pick_center_y), (0, 255, 255), 2)
                        if self.interface_box != []:
                            x_min, y_min, x_max, y_max = self.interface_box
                            cv2.rectangle(result_image, (x_min, y_min), (x_max, y_max), (0, 255, 0), 2)
                        if self.interface_box_list:
                            for obj_info in self.interface_box_list:
                                box = obj_info.get("box", [])
                                name = obj_info.get("name", "unknown")
                                if box and len(box) == 4:
                                    x_min, y_min, x_max, y_max = box
                                    cv2.rectangle(result_image, (x_min, y_min), (x_max, y_max), (0, 255, 0), 2)
                                    # label = name
                                    # (text_width, text_height), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)
                                    # cv2.rectangle(result_image, (x_min, y_min - text_height - 5),(x_min + text_width, y_min),(0, 255, 0),-1)
                                    # cv2.putText(result_image, label,(x_min, y_min - 5),cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255),2)

                ros_image = self.bridge_box.cv2_to_imgmsg(result_image, encoding="bgr8")
                self.result_image_publisher.publish(ros_image)
                if self.camera != 'usb_cam':
                    depth_color_map = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)
                    result_image = np.concatenate([result_image, depth_color_map, ], axis=1)
                cv2.imshow("result_image", result_image)
                key = cv2.waitKey(1)
                if key == ord('q') or key == 27:
                    self.running = False

            except queue.Empty:
                if not self.running:
                    break
                continue
            except Exception as e:
                self.get_logger().error(f"Display thread error: {str(e)}")
                continue

def main():
    rclpy.init()
    node = LLMControlMove('smart_factory')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()
 
if __name__ == "__main__":
    main()
