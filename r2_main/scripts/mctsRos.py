#!/usr/bin/env python3
# 2024.5.30
# author: Vulcan
# version: 1.0 -> MCTS 4.0
# description: The decision system of the R2 robot.

import rclpy
from rclpy.node import Node
import argparse
from yolov5_openvino.msg import MCTSAsk
from yolov5_openvino.msg import Granarystate
import time 
import pygame
from game_board.gameUI_painter import UI_PAINTER
from game_board.game_board import EMPTY, RED_BALL, BLUE_BALL,GAME_BOARD
from policy_player.policy_player import POLICY_PLAYER
from mcts_player.mcts_player import MCTS_PLAYER

# TODO 定义一些全局变量
# 谷仓状态
GRAN_STATE = [EMPTY]*15
NEW_PLAN = False
NEW_PUB = False
VALUE_LIST = [-1]*5 # 用于返回每个框的价值列表
OWN_TYPE = RED_BALL
USE_MCTS = True

pygame.init()
pygame.display.set_caption('HUST Policy Powered by Vulcan')
# 创建球框对象
gameBoard = GAME_BOARD()
# myUI = UI_PAINTER(gameBoard)
# myUI.draw_background();
boardCopy = gameBoard.boardState.copy()
mctsPlayer = MCTS_PLAYER(boardCopy,budget = 6000)


# * 用于接收yolo返回值的回调函数
def yolo435_callback(msg):
    global GRAN_STATE
    global NEW_PLAN
    global NEW_PUB
    global gameBoard
    stateNow = list(msg.granary)
    if (stateNow == GRAN_STATE):
        NEW_PUB = True
        return
    GRAN_STATE = stateNow.copy()
    gameBoard.boardState = GRAN_STATE.copy()
    # myUI.draw_background();
    # 规划部分
    NEW_PLAN = True

rclpy.init()
# * 创建节点以及消息流
node = rclpy.create_node('decision_node')
granStateSub = node.create_subscription(Granarystate,'granarystate',yolo435_callback,1)
decisionPub = node.create_publisher(MCTSAsk,'MCTS_decision',1)

# * 获取输入参数
parser = argparse.ArgumentParser()
parser.add_argument('--use_mcts_arg', type = bool,    default = True, help='使用MCTS或是优先级')
parser.add_argument('--own_type_arg', type = int,     default = RED_BALL, help='己方球种类')
args, unknown = parser.parse_known_args()  # 修改这一行
OWN_TYPE = args.own_type_arg
USE_MCTS = args.use_mcts_arg


running = True
game_over = False
moveList = []
while running :
    rclpy.spin_once(node)
    if NEW_PLAN == True:
        # 发布规划后的决策结果
        if USE_MCTS == True:
            start_time = time.perf_counter()
            boardCopy = gameBoard.boardState.copy()
            moveList = mctsPlayer.ucb_search(boardCopy,OWN_TYPE, printFlag = True, returnList = True)
            end_time = time.perf_counter()
            elapsed_time = (end_time - start_time) * 1000
            print("Elapsed Time: ",elapsed_time)
            # 发布决策结果
            decisionMsg = MCTSAsk()
            decisionMsg.value_list = [float(value) for value in moveList]
            decisionPub.publish(decisionMsg)
            # 重置标志位
            NEW_PLAN = False
        else:
            # 使用优先级策略
            print("Use Priority Policy")
    if NEW_PUB == True:
        # 发布决策结果
        decisionMsg = MCTSAsk()
        decisionMsg.value_list = [float(value) for value in moveList]
        decisionPub.publish(decisionMsg)
        NEW_PUB = False
pygame.quit()

    









