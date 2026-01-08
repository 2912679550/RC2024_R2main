# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =
# Author: Vulcan_wzy
# Date: 2024-2-27
# Version: 1.0
# Description: This module is used to process the policy player.
# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =

import random
import numpy as np
import copy
from game_board.game_board import EMPTY, RED_BALL, BLUE_BALL,GAME_BOARD

# 对应Typora中笔记里的三种策略
policyList = {
    "exploit": 1 ,  # 侧重开拓
    "occupy": 2,    # 侧重占领
    "combine": 3,   # 两者结合
    "random": 4,    # 随机策略
}

class POLICY_PLAYER:
    def __init__(self,ballType = RED_BALL, stateInitial = GAME_BOARD()):
        self.ballType = ballType
        self.state = stateInitial
        self.num_own = self.state.boardState.count(self.ballType)
        
        # TODO 定义函数字典，将六个函数按照数字1-6编号
        self.funcDict = {
            0: self.choose_block,
            1: self.choose_empty,
            2: self.choose_one_own,
            3: self.choose_one_enemy,
            4: self.choose_two_mix,
            5: self.choose_two_own,
            6: self.choose_two_enemy
        }
        
        # TODO 定义策略队列字典，按照顺序存储不同的优先级队列
        self.policyQueueDict = {
            1: [ 4 , 1 , 2 , 5 , 6 , 3] ,    # 侧重开拓 
            2: [ 4 , 5 , 2 , 1 , 6 , 3] ,    # 侧重占领 
        }
        
    # TODO: 以下是对应六个类型的放球动作的函数
    # * 0.最高优先级，对手将要大丰收时进行阻断
    def choose_block(self):
        # 进入if说明对手已经占领了两个框
        numList = self.state.harcest_dict[-self.ballType]
        if numList.__len__() == 2:
            # 遍历0~4中不在list中的框
            for row in range(5):
                if row not in numList:
                    if self.state.boardState[row * 3 + 2] != EMPTY or self.state.boardState[row * 3 + 1] == EMPTY :
                        continue
                    # 如果两个球中有一个是对方的球，则对方再放一个球就会大胜，需要堵这个框
                    if self.state.boardState[row * 3 + 0] == -self.ballType or self.state.boardState[row * 3 + 1] == -self.ballType :
                        return row
        # 如果没有对手已经占领两个框的情况，返回-1
        return -1
    
    # * 1.空球框
    def choose_empty(self):
        # 如果没有空球框，返回-1，否则返回可以放球的列号
        emptyList = []
        for row in range(5):
            if self.state.boardState[row * 3 + 0] == EMPTY:
                emptyList.append(row)
        if len(emptyList) == 0:
            return -1
        else:
            return random.choice(emptyList)
        
    # * 2.球框中有一个球，且是自己的球
    def choose_one_own(self):
        # 如果没有底球是己方球的球框
        oneList = []
        for row in range(5):
            if self.state.boardState[row * 3 + 0] == self.ballType and self.state.boardState[row * 3 + 1] == EMPTY:
                oneList.append(row)
        if len(oneList) == 0:
            return -1
        else:
            return random.choice(oneList)
    
    # * 3.球框中有一个球，且是对方的球
    def choose_one_enemy(self):
        # 如果没有底球是对方球的球框
        oneList = []
        for row in range(5):
            if self.state.boardState[row * 3 + 0] == -self.ballType and self.state.boardState[row * 3 + 1] == EMPTY:
                oneList.append(row)
        if len(oneList) == 0:
            return -1
        else:
            return random.choice(oneList)
    
    # * 4.球框中有两个球，一个是自己的，一个是对方的
    def choose_two_mix(self):
        twoList = []
        for row in range(5):
            if self.state.boardState[row * 3 + 0] != self.state.boardState[row * 3 + 1] and self.state.boardState[row * 3 + 2] == EMPTY  and self.state.boardState[row * 3 + 1] != EMPTY:
                twoList.append(row)
        if len(twoList) == 0:
            return -1
        else:
            return random.choice(twoList)
        
    # * 5.球框中有两个球，都是自己的
    def choose_two_own(self):
        twoList = []
        for row in range(5):
            if self.state.boardState[row * 3 + 0] == self.ballType and self.state.boardState[row * 3 + 1] == self.ballType and self.state.boardState[row * 3 + 2] == EMPTY:
                twoList.append(row)
        if len(twoList) == 0:
            return -1
        else:
            return random.choice(twoList)
    
    # * 6.球框中有两个球，都是对方的
    def choose_two_enemy(self):
        twoList = []
        for row in range(5):
            if self.state.boardState[row * 3 + 0] == -self.ballType and self.state.boardState[row * 3 + 1] == -self.ballType and self.state.boardState[row * 3 + 2] == EMPTY:
                twoList.append(row)
        if len(twoList) == 0:
            return -1
        else:
            return random.choice(twoList)
        
    def move(self, stateNow, policyChoice,ballType = EMPTY):
        # * 更新并存储状态量
        # 切换球的颜色
        if ballType != EMPTY:
            self.ballType = ballType
        # 读入当前状态
        self.state = stateNow
        self.num_own = self.state.boardState.count(self.ballType)
        # 无子可放
        if self.state.able2put.__len__() == 0:
            return -1
        
        policyTemp = int(policyChoice)
        
        # * 选择即时策略
        # 如果即时策略是随机策略，则直接返回随机选择的可放球框
        if policyTemp == policyList["random"]:
            return random.choice(self.state.able2put)
        # 如果即时策略是结合策略，则根据自己的棋子数目选择开拓策略或者占领策略
        if policyTemp == policyList["combine"]:
            if self.num_own < 3:
                policyTemp = policyList["exploit"]
            else:
                policyTemp = policyList["occupy"] 
        
        # 根据即时策略选择动作队列
        actionQueue = self.policyQueueDict[policyTemp]
        # 依据优先级执行动作队列，优先级从高到低，如果有动作成功执行，则直接返回动作结果
        
        for action in actionQueue:
            actionResult = self.funcDict[action]()
            if actionResult != -1:
                return actionResult















