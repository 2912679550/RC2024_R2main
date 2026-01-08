# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =
# Author: Vulcan_wzy
# Date: 2024-2-27
# Version: 1.0
# Description: This module is used to processing the game state.
# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =

import copy
import numpy as np

# * 表示球种类的常量
EMPTY = 0
RED_BALL = 1
BLUE_BALL = -1

class GAME_BOARD:
    # * 初始化函数
    def __init__(self , stateInitial = [EMPTY]*15 ):
        # 球框状态表示列表
        self.boardState = stateInitial
        # 红蓝双方已经放入到场上的球数量
        self.num_blue = self.boardState.count(BLUE_BALL)
        self.num_red = self.boardState.count(RED_BALL)
        self.num_empty = 15 - self.num_blue - self.num_red
        # 红蓝双方实现大丰收的谷仓号
        self.harvest_blue = []
        self.harvest_red = []
        # 后期可以通过对球种类取负数来直接获取对方的收获列表
        self.harcest_dict = {
            RED_BALL: self.harvest_red,
            BLUE_BALL: self.harvest_blue
        }
        self.get_occupyed()
        # 当前可以放球的谷仓号
        self.able2put = []
        self.get_able2put()
        # 红蓝双方的得分
        self.score_blue = self.num_blue * 30
        self.score_red = self.num_red * 30
        
    # * 重置谷仓状态
    def reset(self):
        # 清空棋盘与得分
        self.boardState = [EMPTY]*15
        self.num_blue = 0
        self.num_red = 0
        self.harvest_blue = []
        self.harvest_red = []
        self.score_blue = 0
        self.score_red = 0
        self.able2put = [0,1,2,3,4]
    
    # * 获取已经占领的谷仓号
    def get_occupyed(self):
        for barn_NO in range(5):
            # 如果谷仓没有堆满，直接跳过
            if self.boardState[barn_NO*3 + 2] == EMPTY:
                continue
            # 改：先判断颜色
            if self.boardState[barn_NO*3 + 2] == RED_BALL:
                # 如果谷仓号已经在收获列表中，直接跳过，这样写会提高效率，但是每轮结束后必须使用reset()重新刷新收获列表
                if barn_NO in self.harvest_red:
                    continue
                # 如果谷仓不在收获列表中，执行判断
                if self.boardState[barn_NO * 3 + 1] == RED_BALL or self.boardState[barn_NO * 3] == RED_BALL:
                    self.harvest_red.append(barn_NO)
            else:
                if barn_NO in self.harvest_blue:
                    continue
                if self.boardState[barn_NO * 3 + 1] == BLUE_BALL or self.boardState[barn_NO * 3] == BLUE_BALL:
                    self.harvest_blue.append(barn_NO)
            
            # if barn_NO in self.harvest_blue or barn_NO in self.harvest_red:
            #     continue
            # else:
            #     if self.boardState[barn_NO * 3 + 2] == self.boardState[barn_NO * 3 + 1] or self.boardState[barn_NO * 3 + 2] == self.boardState[barn_NO * 3]:
            #         if self.boardState[barn_NO * 3 + 2] == RED_BALL:
            #             self.harvest_red.append(barn_NO)
            #         else:
            #             self.harvest_blue.append(barn_NO)
    # * 获取可以放球的谷仓号
    def get_able2put(self):
        self.able2put = []
        for barn_NO in range(5):
            if self.boardState[barn_NO*3 + 2] == EMPTY:
                self.able2put.append(barn_NO)
            else:
                continue
    
    # * 判断胜利与大胜情况
    def win_judge(self,printFlag = False):
        # 首先判断占领情况
        self.get_occupyed()
        # 其次判断大丰收
        if self.harvest_blue.__len__() >= 3:
            if printFlag : print("Blue Win Great!!!")
            return BLUE_BALL * 5.0 # 2.5
        if self.harvest_red.__len__() >= 3:
            if printFlag : print("Red Win Great!!!")
            return RED_BALL * 5.0 # 2.5
        # 最后判断放满胜利
        self.get_able2put()  ## 移动至add_ball()函数中
        if self.able2put.__len__() == 0:
            if self.num_blue > self.num_red:
                if printFlag : print("Blue Win")
                return BLUE_BALL
            elif self.num_blue < self.num_red:
                if printFlag : print("Red Win")
                return RED_BALL
        return EMPTY
    

    
    # * 放球
    def add_ball(self, barn_NO, ballType):
        for i in range(3):
            if self.boardState[barn_NO * 3 + i] == EMPTY:
                self.boardState[barn_NO * 3 + i] = ballType
                # ! 此处可优化
                self.refresh_add()
                return True
        # 自动判断，如果for循环退出，说明该谷仓无球可放，直接返回False
        return False
    
    # * 放球成功时更新的信息
    def refresh_add(self):
        self.num_blue = self.boardState.count(BLUE_BALL)
        self.num_red = self.boardState.count(RED_BALL)
        self.num_empty = 15 - self.num_blue - self.num_red
        # 红蓝双方的得分
        self.score_blue = self.num_blue * 30
        self.score_red = self.num_red * 30







