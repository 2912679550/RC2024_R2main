# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =
# Author: Vulcan_wzy
# Date: 2024-2-27
# Version: 1.0
# Description: This module is used to draw the game board and the game UI.
# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =

import game_board.vulcanUI_lib as ui
import pygame
import copy
from typing import Any
from game_board.game_board import EMPTY, RED_BALL, BLUE_BALL,GAME_BOARD

# TODO 定义一些颜色信息
RED = [238, 121, 89]
BLUE = [50, 113, 174]
BACKGROUND = [255, 255, 255]
RACK = [149, 175, 192]
LINE_COLOR = [241, 242, 246]
BUTTON_COLOR = [119, 140, 163]

# TODO 界面细节的尺寸
BARN_width = 60         # 每一个放置谷粒的位置的宽度
BARN_height = 60 * 3    # 每一个放置谷粒的位置的高度
BARN_dis = 30           # 谷仓之间的间隔
BALL_radio = 25         # 谷粒的半径
FUNCAREA_height = 150   # 功能区的高度

# TODO 界面与控件尺寸（由界面细节组合而成）
MAX_SIZE = [
    5 * BARN_width + BARN_dis * 6,              # 最大宽度
    BARN_dis*2 + BARN_height + FUNCAREA_height  # 最大高度
    ]
buttonSize = [80,50]                            # 按钮的尺寸
textDis = 40                                    # ?忘了是干啥的
textSize = 25                                   # 文字的尺寸?
textRedPos = [int(MAX_SIZE[0] * 0.25) - textDis ,
           int(MAX_SIZE[1] - FUNCAREA_height * 0.75 - textSize * 0.5)]
textBluePos = [int(MAX_SIZE[0] * 0.25) - textDis,
           int(MAX_SIZE[1] - FUNCAREA_height * 0.25 - textSize * 0.5)]

class UI_PAINTER:
    def __init__(self , stateInitial = GAME_BOARD()):
        # 创建内部UI界面
        self.screen = pygame.display.set_mode(MAX_SIZE)
        # 存储游戏状态
        self.state = stateInitial
        # 创建内部UI控件
        self.buttonReset = ui.Button(self.screen,BUTTON_COLOR,
                        [int(MAX_SIZE[0] * 0.75) - int(buttonSize[0] / 2),
                        int(MAX_SIZE[1] - FUNCAREA_height * 0.5) -  int(buttonSize[1] / 2)],
                        buttonSize)
        self.buttonReset.Update(self.screen,BUTTON_COLOR,"Reset")
        self.scoreRed  = ui.TextBox(self.screen ,'Score: ', RED , textSize , textRedPos)
        self.scoreBlue = ui.TextBox(self.screen ,'Score: ', BLUE , textSize , textBluePos)
        self.valueRed = ui.TextBox(self.screen,str(self.state.score_red),RED,textSize,(textRedPos[0] * 2 + textDis,textRedPos[1]))
        self.valueBlue = ui.TextBox(self.screen,str(self.state.score_blue),BLUE,textSize,(textBluePos[0] * 2 + textDis,textBluePos[1]))
    
    # * 重绘
    def draw_background(self):
        # 重绘整个区域
        self.screen.fill(BACKGROUND)
        # 球框角点坐标值
        subY = BARN_dis + BARN_height
        for row in range(5):
            # 绘制五个谷仓
            sub_barn_x = row * (BARN_width + BARN_dis) + BARN_dis
            sub_barn_y = BARN_dis
            pygame.draw.rect(self.screen,
                                RACK,(sub_barn_x,sub_barn_y,BARN_width,BARN_height),
                                width=0,border_radius= 5)
            # 绘制谷仓三球分界线
            for j in range(2):
                line_dis = 3
                startX = sub_barn_x + line_dis
                endX = sub_barn_x + BARN_width - line_dis
                startY = sub_barn_y + (j+1) * BARN_height / 3
                endY = startY
                pygame.draw.line(self.screen,LINE_COLOR,(startX,startY),(endX,endY),3)
            # 绘制每个谷仓的球状态
            for col in range(3):
                if self.state.boardState[row * 3 + col] == EMPTY:
                    continue
                if self.state.boardState[row * 3 + col] == RED_BALL:
                    pygame.draw.circle(self.screen,RED,
                                       (sub_barn_x + BARN_width / 2,int(subY - BARN_height / 3 * col - BARN_height/3/2)),
                                        BALL_radio,width=0)
                else:
                    pygame.draw.circle(self.screen,BLUE,
                                       (sub_barn_x + BARN_width / 2,int(subY - BARN_height / 3 * col - BARN_height/3/2)),
                                        BALL_radio,width=0)
                    
        self.valueRed = ui.TextBox(self.screen,str(self.state.score_red),RED,textSize,(textRedPos[0] * 2 + textDis,textRedPos[1]))
        self.valueBlue = ui.TextBox(self.screen,str(self.state.score_blue),BLUE,textSize,(textBluePos[0] * 2 + textDis,textBluePos[1]))
        self.scoreRed.drawSelf()
        self.scoreBlue.drawSelf()
        self.valueRed.drawSelf()
        self.valueBlue.drawSelf()
        self.buttonReset.drawSelf()
        # * 最终展示
        pygame.display.flip()

