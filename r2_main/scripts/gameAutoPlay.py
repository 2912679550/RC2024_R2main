# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =
# Author: Vulcan_wzy
# Date: 2024-2-28
# Version: 1.0
# Description: The main code.
# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =

from typing import Any
import time 
import pygame
from game_board.gameUI_painter import UI_PAINTER
from game_board.game_board import EMPTY, RED_BALL, BLUE_BALL,GAME_BOARD
from policy_player.policy_player import POLICY_PLAYER
from mcts_player.mcts_player import MCTS_PLAYER

keyBoradDict = {
                "0":pygame.K_1,
                "1":pygame.K_2,
                "2":pygame.K_3,
                "3":pygame.K_4,
                "4":pygame.K_5,
                "5":pygame.K_6,
                }
# 根据键盘值获取行数，值键匹配
def get_row(val):
    for key,value in keyBoradDict.items():
        if val == value:
            return int(key)
        

MCTSBALL = RED_BALL
policyPlayer = POLICY_PLAYER()

if __name__ == '__main__':
    
    # 判断放的是红球还是蓝球
    is_red = False
    pygame.init()
    pygame.display.set_caption('HUST Policy Game')
    # 创建球框对象
    gameBoard = GAME_BOARD()
    myUI = UI_PAINTER(gameBoard)

    running = True
    game_over = False
    
    myUI.draw_background();
    
    boardCopy = gameBoard.boardState.copy()
    mctsPlayer = MCTS_PLAYER(boardCopy,budget = 5000)
    lastMove = -1
    
    MCTSUsedCount = 0       # MCTS使用次数
    MCTSAverageTime = 0     # MCTS平均时间
    RED_WinCount = 0        # 红方胜利次数
    BLUE_WinCount = 0       # 蓝方胜利次数
    RED_GreatWinCount = 0   # 红方大胜次数
    BLUE_GreatWinCount = 0  # 蓝方大胜次数
    
    RED_GreatStoreNum_mean = 0   # 红方大丰收谷仓数
    BLUE_GreatStoreNum_mean = 0  # 蓝方大丰收谷仓数
    
    # ! 调试选项
    TURNS = 1000
    POLICYNUM = 3
    
    for i in range(TURNS):
        # 设置先手颜色
        is_red = False # 先手为红色
        # 重置游戏
        gameBoard.reset()
        myUI.draw_background()
        game_over = False
        
        while game_over == False:
            if is_red:
                ballType = RED_BALL
            else:
                ballType = BLUE_BALL
            boardCopy = gameBoard.boardState.copy()
            # * MCTS策略体执行
            if ballType == MCTSBALL:
                start_time = time.perf_counter()
                move = mctsPlayer.ucb_search(boardCopy,MCTSBALL,False)
                end_time = time.perf_counter()
                elapsed_time = (end_time - start_time) * 1000
                mctsPlayer.plotTree()
                # TODO 记录MCTS使用次数和平均时间
                MCTSUsedCount += 1
                MCTSAverageTime = (MCTSAverageTime * (MCTSUsedCount - 1) + elapsed_time) / MCTSUsedCount
                # 暂停400ms
                time.sleep(0.3)
            # * 逻辑策略体执行
            else :
                move = policyPlayer.move(gameBoard, POLICYNUM ,ballType)
                time.sleep(0.5)
            
            if move != -1:
                gameBoard.add_ball(move,ballType)
                is_red = not is_red
                winInfo = gameBoard.win_judge(False)
                if winInfo != EMPTY:
                    game_over = True
                    if winInfo > EMPTY:
                        RED_WinCount += 1
                        if winInfo > RED_BALL:
                            RED_GreatWinCount += 1
                    else:
                        BLUE_WinCount += 1
                        if winInfo < BLUE_BALL:
                            BLUE_GreatWinCount += 1
                    # 记录平均大丰收谷仓数
                    RED_GreatStoreNum_mean = (RED_GreatStoreNum_mean * i + gameBoard.harvest_red.__len__()) / (i+1)
                    BLUE_GreatStoreNum_mean = (BLUE_GreatStoreNum_mean * i + gameBoard.harvest_blue.__len__()) / (i+1)
                myUI.draw_background()
        # 一局游戏结束
        print(f"Game {i + 1} is over.")
        # 打印现在的红蓝双方四条胜利数据
        print(f"RED Win Count: {RED_WinCount}")
        print(f"RED Great Win Count: {RED_GreatWinCount}")
        print(f"BLUE Win Count: {BLUE_WinCount}")
        print(f"BLUE Great Win Count: {BLUE_GreatWinCount}")
        # 打印MCTS使用次数和平均时间
        print(f"MCTS Average Time: {MCTSAverageTime} ms")
        # 打印大丰收谷仓数
        print(f"RED Great Store Num: {RED_GreatStoreNum_mean}")
        print(f"BLUE Great Store Num: {BLUE_GreatStoreNum_mean}")
        # 打印运行占比进度条
        print(f"Progress: {round((i + 1) / TURNS * 100,2)}%")
        # 打印行分割线
        print(" ================================================ ")
        
            
    pygame.quit()
















































