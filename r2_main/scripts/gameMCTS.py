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
# from policy_player.policy_player import POLICY_PLAYER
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
    
    while running :
        # 筛选球颜色
        if is_red == True:
            ballType = RED_BALL
        else:
            ballType = BLUE_BALL
        
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
                break
            # 鼠标左键点击事件
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                x, y = event.pos
                if myUI.buttonReset.isTap(x,y):
                    gameBoard.reset()
                    game_over = False
                    myUI.draw_background()
            # 按键按下事件
            if event.type == pygame.KEYDOWN:
                # TODO ESC键退出
                if event.key == pygame.K_ESCAPE:
                    running = False
                    break
                # TODO R键重置游戏
                if event.key == pygame.K_r:
                    gameBoard.reset()
                    game_over = False
                    myUI.draw_background()
                
                # TODO 空格键策略体执行
                if event.key == pygame.K_SPACE:
                    
                    # 如果游戏结束，重置游戏
                    if game_over:
                        gameBoard.reset()
                        game_over = False
                        myUI.draw_background()
                    
                    # * 离线策略体执行
                    start_time = time.perf_counter()
                    boardCopy = gameBoard.boardState.copy()
                    move = mctsPlayer.ucb_search(boardCopy,ballType)
                    end_time = time.perf_counter()
                    elapsed_time = (end_time - start_time) * 1000
                    mctsPlayer.plotTree()
                    print(f"MCTSPlayer Cost Time: {elapsed_time} ms")
                    print("= = = = = = = = = = = = = = = = = = = = ")
                    if move != -1:
                        lastMove = move # 记录最后一步
                        gameBoard.add_ball(move,ballType)
                        is_red = not is_red
                        if gameBoard.win_judge(True) != EMPTY:
                            game_over = True
                        myUI.draw_background()
                        
                # TODO 数字键为人类玩家
                if event.key in keyBoradDict.values():
                    if get_row(event.key) == 5:
                        is_red = not is_red
                    elif gameBoard.add_ball(get_row(event.key),ballType):  
                        lastMove = get_row(event.key)                      
                        is_red = not is_red
                        if gameBoard.win_judge(True) != EMPTY:
                            game_over = True
                        myUI.draw_background()
    pygame.quit()
















































