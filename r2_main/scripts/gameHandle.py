# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =
# Author: Vulcan_wzy
# Date: 2024-2-27
# Version: 1.0
# Description: The main code.
# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =

from typing import Any
import timeit
import time 
import pygame
from game_board.gameUI_painter import UI_PAINTER
from game_board.game_board import EMPTY, RED_BALL, BLUE_BALL,GAME_BOARD
from policy_player.policy_player import POLICY_PLAYER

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
    
    policyPlayer = POLICY_PLAYER()
    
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
                
                # TODO 空格键策略体执行
                if event.key == pygame.K_SPACE:
                    # 如果游戏结束，重置游戏
                    if game_over:
                        gameBoard.reset()
                        game_over = False
                        myUI.draw_background()
                    
                    # * 离线策略体执行
                    start_time = time.perf_counter()
                    move = policyPlayer.move(gameBoard, 3 ,ballType)
                    end_time = time.perf_counter()
                    elapsed_time = (end_time - start_time) * 1000 * 1000
                    print(f"policyPlayer Cost Time: {elapsed_time} ns")
                    if move != -1:
                        gameBoard.add_ball(move,ballType)
                        is_red = not is_red
                        if gameBoard.win_judge() != EMPTY:
                            game_over = True
                        myUI.draw_background()
                        
                # TODO 数字键为人类玩家
                if event.key in keyBoradDict.values():
                    if get_row(event.key) == 5:
                        is_red = not is_red
                    elif gameBoard.add_ball(get_row(event.key),ballType):                        
                        is_red = not is_red
                        if gameBoard.win_judge() != EMPTY:
                            game_over = True
                        myUI.draw_background()
    pygame.quit()
















































