import random
import time
import  numpy as np
import sys
import pygame
import pygame.surfarray as surfarray


pygame.init()
Pi = np.pi
#PyGame的各种静态属性
Main_Window_Size = [1350,950]

Button_size = [130,70]
Button_Gap_x = 25 + Button_size[0]
Button_Gap_y = 25 + Button_size[1]

Normal_Content_Height = 50
Button_1_font_size = 26
GAME_x = 70
GAME_y = 70
GAME_width = 600
GAME_height = 600
GAME_border = 5
Sub_Window_size = 100
Sub_Window_border = 3
Sub_Window_border_gap = 3


WHITE = (255, 255, 255)
BLUE = (0, 0, 255)
LIGHT_BLUE = (150, 175, 225)
BLACK = (0, 0, 0)
RED = (255, 0, 0)
LIGHT_RED = (125,0,0)
GREEN = (0, 255, 0)
LIGHT_GREEN = (150, 255, 150)
GREY = (200,200,200)

#按钮类
class Button:
    def __init__(self,screen,color,pos,size):
        self.screen = screen
        self.color = color
        self.content = ""
        self.x = pos[0]
        self.y = pos[1]
        self.width = size[0]
        self.height = size[1]
        self.fontSize = 20
        self.Update(self.screen)

    def SetText(self,text,color,size):
        font = pygame.font.SysFont('freesansbold.ttf', size=size)
        text = font.render(text, True, color)
        textRect = text.get_rect()
        textRect.center = (self.x+self.width/2,self.y+self.height/2) #按钮的字默认显示在按钮的中心
        self.screen.blit(text, textRect)

    def drawSelf(self):
        pygame.draw.rect(self.screen,self.color,[self.x,self.y,self.width,self.height],border_radius=5)
        self.SetText(self.content, WHITE, self.fontSize)
    def Update(self,screen,color=WHITE,content=""):
        self.screen = screen
        self.color = color
        self.content = content
        self.drawSelf()
        
    def isTap(self,x,y):
        if x > self.x and x < self.x + self.width:
            if y > self.y and y < self.y + self.height:
                return True
        return False

# 文本框类
class TextBox:
    def __init__(self,screen,content,color,size,pos):
        self.screen = screen
        self.color = color
        self.content = content
        self.x = pos[0]
        self.y = pos[1]
        self.size = size
    def drawSelf(self):
        self.font = pygame.font.SysFont('freesansbold.ttf', self.size)
        text = (self.font).render(self.content,True,self.color)
        self.screen.blit(text, (self.x,self.y))
    def Update(self,content="",screen=None,color=None,size=None):
        self.content = content
        self.screen = screen if screen != None else self.screen
        self.color = color if color != None else self.color
        self.size = size if size != None else self.size
        self.drawSelf()

#定义一些主程序用到的函数
# 判断坐标点是否位于游戏界面内
def point_inside_game(x, y):
    if x > GAME_x + GAME_border and x < GAME_x + GAME_width - GAME_border:
        if y > GAME_y + GAME_border and y < GAME_y + GAME_height - GAME_border:
            return True
    return False
# 判断坐标点是否位于矩形区域内
def point_inside_rec(xr, yr, wr, hr, x, y):
    if x > xr and x < xr + wr:
        if y > yr and y < yr + hr:
            return True
    return False
def ClickText(screen):
    font = pygame.font.SysFont('freesansbold.ttf',12)
    text = font.render('CLICK HERE',True, WHITE)
    textRect = text.get_rect()
    textRect.center = (75,495)
    screen.blit(text,textRect)
# 在指定位置的文本框输入文字
def DesText(screen,s,x,y,w,h):
    pygame.draw.rect(screen,WHITE,(x-w/2,y-h/2,w,h))
    font = pygame.font.SysFont('segoeuisemilight',20)
    text = font.render('%s'%(s),True, BLACK)
    textRect = text.get_rect()
    textRect.center = (x,y)
    screen.blit(text,textRect)
# 截屏
def screenshot(obj, file_name, position, size):
    img = pygame.Surface(size)
    img.blit(obj, (0, 0), (position, size))
    pygame.image.save(img, file_name)
    
# 整个PyGame界面的创建以及程序开始执行前的操作逻辑
def Drawing():
    DesText(str(obs_radius), 950, 750, 60, Normal_Content_Height)
    DesText(str(round(obs_max_speed, 1)), 1250, 750, 60, Normal_Content_Height)
    DesText(str(round(target_max_speed, 1)), 950, 850, 60, Normal_Content_Height)
    DesText('100.0%', 1250, 850, 60, Normal_Content_Height)
    global DrawSence
    while DrawSence:
        pygame.display.update()
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                DrawSence = False
            else:
                # 画障碍物
                m = pygame.mouse.get_pressed()
                x, y = pygame.mouse.get_pos()
                if event.type == pygame.KEYDOWN and (event.unicode == 'q' or event.unicode == 'Q'):  # 如果是按下了'q'键，则让障碍物尺寸减小1,但不得小于2
                    obs_radius = max(obs_radius-1,2)
                    DesText(str(obs_radius), 950, 750, 60, Normal_Content_Height)
                if event.type == pygame.KEYDOWN and (event.unicode == 'e'or event.unicode == 'E'):  # 如果是按下了'e'键，则让障碍物尺寸增大1，但不得大于25
                    obs_radius = min(obs_radius+1,25)
                    DesText(str(obs_radius), 950, 750, 60, Normal_Content_Height)
                if event.type == pygame.KEYDOWN and (event.unicode == 'a' or event.unicode == 'A'):  # 如果是按下了'a'键，则让障碍物最大速度减小0.1，但不得小于0
                    obs_max_speed = max(obs_max_speed-0.1,0)
                    DesText(str(round(obs_max_speed,1)), 1250, 750, 60, Normal_Content_Height)
                if event.type == pygame.KEYDOWN and (event.unicode == 'd'or event.unicode == 'D'):  # 如果是按下了'd'键，则让障碍物最大速度增加0.1，但不得大于5
                    obs_max_speed = min(obs_max_speed+0.1,5)
                    DesText(str(round(obs_max_speed,1)), 1250, 750, 60, Normal_Content_Height)
                if event.type == pygame.KEYDOWN and (event.unicode == 'z' or event.unicode == 'Z'):  # 如果是按下了'z'键，则让目标的最大速度减小0.1，但不得小于0
                    target_max_speed = max(target_max_speed-0.1,0)
                    DesText(str(round(target_max_speed,1)), 950, 850, 60, Normal_Content_Height)
                if event.type == pygame.KEYDOWN and (event.unicode == 'c'or event.unicode == 'C'):  # 如果是按下了'c'键，则让目标的最大速度增加0.1，但不得大于5
                    target_max_speed = min(target_max_speed + 0.1, 5)
                    DesText(str(round(target_max_speed,1)), 950, 850, 60, Normal_Content_Height)

def DrawX(screen,position):
    size = 12
    pygame.draw.line(screen, RED, (position[0] - size, position[1] - size),(position[0] + size, position[1] + size), 6)
    pygame.draw.line(screen, RED, (position[0] - size, position[1] + size), (position[0] + size, position[1] - size), 6)

# if __name__ == '__main__':
#     # 创建环境
#     MyEnv = Env(600,Robot_Max_Speed,DefaultObstacles_Num,Max_Steps_in_Single_Game)
#     #创建Agent
#     agent = CNN_SAC_Agent( train=TRAIN, input_dims=[100, 100, 3], log=LOG)
#     #创建游戏画布
#     screen = pygame.display.set_mode(Main_Window_Size)
#     screen.fill(WHITE)
#     pygame.draw.rect(screen, BLACK, (GAME_x, GAME_y, GAME_width, GAME_height), GAME_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_1 - Sub_Window_border, Sub_Window_y_1 - Sub_Window_border, Sub_Window_size+2*Sub_Window_border, Sub_Window_size+2*Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_2 - Sub_Window_border, Sub_Window_y_2 - Sub_Window_border, Sub_Window_size+2*Sub_Window_border, Sub_Window_size+2*Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_3 - Sub_Window_border, Sub_Window_y_3 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_4 - Sub_Window_border, Sub_Window_y_4 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_5 - Sub_Window_border, Sub_Window_y_5 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_6 - Sub_Window_border, Sub_Window_y_6 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_7 - Sub_Window_border, Sub_Window_y_7 - Sub_Window_border, Sub_Window_size+2*Sub_Window_border, Sub_Window_size+2*Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_8 - Sub_Window_border, Sub_Window_y_8 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_9 - Sub_Window_border, Sub_Window_y_9 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_10 - Sub_Window_border, Sub_Window_y_10 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)
#     pygame.draw.rect(screen, BLACK, (Sub_Window_x_11 - Sub_Window_border, Sub_Window_y_11 - Sub_Window_border, Sub_Window_size + 2 * Sub_Window_border,Sub_Window_size + 2 * Sub_Window_border), Sub_Window_border)

#     # 绘图&开始按钮
#     Button_1_x = 70
#     Button_1_y = 730
#     Button_1 = Button(screen, BLACK, [Button_1_x, Button_1_y], Button_size)
#     Button_1.Update(screen, BLACK, 'Draw Sence')
#     # 重置场景按钮
#     Button_2 = Button(screen, BLACK, [Button_1.x, Button_1_y + Button_Gap_y], Button_size)
#     Button_2.Update(screen, BLACK, 'Reset Sence')


#     DesText('Reward', 820, 450, 80, Normal_Content_Height)
#     DesText('Ave Reward', 1100, 450, 80, Normal_Content_Height)

#     #绘制场景
#     Start,End,OBS = Drawing()

#     #开始执行
#     SLOWDOWN = False
#     SLOWDOWNTIME = 0.00
#     ratio = max(0.05,np.log10(10 * ((1 - SLOWDOWNTIME )**30))*100)
#     scores, eps_history = [], []
#     arrival_num = 0
#     max_score = 0


