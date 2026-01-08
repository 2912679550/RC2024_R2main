# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =
# Author: Vulcan_wzy
# Date: 2024-2-28
# Version: 1.0
# Description: This module is used to process the policy player.
# = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = = =

import random
import math 
import numpy as np
from game_board.game_board import EMPTY, RED_BALL,BLUE_BALL,GAME_BOARD
from policy_player.policy_player import POLICY_PLAYER
# from memory_profiler import profile

# ! 宏定义，用于开关树搜索过程中的记录功能
LOGGER = False
if LOGGER:
    from matplotlib import pyplot as plt
    

class NODE:
    # * 初始化节点,注意这里的ballType指的是当前节点要放的球的颜色
    # * 注意：V3.0以后NODE的move不再代表可以放球的位置，而是代表放球的球框种类序号
    def __init__(self, state , ballType = RED_BALL ,level = 1,parent = None,parentMove = None):
        self.state = state
        self.parent = parent            # 父节点的引用
        self.parentMove = parentMove    # 父节点到当前节点进行的动作，3.0版本以后指的是0~5的种类号
        self.node_ballType = ballType   # 当前节点要放的球的颜色
        # 子节点相关
        self.children = []              # 子节点的引用列表
        self.num_children = 0           # 子节点的数量，主要用于LOG记录，以空间换时间（不用每次都计数子节点列表）
        # 计算得分相关
        self.level = level              # 当前节点的深度，4.0版本以后改为当前状态球的总数，所以理论上level = 0 ~ 15
        self.visits = 1                 # 访问次数
        self.value = 0                  # 得分，没有乘以求颜色筛选的因子，可以理解为一种纯粹的得分值，
                                        # 类似于从第三方视角出发的评价分数，第三方只想要游戏尽快结束，不考虑谁获胜
        # ===============================
        # 0️⃣球框中没有球
        # 1️⃣球框中有一个球，且底球是己方球
        # 2️⃣球框中有一个球，且底球是对方球
        # 3️⃣球框中有两个球，一个对方球一个己方球
        # 4️⃣球框中有两个球，两个都是己方球
        # 5️⃣球框中有两个球，两个都是对方球
        self.storeKindList = [-1] * 6 # TODO 存储的是地址号
        # 在创建节点时自动筛选出可以放球的位置，也即对应了该节点的子节点数量
        self.move = []  # TODO 存储的是种类号
        self.expendedMoves = []
        # self.able_2_move()
        self.store_kind_judge()
    
    # * 用于判断当前状态有哪些类型的可以放球的球框，同时将相应种类的最后一个球框的序号存储在branKindList中对应的地址位置处
    def store_kind_judge(self):
        for storeNum in range(5):
            # 球框是满的
            if self.state[storeNum * 3 + 2] != EMPTY:
                continue
            # 0️⃣球框是空的
            if self.state[storeNum * 3 + 0] == EMPTY:
                self.storeKindList[0] = storeNum
                continue
            # 球框中有一个球
            if self.state[storeNum * 3 + 1] == EMPTY:
                # 1️⃣球框中有一个球，且底球是己方球
                if self.state[storeNum * 3 + 0] == self.node_ballType:
                    self.storeKindList[1] = storeNum
                    continue
                # 2️⃣球框中有一个球，且底球是对方球
                else:
                    self.storeKindList[2] = storeNum
                    continue
            # 球框中有两个球
            else:
                # 3️⃣一个己方球一个对方球,两个球不一样就可以判定
                if self.state[storeNum * 3 + 0] != self.state[storeNum * 3 + 1]:
                    self.storeKindList[3] = storeNum
                    continue
                # 4️⃣两个都是己方球
                if self.state[storeNum * 3 + 0] == self.node_ballType and self.state[storeNum * 3 + 1] == self.node_ballType:
                    self.storeKindList[4] = storeNum
                    continue
                # 5️⃣两个都是对方球
                else:
                    self.storeKindList[5] = storeNum
                    continue
        # for循环结束，球的种类筛选完毕，生成move列表
        for i in range(6):
            if self.storeKindList[i] != -1:
                self.move.append(i)
    
    # # * 筛选出可以放球的位置，务必确保不要外部调用这个函数，执行一次之后move中就已经存储了可以放球的位置 (V3.0 not use)
    # def able_2_move(self):
    #     for i in range(5):
    #         if self.state[i *3 + 2] == EMPTY:
    #             self.move.append(i)
    
    def add_child(self, child_state):
        child = NODE(child_state , ballType = -self.node_ballType , level= self.level + 1 , parent=self,parentMove = self.expendedMoves[-1])
        self.children.append(child)
        self.num_children += 1
        return child
    
    def update(self, reward):
        self.visits += 1
        self.value += reward
    
    def fully_expanded(self):
        # return self.children.__len__() == self.move.__len__()
        return self.num_children == self.move.__len__()
    
# ! ============================================================================================
class MCTS_PLAYER:
    def __init__(self, rootState, ballType = RED_BALL ,budget = 10000):
        self.root = NODE(rootState,ballType = ballType)
        self.ballType = ballType
        self.budget = budget
        self.num_now = 0
        # self.defaultPolicyList = [1,2,3,4]
        # self.defaultPolicyProbabilities = [0.15 , 0.1 , 0.2 , 0.55]
        # self.defaultPolicyList = [2,3,4]
        self.defaultPolicyList = [1,3,4]                        # 存储预演策略的策略类型列表
        self.defaultPolicyProbabilities = [0.05, 0.05 , 0.9]    # 存储预演策略的概率列表
        if LOGGER:
            self.levelNum = [0] * 16                            # 存储每一层level的节点数量，level = 0 ~ 15，共16层
            self.chooseChildLevel = []                          # 存储每一次选择的子节点的level
        # self.defaultPolicyProbabilities = [0.15,0.15 , 0.7]
    
    # * 获取输出信息
    def get_output(self,node,printFlag = True):
        # 返回详细信息
        bestValue = -float('inf')
        bestChildren = []
        
        kindList = []
        kindValueList = []
        
        # 存储当前状态每一个可以放球的球框的信息
        for i in range(node.children.__len__()):
            c = node.children[i]
            # 描述节点的“经验”
            score = c.value / c.visits * node.node_ballType

            # 存储每一个子节点对应的父节点动作与得分
            kindList.append(c.parentMove)
            kindValueList.append(score)
            
            if score == bestValue:
                bestChildren.append(c.parentMove)
            if score > bestValue:
                bestValue = score
                bestChildren = [c.parentMove]
        
        # 将kindValueList中的所有值归一化到[0,1]之间
        if kindValueList.__len__() == 1:
            kindValueList = [1]
        else:
            if np.max(kindValueList) != np.min(kindValueList):
                kindValueList = np.array(kindValueList)
                kindValueList = (kindValueList - np.min(kindValueList)) / (np.max(kindValueList) - np.min(kindValueList))
            else:
                kindValueList = [1] * kindValueList.__len__()
        
        # 选择最优的放球种类
        kindChoice = random.choice(bestChildren)
        moveKindList = []   # 存储与kindChoice对应的放球位置
        moveList = []       # 存储所有可以放球的位置
        moveValueList = []  # 存储所有可以放球的位置的得分
        
        
        # 遍历每一个球框，贴标签保存对应得分
        for i in range(5):
            kind = -1
            # 判断种类
            if node.state[i * 3 + 2] != EMPTY:      # 球框是满的
                kind = -1
            elif node.state[i * 3 + 0] == EMPTY:    # 0️⃣球框中没有球
                kind = 0
            elif node.state[i * 3 + 1] == EMPTY:    # 球框中有一个球
                if node.state[i * 3 + 0] == node.node_ballType:
                    kind = 1              # 1️⃣球框中有一个球，且底球是己方球
                else:
                    kind = 2              # 2️⃣球框中有一个球，且底球是对方球
            else:                                   # 球框中有两个球
                if node.state[i * 3 + 0] != node.state[i * 3 + 1]:
                    kind = 3              # 3️⃣球框中有两个球，一个对方球一个己方球
                elif node.state[i * 3 + 0] == node.node_ballType and node.state[i * 3 + 1] == node.node_ballType:
                    kind = 4              # 4️⃣球框中有两个球，两个都是己方球
                else:
                    kind = 5              # 5️⃣球框中有两个球，两个都是对方球
            # 判断得分
            if kind != -1:
                # 通过kindList和kindValueList中的信息，找到对应的得分
                score = kindValueList[kindList.index(kind)]
                # 存储
                moveList.append(i)
                moveValueList.append(score)
            else:
                moveList.append(i)
                moveValueList.append(-10)
            if kind == kindChoice:
                moveKindList.append(i)
        

        # 随机选择放球种类对应的放球位置
        moveChoice = random.choice(moveKindList)
        if printFlag:
            print("kindChoice: ",kindChoice)
            print("moveKindList: ",moveKindList)
        
        returnList = [
            moveChoice,
            moveList,
            moveValueList
            ]
        return returnList
    
    # * 集中绘制树的一些信息
    def plotTree(self):
        if LOGGER:
            # 设置绘图窗口的大小
            plt.figure(figsize=(14,6))
            # TODO 绘制levelNum列表柱状图并标注每条柱的数量
            plt.subplot(1,2,1)
            # 竖向分布的柱状图
            # plt.bar(range(16),self.levelNum)
            # plt.title("Level - Num")
            # plt.xlabel("Level")
            # plt.ylabel("Num")
            # plt.xlim(-1,16)
            # plt.ylim(0,800)
            # for i in range(16):
            #     plt.text(i,self.levelNum[i],self.levelNum[i],ha='center',va='bottom')
            # plt.show()
            
            # 横向分布的柱状图
            plt.barh(range(16), self.levelNum)
            plt.title("Level - Num")
            plt.xlabel("Num")
            plt.xlim(0,round(max(self.levelNum)*1.2))
            plt.ylabel("Level")
            for i in range(16):
                plt.text(self.levelNum[i], i, self.levelNum[i], ha='left', va='center')
            
            
            # TODO 绘制chooseChildLevel散点图
            # plt.figure()
            plt.subplot(1,2,2)
            plt.scatter(range(self.num_now),self.chooseChildLevel,s=0.8)
            # 获取这次推理最深的节点level
            for i in range(15,-1,-1):
                if self.levelNum[i] > 0:
                    maxLevel = i
                    break
            # 查找第一次出现的最深level时的迭代次序
            for i in range(self.num_now):
                if self.chooseChildLevel[i] == maxLevel:
                    maxNum = i
                    break
            # 绘制第一次到达最深level的垂直线,并标注此时的迭代次序值
            plt.axvline(x=maxNum,ls="--",c="r",linewidth=0.5)
            plt.text(maxNum,maxLevel,'( '+str(maxNum)+' , '+str(maxLevel)+' )',ha='center',va='bottom')
            plt.title("Choose Child Level")
            plt.xlabel("Times")
            plt.ylabel("Level")
            plt.xlim(-500,round(self.budget*1.2))
            plt.ylim(-1,16)
            
            # 设置tight layout
            plt.tight_layout()
            
            plt.show()
            
            
    
    # * 搜索总策略
    # @profile
    def ucb_search(self, rootState = None, ballType = None , printFlag = True, returnList = False):
        if ballType is not None:
            self.ballType = ballType
        if rootState is not None:
            levelNow = rootState.count(RED_BALL) + rootState.count(BLUE_BALL)
            if LOGGER:
                self.levelNum = [0] * 16        # 重置levelNum
                self.levelNum[levelNow] += 1    # 计数根节点的level
                self.chooseChildLevel = []
                # 关闭当前的绘图窗口
                plt.close()
            self.root = NODE(rootState,ballType = self.ballType,level=levelNow)
        self.num_now = 0 # 清空内部计数
        
        # ! 开始搜索
        for i in range(self.budget):
            self.num_now += 1
            # 1. 选择
            node = self.tree_policy(self.root)
            # 2. 扩展
            reward = self.default_policy(node)
            # 3. 回溯
            self.backup(node,reward)
        # ! 搜索结束
        
        # 返回最优的子节点
        childSelect = self.get_output(self.root , printFlag)
        if childSelect is not None:
            if printFlag:
                # 打印选取的动作
                print("Now select: ",childSelect[0])
                # 打印当前可以执行的动作
                print("Now can move: ",childSelect[1])
                # 打印每个动作的得分
                print("Move Value: ",childSelect[2])
            if returnList == True:
                return childSelect[2]
            else : return childSelect[0]
        print("Warning: ucb_search return None")
    
    # * 树策略
    def tree_policy(self,node):
        
        # 如果节点有可以放球的位置，说明不是叶子节点
        while node.move.__len__() > 0:
            # ! 直接拓展
            # if node.fully_expanded():
            #     node = self.best_child(node,1.0)
            # else:
            #     # 进入else说明一定会有一个新节点被创建，所以levelNum需要更新
            #     if LOGGER:
            #         self.levelNum[node.level + 1] += 1
            #         self.chooseChildLevel.append(node.level + 1)
            #     return self.expand(node)
            # ! 概率拓展
            # 尝试拓展
            if node.children.__len__() == 0:
                if LOGGER:
                        self.levelNum[node.level + 1] += 1
                        self.chooseChildLevel.append(node.level + 1)
                return self.expand(node)
            # 防止树过度横向扩展，引入探索因子，一定的概率只在当前的子节点中选择
            elif random.uniform(0,1) < 0.5:
                node = self.best_child(node,1.0)
            else:
                if node.fully_expanded():
                    node = self.best_child(node,1.0)
                else:
                    if LOGGER:
                        self.levelNum[node.level + 1] += 1
                        self.chooseChildLevel.append(node.level + 1)
                    return self.expand(node)
        # 如果节点没有可以放球的位置，说明是叶子节点
        if LOGGER:
            # self.levelNum[node.level] += 1
            self.chooseChildLevel.append(node.level)
        return node
    
    # * 默认预演策略
    def default_policy(self,nodeStart):
        # 先拷贝一份状态
        stateInner = nodeStart.state.copy()
        # ! 从此处开始的模拟对局涉及到的对象完全与输入节点无关，创建了一个临时的内部对局
        # 通过拷贝的状态创建内部游戏板
        gameBoardInner = GAME_BOARD(stateInner)
        # 创建交替颜色
        ballTypeInit = nodeStart.node_ballType
        # 创建初始策略体目前先使用随机策略
        policyPlayerInner = POLICY_PLAYER(ballTypeInit,gameBoardInner)
        # 创建预演深入程度计数器
        defaultCount = 0
        # 根据defaultPolicyProbabilities中的概率选择策略
        policyChoice = np.random.choice(self.defaultPolicyList,1,p=self.defaultPolicyProbabilities)
        changeColor = True
        while gameBoardInner.win_judge() == EMPTY:
            move = policyPlayerInner.move(gameBoardInner, policyChoice ,ballTypeInit)
            if move != -1:
                gameBoardInner.add_ball(move,ballTypeInit)
                # 引入微小的随机概率0.08，放球之后不交换颜色
                if changeColor:
                    if random.uniform(0,1) > 0.15 :  
                        ballTypeInit = - ballTypeInit
                    else:
                        changeColor = False
                else:
                    changeColor = True
                    ballTypeInit = - ballTypeInit
                # 成功放出一个球，说明对局深入一步，增加对局深度
                defaultCount = defaultCount + 1
        # 循环退出，说明游戏结束
        # 获取胜利因子
        reward_win = gameBoardInner.win_judge()
        # ! 内部对局的使用完全结束
        # 计算level因子,这里的7和2.5是在matlab中绘图选出来的超参数
        reward_level = 1 / math.log( (defaultCount + nodeStart.level)/6 + 2.5)
        # 计算最终reward
        reward = reward_win * reward_level
        return reward
        
        
    # * 依据经验公式选择子节点
    def best_child(self,node,exploration,returnList = False):
        bestValue = -float('inf')
        bestChildren = []
        for c in node.children:
            # 描述节点的“经验”
            exploit = c.value / c.visits * node.node_ballType
            # 描述探索节点的“兴趣”
            explore = math.sqrt(2.0 * math.log(node.visits) / float(c.visits))
            score = exploit + exploration * explore
            # 刷新或重新覆写最优节点的得分以及队列
            if score == bestValue:
                bestChildren.append(c)
            if score > bestValue:
                bestValue = score
                bestChildren = [c]
        if bestChildren.__len__() == 0:
            print("Warning: bestChildren is empty")
            return None
        # 返回最优的子节点的引用
        return random.choice(bestChildren)
    
    # * 节点拓展
    def expand(self,node):
        # 获取可以放球的种类号
        moveList = []
        for i in node.move:
            if i not in node.expendedMoves:
                moveList.append(i)
        # 选择moveList中间的种类号
        # move = moveList[int(len(moveList)/2)]
        #  随机选择一个种类号
        move = random.choice(moveList)
        # 为了使children与move的顺序一一对应，这里选择第一个位置
        # move = moveList[0]
        
        node.expendedMoves.append(move) # 存储选择的种类号
        new_state = node.state.copy() # 创建新的状态
        storeNum = node.storeKindList[move] # 获取种类号对应的地址号
        # 放球
        for i in range(3):
            if new_state[storeNum * 3 + i] == EMPTY:
                new_state[storeNum * 3 + i] = node.node_ballType
                break
        # add_child函数内部通过copy的方式自动创建一个全新的节点
        node.add_child(new_state)
        # 返回刚刚创建的子节点的引用
        return node.children[-1]
    
    # * 回溯
    def backup(self,node,reward):
        while node != None:
            node.visits += 1
            node.value += reward
            node = node.parent
        return






