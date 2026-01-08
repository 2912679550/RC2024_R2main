#ifndef MAIN_BTC_TREE_HPP
#define MAIN_BTC_TREE_HPP

static  const char* main_xml_tree = R"(
<root BTCPP_format="4">
    <BehaviorTree ID="MainTree">
        <Fallback name="root_fallback">
            
            <Sequence name="Sequence1">
                <isBallInJawOrBody name="Tree1"/>
                <waitingMCTS name="Tree2"/>
            </Sequence>

            <inStoreArea name="Tree3"/>

            <Sequence name="Sequence2">
                <Fallback name="Fallback1">
                    <isBallInCamA name="Tree4"/>
                    <isBallInKinect name="Tree5"/>
                </Fallback>
                <navToTarget name="Tree6"/>
            </Sequence>
            
        </Fallback>
    </BehaviorTree>
</root>
)";

#define PRINT_TREE_STATE

// 行为树节点状态
enum NODE_STATUS{
    BALL_IN_JAW = 0,
    WAITING_MCTS = 1,
    IN_STORE_AREA = 2,
    IS_BALL_IN_CAMA = 3,
    IS_BALL_IN_KINECT = 4,
    NAV_TO_TARGET = 5,
};

// 行为树节点字典，用于进入节点时打印状态
static const std::map<int, std::string> NODENAME={
    {BALL_IN_JAW, "isBallInJawOrBody"},
    {WAITING_MCTS, "waitingMCTS"},
    {IN_STORE_AREA, "inStoreArea"},
    {IS_BALL_IN_CAMA, "isBallInCamA"},
    {IS_BALL_IN_KINECT, "isBallInKinect"},
    {NAV_TO_TARGET, "navToTarget"},
};




#endif
