/**
 * @file type.h
 * @brief 定义 brain 项目中用到的 struct 及 enum
 */
#pragma once

#include <string>
#include <vector>
#include <numeric>
#include <iterator>
#include <limits>
#include <rclcpp/rclcpp.hpp>

using namespace std;

/* ------------------ Struct ------------------------*/

// 球场尺寸信息, 所有平行于底线的是长度, 所有垂直于底线的是宽度, 与线的长度无关
struct FieldDimensions
{
    double length = 0.0;            // 球场长度
    double width = 0.0;             // 球场宽度
    double penaltyDist = 0.0;       // 罚球点距离底线的直线距离
    double goalWidth = 0.0;         // 球门的宽度
    double circleRadius = 0.0;      // 中圈的半径
    double penaltyAreaLength = 0.0; // 禁区的长
    double penaltyAreaWidth = 0.0;  // 禁区的宽
    double goalAreaLength = 0.0;    // 球门区的长
    double goalAreaWidth = 0.0;     // 球门区的宽
    double goalHeight = 0.0;
    double goalDepth = 0.0;
    double lineWidth = 0.0;
    double cornerArcRadius = 0.0;
    double markDiameter = 0.0;
    double borderWidth = 1.0;

    // The rules measure outer edges. Localization observes the axes of the paint.
    FieldDimensions lineCenters() const
    {
        FieldDimensions result = *this;
        result.length -= lineWidth;
        result.width -= lineWidth;
        result.penaltyAreaLength -= lineWidth;
        result.penaltyAreaWidth -= lineWidth;
        result.goalAreaLength -= lineWidth;
        result.goalAreaWidth -= lineWidth;
        result.circleRadius -= lineWidth / 2;
        result.penaltyDist -= lineWidth / 2;
        return result;
    }
};

// RoboCup HSL 2026 S-, M- and L-Fields, in metres. Goal sizes are clear openings.
const FieldDimensions FD_KIDSIZE{9.0, 6.0, 1.5, 1.8, 0.75, 2.0, 4.0, 1.0, 3.0,
                                 1.2, 0.7, 0.05, 0.0, 0.10};
const FieldDimensions FD_ADULTSIZE{14.0, 9.0, 2.0, 2.6, 1.5, 3.0, 6.0, 1.0, 4.0,
                                   1.8, 0.7, 0.05, 0.5, 0.10};
const FieldDimensions FD_ROBOLEAGUE{22.0, 14.0, 2.5, 2.6, 2.0, 3.5, 7.0, 1.0, 5.0,
                                    1.8, 1.0, 0.12, 1.0, 0.15};

// Pose2D, 记录平面上的一个点以及朝向
struct Pose2D
{
    double x = 0;
    double y = 0;
    double theta = 0; // rad, 从 x 轴正方向开始, 逆时针为正
};

// Point, 记录一个三维点
struct Point
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// Point2D, 记录一个二维点
struct Point2D
{
    double x = 0.0;
    double y = 0.0;
};

// BoundingBox
struct BoundingBox
{
    double xmin = 0.0;
    double xmax = 0.0;
    double ymin = 0.0;
    double ymax = 0.0;
};

// GameObject, 用于存储比赛中的重要实体信息，如 Ball, Goalpost 等。相比于 /detect 消息中的 detection::DetectedObject，它的信息更为丰富。
struct GameObject
{
    // --- 从 /detect 消息中获得 ---
    string label;                // 物体被识别为什么
    string color;                // 物体的颜色. 只用于 Opponent, 用于识别敌我
    BoundingBox boundingBox;     // 物体在摄像头中的识别框, 左上角为 0 点, 向右为 x, 向下为 y
    Point2D precisePixelPoint;   // 物体的精确像素点位置, 仅地面标志点有这一数据
    double confidence = 0.0;     // 识别的置信度, 对 obstacle 来说, 是大于 0 的数字, 代表障碍网格中高于阈值的点数
    bool fallen = false;         // 识别到的机器人是否可能倒地
    double fallenConfidence = 0.0; // 单帧倒地置信度 [0, 1]
    double uprightScore = 0.0;   // 多帧姿态证据: 正为站立, 负为倒地
    Point posToRobot;            // 物体在机器人本体坐标系的的位置, 位置为 2D, 忽略 z 值.
    Point obstacleLeftToRobot;   // 机器人障碍物左边界在地面坐标系的位置
    Point obstacleRightToRobot;  // 机器人障碍物右边界在地面坐标系的位置
    Point obstacleLeftToField;
    Point obstacleRightToField;
    bool obstacleFootprintValid = false;
    uint32_t obstacleSeenCount = 1;
    uint32_t obstacleMissedCount = 0;

    // --- 在 processDetectedObject 函数中计算获得 ---
    Point posToField;                                 // 物体在物体场坐标系的的位置, 位置为 2D, 忽略 z 值. x 向前, y 向左.
    double range = 0.0;                               // 物体距离机器人中心在物体场平面上的投影点的直线距离
    double pitchToRobot = 0.0, yawToRobot = 0.0;      // 物体相对于机器人正前方的 pitch 和 yaw, 单位 rad, 向下和向左为正
    rclcpp::Time timePoint;                           // 内部单调时钟时间戳 (用于过滤/记忆/预测)
    rclcpp::Time logTimePoint{0, 0, RCL_ROS_TIME};    // 原始 ROS/sim 采集时间戳 (用于 Rerun 时间轴对齐)

    // --- 通过各类不同对象的特殊处理获得, 只有部分对象有这些值 ---
    int id = -1;    // 识别出来的 id，-1 表示尚未识别
    string name;  // human readable id
    double idConfidence = 0.0; // id 识别的置信度 [0, 1] 区间,
    string info; // 用于存储额外的信息

    // 短时丢球时的可靠预测位置，仅由球路预测器维护。
    Point reliablePredictPosToField;
    Point reliablePredictPosToRobot;
};

// Line, 用 x0, y0, x1, y1 表示任意坐标系下的一条直线.
struct Line {
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
};

struct FieldLineRef {
    std::string name;
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0; // 两端点，单位：米
    bool isVertical = false;
};

// enum LineID {
//     LT, // left touch line
//     RT, // right touch line
//     M, // middle line
//     SB, // self bottom (goal line)
//     OB, // opposite bottom (goal line)
//     SGL, // self goal area left
//     SGH, // self goal area horizontal
//     SGR, // self goal area right
//     OGL, // opposite goal area left
//     OGH, // opposite goal area horizontal
//     OGR, // opposite goal area right
//     SPL, // self penalty area left
//     SPH, // self penalty area horizontal
//     SPR, // self penalty area right
//     OPL, // opposite penalty area left
//     OPH, // opposite penalty area horizontal
//     OPR // opoosite penalty area right
// };

enum class LineHalf {
    NA,
    Self,
    Opponent
};

enum class LineDir {
    NA,
    Horizontal,
    Vertical
};

enum class LineSide {
    NA,
    Left,
    Right
};

enum class LineType {
    NA,
    TouchLine,
    MiddleLine,
    GoalLine,
    GoalArea,
    PenaltyArea
};

// FieldLine 用于存储场地内的一条标线信息
struct FieldLine {
    Line posToField;
    Line posToRobot;
    Line posOnCam;
    rclcpp::Time timePoint;                           
    LineDir dir = LineDir::NA;
    LineHalf half = LineHalf::NA;
    LineSide side = LineSide::NA;
    LineType type = LineType::NA;
    double confidence = 0.0;
};

// 用于存储地图中地面标志点的理论位置信息
struct MapMarking {
    double x = 0.0;
    double y = 0.0;
    string type; // TCross | LCross | XCross | PenaltyPoint
    string name; // name 的规则为四位string, 如 LSCL, 第一位: L|T|X|P 代表 type, 第二位: S|M|O 代表半场, 第三位: L|M|R 代表左右, 第四位: B(boundary)|P(penalty area)|G(gaol area)|C(circle) 代表点所在的方形(或圆形)
};

// VisionBox 用于视野的范围
struct VisionBox {
    vector<double> posToField;
    vector<double> posToRobot;
    rclcpp::Time timePoint;                           // 物体被检测到的时间
};

struct TimestampedData {
    vector<double> data;
    rclcpp::Time timePoint;
};

// 起身
struct RobotRecoveryStateData {
    uint8_t state = 0; // IS_READY = 0, IS_FALLING = 1, HAS_FALLEN = 2, IS_GETTING_UP = 3,
    uint8_t is_recovery_available = 0; // 1 for available, 0 for not available
    uint8_t current_planner_index = 0;
};

// 用于存储队友间通讯
struct TMStatus {
    string role = "not initialized"; // triker, goal_keeper
    bool isAlive = false; // 是否在场上, 且没有在罚时中, 且通讯没有丢失
    bool ballDetected = false;
    bool ballLocationKnown = false;
    double ballConfidence = 0.;
    double ballRange = 0.;
    double cost = 0.; // 计算从当前状态到能踢到球的成本
    bool isLead = true; // 是否在控球状态
    bool isInVisualKick = false; // 是否正在执行视觉踢球，用于避免多机抢占动作
    Point ballPosToField;
    Pose2D robotPoseToField;
    double kickDir = 0.; // 预计的踢球方向
    double thetaRb = 0.; // 机器人到球的角度, field 坐标系
    int cmd = 0; // 最后一次发出的指令 
    int cmdId = 0; // 最后一次发出的指令 ID
    rclcpp::Time timeLastCom; // 最后一次通讯时间
    int passReceiverId = 0; // >0 when teammate is signaling an open-play pass to this player
    double passTargetX = 0.0;
    double passTargetY = 0.0;
    int lastPasserId = 0;
    int passChainCount = 0;
    double robotVelXToField = 0.0;
    double robotVelYToField = 0.0;
    bool hasRobotPoseSample = false;
    rclcpp::Time timeLastDirectBallObs; // Local reconstructed timestamp of teammate direct ball detection
};


enum class RobotRecoveryState {
    IS_READY = 0,
    IS_FALLING = 1,
    HAS_FALLEN = 2,
    IS_GETTING_UP = 3
};

enum class AssistSlot : uint8_t {
    UNASSIGNED = 0,
    COVER_MID = 1,
    SHADOW_SUPPORT = 2,
    ANCHOR_COVER = 3,
    WIDE_OUTLET = 4,
};

inline const char *assistSlotName(AssistSlot slot) {
    switch (slot) {
    case AssistSlot::COVER_MID: return "COVER_MID";
    case AssistSlot::SHADOW_SUPPORT: return "SHADOW_SUPPORT";
    case AssistSlot::ANCHOR_COVER: return "ANCHOR_COVER";
    case AssistSlot::WIDE_OUTLET: return "WIDE_OUTLET";
    case AssistSlot::UNASSIGNED:
    default:
        return "NONE";
    }
}

enum class AssistPhase : uint8_t {
    HOLD = 0,
    YIELD_LANE = 1,
    TRANSIT_SLOT = 2,
};

inline const char *assistPhaseName(AssistPhase phase) {
    switch (phase) {
    case AssistPhase::YIELD_LANE: return "YIELD_LANE";
    case AssistPhase::TRANSIT_SLOT: return "TRANSIT_SLOT";
    case AssistPhase::HOLD:
    default:
        return "HOLD";
    }
}
