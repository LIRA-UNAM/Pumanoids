#pragma once

#include <chrono>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <std_msgs/msg/header.hpp>
#ifdef BRAIN_ENABLE_RERUN
#include <rerun.hpp>
#endif
#include "types.h"


class Brain; // 向前声明

using namespace std;

/**
 * rerun log 相关的操作放到这个库里进行
 * 如果有些重复性的日志需要打印，可以把函数封装在这个类里
 */
class BrainLog
{
public:
    /**
     * 构造函数里只初始化对象，并设置 enabled 为 false
     */
    BrainLog(Brain *argBrain);

    // 往 rerun log 输出静态日志, 如场地标线等.
    void prepare();

    // 向 rerun log 写入静态内容, 如球场标线等
    void logStatics();

    // 设置当前时间
    void setTimeNow();

    // 手动设置时间
    void setTimeSeconds(double seconds);

    // 使用 ROS 消息头的采集时间戳对齐 Rerun 时间轴；头无效时显式回退到节点 ROS 时钟
    void setTimeFromHeader(const std_msgs::msg::Header &header);

    // Rerun 日志是否已开启，便于调用方跳过高开销可视化构造
    bool enabled() const { return enable_log_tcp || enable_log_file; }

    // 按通道限频；max_hz <= 0 表示不限频
    bool shouldLog(std::string_view throttle_key, double max_hz);

    template <typename... Ts>
    inline void logThrottled(
        std::string_view throttle_key,
        double max_hz,
        string_view entity_path,
        const Ts &...archetypes_or_collections)
    {
        if (shouldLog(throttle_key, max_hz)) {
            log(entity_path, archetypes_or_collections...);
        }
    }

    // 暴露 rerun::RecordingStream 一样的接口
    template <typename... Ts>
    inline void log(string_view entity_path, const Ts &...archetypes_or_collections) const
    {
#ifdef BRAIN_ENABLE_RERUN
        if (!enabled()) {
            return;
        }
        if (enable_log_tcp) {
            log_tcp.log(entity_path, archetypes_or_collections...);
        }

        if (enable_log_file) {
            log_file.log(entity_path, archetypes_or_collections...);
        }
#else
        (void)entity_path;
        ((void)archetypes_or_collections, ...);
#endif
    }

    // 在 img log 上直观地展示信息. 会在 img 外 padding 像素外画一个 color 颜色的框, 并在下方标注 text 文字
    void logToScreen(string logPath, string text, u_int32_t color, double padding = 0.0);

    void logRobot(string logPath, Pose2D pose, u_int32_t color, string label = "", bool draw2mCircle = false);

    void logBall(string logPath, Point pos, u_int32_t color, bool detected, bool known);

#ifdef BRAIN_ENABLE_RERUN
    rerun::LineStrip2D circle (float x, float y, float r, int nSeg = 36);
    rerun::LineStrip2D crosshair(float x, float y, float r);
#endif

    // 调用后, 会将 log stream 到新的文件, 以防止 log 文件过大, 无法读取.
    void updateLogFilePath();

private:
    Brain *brain;
    bool enable_log_tcp = false;
    bool enable_log_file = false;
#ifdef BRAIN_ENABLE_RERUN
    rerun::RecordingStream log_tcp;
    rerun::RecordingStream log_file;
#endif
    std::mutex rate_limit_mutex_;
    std::unordered_map<std::string, std::chrono::steady_clock::time_point> last_log_times_;
};