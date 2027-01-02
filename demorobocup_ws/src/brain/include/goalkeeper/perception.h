#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "goalkeeper/prediction.h"
#include "../types.h"

namespace goalkeeper {

struct HeadPose {
    double pitch = 0.0;
    double yaw = 0.0;
};

using GoalkeeperBallScan = std::array<HeadPose, 9>;

inline GoalkeeperBallScan goalkeeperBallScanWaypoints(
    double highPitch,
    double middlePitch,
    double lowPitch,
    double yawLimit)
{
    if (!std::isfinite(highPitch)) highPitch = 0.05;
    if (!std::isfinite(middlePitch)) middlePitch = 0.40;
    if (!std::isfinite(lowPitch)) lowPitch = 0.85;
    if (!std::isfinite(yawLimit)) yawLimit = 1.0;

    if (lowPitch < highPitch) std::swap(lowPitch, highPitch);
    middlePitch = std::clamp(middlePitch, highPitch, lowPitch);
    yawLimit = std::max(0.0, std::fabs(yawLimit));

    // Closed 9-point serpentine sweep: horizon & goal corners -> mid-field -> near feet.
    return {{
        {highPitch, +yawLimit},
        {highPitch, 0.0},
        {highPitch, -yawLimit},
        {middlePitch, -yawLimit},
        {lowPitch, -yawLimit},
        {lowPitch, 0.0},
        {lowPitch, +yawLimit},
        {middlePitch, +yawLimit},
        {middlePitch, 0.0},
    }};
}

inline double wrapPhase(double phase)
{
    if (!std::isfinite(phase)) return 0.0;
    phase = std::fmod(phase, 1.0);
    return phase < 0.0 ? phase + 1.0 : phase;
}

template <std::size_t N>
inline HeadPose closedWaypointPose(const std::array<HeadPose, N> &waypoints, double phase)
{
    static_assert(N >= 2, "a closed scan needs at least two waypoints");
    const double segmentPosition = wrapPhase(phase) * static_cast<double>(N);
    const std::size_t first = std::min(static_cast<std::size_t>(segmentPosition), N - 1);
    const std::size_t second = (first + 1) % N;
    const double progress = std::clamp(
        segmentPosition - static_cast<double>(first), 0.0, 1.0);
    constexpr double kPi = 3.14159265358979323846;
    const double eased = 0.5 - 0.5 * std::cos(kPi * progress);
    return {
        waypoints[first].pitch + (waypoints[second].pitch - waypoints[first].pitch) * eased,
        waypoints[first].yaw + (waypoints[second].yaw - waypoints[first].yaw) * eased,
    };
}

template <typename Evaluator>
inline double nearestScanPhase(Evaluator evaluate,
                               const HeadPose &current,
                               double pitchScale = 0.8,
                               double yawScale = 2.2,
                               std::size_t samples = 192)
{
    if (!std::isfinite(current.pitch) || !std::isfinite(current.yaw)) return 0.0;
    pitchScale = std::max(std::fabs(pitchScale), 0.05);
    yawScale = std::max(std::fabs(yawScale), 0.05);
    samples = std::max<std::size_t>(samples, 2);
    double bestPhase = 0.0;
    double bestDist = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < samples; ++i) {
        const double phase = static_cast<double>(i) / static_cast<double>(samples);
        const HeadPose cand = evaluate(phase);
        if (!std::isfinite(cand.pitch) || !std::isfinite(cand.yaw)) continue;
        const double d = std::hypot(
            (cand.pitch - current.pitch) / pitchScale,
            (cand.yaw - current.yaw) / yawScale);
        if (d < bestDist) {
            bestDist = d;
            bestPhase = phase;
        }
    }
    return bestPhase;
}

inline HeadPose rateLimitedHeadPose(const HeadPose &previous,
                                    const HeadPose &target,
                                    double dtSeconds,
                                    double maxPitchRate,
                                    double maxYawRate)
{
    if (!std::isfinite(target.pitch) || !std::isfinite(target.yaw)) return previous;
    if (!std::isfinite(previous.pitch) || !std::isfinite(previous.yaw)) return target;
    const double dt = std::max(0.0, dtSeconds);
    const double pitchStep = dt * std::max(0.0, maxPitchRate);
    const double yawStep = dt * std::max(0.0, maxYawRate);
    return {
        previous.pitch + std::clamp(target.pitch - previous.pitch, -pitchStep, pitchStep),
        previous.yaw + std::clamp(target.yaw - previous.yaw, -yawStep, yawStep),
    };
}

inline HeadPose clampHeadPose(const HeadPose &pose,
                              double pitchUp,
                              double pitchDown,
                              double yawRight,
                              double yawLeft)
{
    return {
        std::clamp(pose.pitch, std::min(pitchUp, pitchDown), std::max(pitchUp, pitchDown)),
        std::clamp(pose.yaw, std::min(yawRight, yawLeft), std::max(yawRight, yawLeft)),
    };
}

inline bool isObjectInFrontSector(const Point &posToRobot,
                                  double yawToRobot,
                                  double maxYawRad)
{
    return std::isfinite(posToRobot.x) &&
           std::isfinite(yawToRobot) &&
           posToRobot.x > 0.0 &&
           std::abs(yawToRobot) <= std::max(0.05, maxYawRad);
}

struct BallFilterConfig {
    double minConfidence = 50.0;
    bool frontBallFilterEnabled = true;
    double minRobotX = -0.05;
    double maxRobotX = 15.0;
    bool rejectOutsideField = true;
    bool rejectBehindOwnGoal = true;
    bool fieldFilterReady = false;
    FieldDimensions field{};
    double fieldMargin = 0.15;
    double ownGoalBackMargin = 0.10;

    bool continuityFilterEnabled = true;
    bool hasPreviousBall = false;
    Point previousBallField{};
    double previousBallAgeMsec = std::numeric_limits<double>::infinity();
    double continuityWindowMsec = 250.0;
    double maxSampleJump = 0.80;
    bool dynamicJumpFilterEnabled = true;
    double maxBallSpeed = 8.0;
    double jumpMargin = 0.08;
};

struct BallFilterOutput {
    int rawBestIndex = -1;
    bool rawBehind = false;
    int acceptedBestIndex = -1;

    int rejectedBehindCount = 0;
    int rejectedOutsideFieldCount = 0;
    int rejectedBehindOwnGoalCount = 0;
    int rejectedJumpCount = 0;
    double lastJumpDistance = 0.0;
    double lastJumpAllowed = 0.0;
    Point lastRejectedPoint{};
    double lastRejectedConfidence = 0.0;
};

inline BallFilterOutput filterGoalkeeperBallDetections(
    const std::vector<GameObject> &ballObjs,
    const BallFilterConfig &cfg)
{
    BallFilterOutput out{};
    const double halfLen = cfg.field.length / 2.0;
    const double halfWid = cfg.field.width / 2.0;
    const double ownGoalX = -halfLen;

    // Layer 1: Raw best ball (for behind-body recovery diagnostics only).
    double bestRawConf = -1.0;
    double bestRawRange = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(ballObjs.size()); ++i) {
        const auto &b = ballObjs[i];
        if (!std::isfinite(b.posToRobot.x) || !std::isfinite(b.posToRobot.y) ||
            !std::isfinite(b.range) || b.range < 0.0) {
            continue;
        }
        if (b.posToRobot.x < -0.5 || b.posToRobot.x > cfg.maxRobotX) continue;
        if (b.confidence < cfg.minConfidence) continue;
        if (b.confidence > bestRawConf + 1e-6 ||
            (std::abs(b.confidence - bestRawConf) <= 1e-6 && b.range < bestRawRange)) {
            bestRawConf = b.confidence;
            bestRawRange = b.range;
            out.rawBestIndex = i;
            out.rawBehind = (b.posToRobot.x < cfg.minRobotX);
        }
    }

    // Layer 2: Accepted frontal, in-field, continuous ball candidate.
    double bestAccConf = -1.0;
    double bestAccRange = std::numeric_limits<double>::infinity();
    const bool checkContinuity =
        cfg.continuityFilterEnabled &&
        cfg.hasPreviousBall &&
        std::isfinite(cfg.previousBallAgeMsec) &&
        cfg.previousBallAgeMsec >= 0.0 &&
        cfg.previousBallAgeMsec <= std::clamp(cfg.continuityWindowMsec, 100.0, 250.0);

    for (int i = 0; i < static_cast<int>(ballObjs.size()); ++i) {
        const auto &b = ballObjs[i];
        if (!std::isfinite(b.posToRobot.x) || !std::isfinite(b.posToRobot.y) ||
            !std::isfinite(b.posToField.x) || !std::isfinite(b.posToField.y) ||
            !std::isfinite(b.range) || b.range < 0.0) {
            continue;
        }
        if (b.posToRobot.x < -0.5 || b.posToRobot.x > cfg.maxRobotX) continue;
        if (b.confidence < cfg.minConfidence) continue;

        if (cfg.frontBallFilterEnabled && b.posToRobot.x < cfg.minRobotX) {
            ++out.rejectedBehindCount;
            out.lastRejectedPoint = b.posToRobot;
            out.lastRejectedConfidence = b.confidence;
            continue;
        }
        if (cfg.rejectOutsideField && cfg.fieldFilterReady) {
            if (std::abs(b.posToField.x) > halfLen + cfg.fieldMargin ||
                std::abs(b.posToField.y) > halfWid + cfg.fieldMargin) {
                ++out.rejectedOutsideFieldCount;
                out.lastRejectedPoint = b.posToField;
                out.lastRejectedConfidence = b.confidence;
                continue;
            }
        }
        if (cfg.rejectBehindOwnGoal && cfg.fieldFilterReady) {
            if (b.posToField.x < ownGoalX - cfg.ownGoalBackMargin) {
                ++out.rejectedBehindOwnGoalCount;
                out.lastRejectedPoint = b.posToField;
                out.lastRejectedConfidence = b.confidence;
                continue;
            }
        }
        if (checkContinuity) {
            const double jump = std::hypot(
                b.posToField.x - cfg.previousBallField.x,
                b.posToField.y - cfg.previousBallField.y);
            const double allowed = computeAllowedSampleJump(
                cfg.previousBallAgeMsec / 1000.0,
                cfg.maxSampleJump,
                cfg.dynamicJumpFilterEnabled,
                cfg.maxBallSpeed,
                cfg.jumpMargin);
            if (jump > allowed) {
                ++out.rejectedJumpCount;
                out.lastJumpDistance = jump;
                out.lastJumpAllowed = allowed;
                out.lastRejectedPoint = b.posToField;
                out.lastRejectedConfidence = b.confidence;
                continue;
            }
        }

        if (b.confidence > bestAccConf + 1e-6 ||
            (std::abs(b.confidence - bestAccConf) <= 1e-6 && b.range < bestAccRange)) {
            bestAccConf = b.confidence;
            bestAccRange = b.range;
            out.acceptedBestIndex = i;
        }
    }

    return out;
}

struct MonocularAerialConfig {
    bool enabled = true;
    double camPixX = 640.0;
    double camPixY = 480.0;
    double camAngleXRad = 1.0821; // ~62 deg
    double camAngleYRad = 0.8378; // ~48 deg
    double fxOverride = 0.0;      // optional calibrated fx (px); <=0 derives from camAngleXRad
    double fyOverride = 0.0;      // optional calibrated fy (px); <=0 derives from camAngleYRad
    double cameraHeightZ = 1.05;
    double ballDiameterM = 0.22;
    double borderMarginPx = 8.0;
    double minPixelDiameter = 12.0;
    double minAspectRatio = 0.55;
    double maxScaleRatioTrigger = 0.66;
    double minAerialZ = 0.34;
    double maxAerialZ = 1.65;
};

struct MonocularAerialResult {
    bool corrected = false;
    double correctedRobotX = 0.0;
    double correctedRobotY = 0.0;
    double estimatedZ = 0.11;
    double scaleRatio = 1.0;
};

// Monocular RGB-only (RoboCup legal, zero depth sensor) aerial ball correction.
// When a ball is airborne (z > R), ground-plane ray intersection projects it too far
// away along the camera ray. Comparing apparent pixel diameter against ground range
// recovers the ray scale factor s = r_size / r_ground and estimates z.
inline MonocularAerialResult correctMonocularAerialBall(
    const BoundingBox &bbox,
    const Point &groundPosToRobot,
    const MonocularAerialConfig &cfg)
{
    MonocularAerialResult out{};
    out.correctedRobotX = groundPosToRobot.x;
    out.correctedRobotY = groundPosToRobot.y;
    const double ballRadius = 0.5 * std::max(0.10, cfg.ballDiameterM);
    out.estimatedZ = ballRadius;

    if (!cfg.enabled ||
        !std::isfinite(groundPosToRobot.x) ||
        !std::isfinite(groundPosToRobot.y) ||
        groundPosToRobot.x <= 0.15) {
        return out;
    }

    const double w = bbox.xmax - bbox.xmin;
    const double h = bbox.ymax - bbox.ymin;
    if (!std::isfinite(w) || !std::isfinite(h) || w <= 1.0 || h <= 1.0) {
        return out;
    }

    // Require full unclipped ball inside image borders to avoid truncated diameter bias.
    const double m = std::max(0.0, cfg.borderMarginPx);
    if (bbox.xmin < m || bbox.ymin < m ||
        bbox.xmax > cfg.camPixX - m || bbox.ymax > cfg.camPixY - m) {
        return out;
    }

    const double pxDiam = 0.5 * (w + h);
    const double aspect = std::min(w, h) / std::max(w, h);
    if (pxDiam < cfg.minPixelDiameter || aspect < cfg.minAspectRatio) {
        return out;
    }

    const double tanHalfX = std::tan(0.5 * std::clamp(cfg.camAngleXRad, 0.2, 2.5));
    const double tanHalfY = std::tan(0.5 * std::clamp(cfg.camAngleYRad, 0.2, 2.5));
    if (tanHalfX <= 1e-4 || tanHalfY <= 1e-4) {
        return out;
    }
    const double fx = cfg.fxOverride > 1.0 ? cfg.fxOverride : (cfg.camPixX / (2.0 * tanHalfX));
    const double fy = cfg.fyOverride > 1.0 ? cfg.fyOverride : (cfg.camPixY / (2.0 * tanHalfY));

    const double camZ = std::max(0.35, cfg.cameraHeightZ);
    const double dzGround = std::max(0.15, camZ - ballRadius);
    const double rGround = std::sqrt(
        groundPosToRobot.x * groundPosToRobot.x +
        groundPosToRobot.y * groundPosToRobot.y +
        dzGround * dzGround);
    // Anisotropic focal length support (e.g., T1 fx=349.5, fy=467.3 at 640x480)
    const double rSize = 0.5 * ((fx * cfg.ballDiameterM) / w + (fy * cfg.ballDiameterM) / h);
    if (!std::isfinite(rGround) || !std::isfinite(rSize) || rGround <= 0.30 || rSize <= 0.20) {
        return out;
    }

    const double s = rSize / rGround;
    out.scaleRatio = s;
    if (s >= cfg.maxScaleRatioTrigger) {
        return out;
    }

    const double zEst = camZ - s * dzGround;
    if (zEst < cfg.minAerialZ || zEst > cfg.maxAerialZ) {
        return out;
    }

    const double safeScale = std::clamp(s, 0.15, 0.95);
    out.corrected = true;
    out.correctedRobotX = groundPosToRobot.x * safeScale;
    out.correctedRobotY = groundPosToRobot.y * safeScale;
    out.estimatedZ = zEst;
    return out;
}

inline double minRobotClearanceToSegment(const Point2D &origin,
                                         const Point2D &target,
                                         const std::vector<Point2D> &robots,
                                         double minOriginDist = 0.35,
                                         double maxOriginDist = 3.50,
                                         double minTargetClearance = 0.28)
{
    const double dx = target.x - origin.x;
    const double dy = target.y - origin.y;
    const double segLen = std::hypot(dx, dy);
    if (!std::isfinite(segLen) || segLen < std::max(0.40, minOriginDist + minTargetClearance)) {
        return std::numeric_limits<double>::infinity();
    }
    const double ux = dx / segLen;
    const double uy = dy / segLen;
    const double maxProj = std::min(maxOriginDist, segLen - minTargetClearance);
    double minPerp = std::numeric_limits<double>::infinity();
    for (const auto &r : robots) {
        if (!std::isfinite(r.x) || !std::isfinite(r.y)) continue;
        const double rx = r.x - origin.x;
        const double ry = r.y - origin.y;
        const double proj = rx * ux + ry * uy;
        if (proj < minOriginDist || proj > maxProj) continue;
        const double perp = std::abs(rx * (-uy) + ry * ux);
        minPerp = std::min(minPerp, perp);
    }
    return minPerp;
}

inline bool isSegmentOccludedByAnyRobot(const Point2D &origin,
                                        const Point2D &target,
                                        const std::vector<Point2D> &robots,
                                        double occluderRadius = 0.32,
                                        double minOriginDist = 0.35,
                                        double maxOriginDist = 3.50,
                                        double minTargetClearance = 0.28)
{
    const double clearance = minRobotClearanceToSegment(
        origin, target, robots, minOriginDist, maxOriginDist, minTargetClearance);
    return std::isfinite(clearance) && clearance <= std::max(0.05, occluderRadius);
}

inline bool isBoundingBoxOccludedByAny(const BoundingBox &ballBox,
                                       const std::vector<BoundingBox> &robotBoxes,
                                       double minOverlapFrac = 0.25)
{
    const double bw = std::max(0.0, ballBox.xmax - ballBox.xmin);
    const double bh = std::max(0.0, ballBox.ymax - ballBox.ymin);
    const double ballArea = bw * bh;
    if (!std::isfinite(ballArea) || ballArea < 1.0) return false;
    for (const auto &rb : robotBoxes) {
        const double ix1 = std::max(ballBox.xmin, rb.xmin);
        const double iy1 = std::max(ballBox.ymin, rb.ymin);
        const double ix2 = std::min(ballBox.xmax, rb.xmax);
        const double iy2 = std::min(ballBox.ymax, rb.ymax);
        const double inter = std::max(0.0, ix2 - ix1) * std::max(0.0, iy2 - iy1);
        if (inter / ballArea >= minOverlapFrac) {
            return true;
        }
    }
    return false;
}

inline HeadPose computeFocusedSearchHeadPose(double centerYaw,
                                             double elapsedSec,
                                             double searchPitchHigh,
                                             double searchPitchMiddle,
                                             double yawLimit,
                                             double halfSpanRad = 0.48,
                                             double periodSec = 1.15)
{
    const double safeLimit = std::max(0.10, std::abs(yawLimit));
    const double safeCenter = std::isfinite(centerYaw)
        ? std::clamp(centerYaw, -safeLimit, safeLimit)
        : 0.0;
    constexpr double kTwoPi = 6.28318530717958647692;
    const double phase = kTwoPi * std::max(0.0, elapsedSec) / std::max(0.40, periodSec);
    const double yaw = std::clamp(
        safeCenter + std::max(0.05, halfSpanRad) * std::sin(phase),
        -safeLimit,
        safeLimit);
    const double pHigh = std::isfinite(searchPitchHigh) ? searchPitchHigh : 0.0;
    const double pMid = std::isfinite(searchPitchMiddle) ? searchPitchMiddle : 0.20;
    const double pitch = 0.5 * (pHigh + pMid) + 0.5 * (pMid - pHigh) * std::cos(phase);
    return {pitch, yaw};
}

} // namespace goalkeeper
