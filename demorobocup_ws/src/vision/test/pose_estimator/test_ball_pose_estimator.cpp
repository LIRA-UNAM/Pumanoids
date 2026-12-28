#include <gtest/gtest.h>

#include <array>
#include <tuple>

#include "booster_vision/pose_estimator/pose_estimator.h"

namespace booster_vision {
namespace {

TEST(BallPoseEstimatorTest, AppliesConfiguredXYCompensationOnly) {
    const Intrinsics intrinsics(100.0f, 100.0f, 50.0f, 50.0f);
    BallPoseEstimator uncompensated_estimator(intrinsics);
    BallPoseEstimator compensated_estimator(intrinsics);

    YAML::Node uncompensated_config;
    uncompensated_estimator.Init(uncompensated_config);

    YAML::Node compensated_config;
    compensated_config["x_compensation"] = 0.12f;
    compensated_config["y_compensation"] = -0.08f;
    compensated_estimator.Init(compensated_config);

    // The camera is one metre above the ground and looks downward.
    const Pose camera_to_base(0.0f, 0.0f, 1.0f, 0.0f, CV_PI, 0.0f);
    DetectionRes detection;
    detection.bbox = cv::Rect(40, 40, 20, 20);

    const auto uncompensated =
        uncompensated_estimator.EstimateByColor(camera_to_base, detection, cv::Mat())
            .getTranslationVec();
    const auto compensated =
        compensated_estimator.EstimateByColor(camera_to_base, detection, cv::Mat())
            .getTranslationVec();

    EXPECT_NEAR(compensated[0] - uncompensated[0], 0.12f, 1e-5f);
    EXPECT_NEAR(compensated[1] - uncompensated[1], -0.08f, 1e-5f);
    EXPECT_NEAR(compensated[2], uncompensated[2], 1e-5f);
}

TEST(BallPoseEstimatorTest, IntersectsBBoxCenterRayWithConfiguredBallHeight) {
    const Intrinsics intrinsics(100.0f, 100.0f, 50.0f, 50.0f);
    const Pose camera_to_base(0.0f, 0.0f, 1.0f, 0.0f, CV_PI, 0.0f);
    DetectionRes detection;
    detection.bbox = cv::Rect(50, 50, 20, 20);

    struct BallCase {
        int size;
        float radius;
    };
    const std::array<BallCase, 3> ball_cases{{
        {3, 0.090f},
        {4, 0.095f},
        {5, 0.105f},
    }};

    for (const auto &ball : ball_cases) {
        BallPoseEstimator estimator(intrinsics);
        YAML::Node config;
        config["ball_size"] = ball.size;
        estimator.Init(config);

        const auto position =
            estimator.EstimateByColor(camera_to_base, detection, cv::Mat())
                .getTranslationVec();
        const float ray_scale = 1.0f - ball.radius;

        EXPECT_NEAR(position[0], -0.1f * ray_scale, 1e-5f);
        EXPECT_NEAR(position[1], 0.1f * ray_scale, 1e-5f);
        EXPECT_NEAR(position[2], ball.radius, 1e-5f);
    }
}

TEST(BallPoseEstimatorTest, EstimatesAerialBallWithoutSimulationOverrides) {
    const Intrinsics intrinsics(100.0f, 100.0f, 50.0f, 50.0f);
    // The optical axis points forward, parallel to the ground.
    const Pose camera_to_base(0.0f, 0.0f, 1.0f, 0.0f, CV_PI / 2, 0.0f);
    DetectionRes detection;
    detection.bbox = cv::Rect(45, 45, 10, 10);
    for (int size : {3, 5}) {
        BallPoseEstimator estimator(intrinsics);
        YAML::Node config;
        config["ball_size"] = size;
        estimator.Init(config);
        const auto position =
            estimator.EstimateByColor(camera_to_base, detection, cv::Mat())
                .getTranslationVec();
        EXPECT_NEAR(position[0], size == 3 ? 1.8f : 2.1f, 1e-5f);
        EXPECT_NEAR(position[1], 0.0f, 1e-5f);
        EXPECT_NEAR(position[2], 1.0f, 1e-5f);
    }
}

TEST(BallPoseEstimatorTest, BallDiameterOverrideMatchesPumaSimAndQuantifiesSize5Bias) {
    const Intrinsics intrinsics(349.536781f, 467.290145f, 320.0f, 240.0f);
    // Camera at z = 1.05 m looking horizontally forward (+x).
    const Pose camera_to_base(0.0f, 0.0f, 1.05f, 0.0f, CV_PI / 2, 0.0f);
    // True 0.22 m ball at x = 3.0 m, y = 0.0 m, z = 1.05 m -> w = fx * 0.22 / 3.0, h = fy * 0.22 / 3.0.
    const int w = static_cast<int>(std::round(intrinsics.fx * 0.22f / 3.0f));
    const int h = static_cast<int>(std::round(intrinsics.fy * 0.22f / 3.0f));
    DetectionRes detection;
    detection.bbox = cv::Rect(320 - w / 2, 240 - h / 2, w, h);
    const cv::Mat frame(480, 640, CV_8UC3);

    BallPoseEstimator size5_est(intrinsics);
    YAML::Node cfg_size5;
    cfg_size5["ball_size"] = 5;  // 0.21 m diameter
    size5_est.Init(cfg_size5);

    BallPoseEstimator sim_est(intrinsics);
    YAML::Node cfg_sim;
    cfg_sim["ball_size"] = 5;
    cfg_sim["ball_diameter_m"] = 0.22f;  // PumaSim MuJoCo radius = 0.11 m
    sim_est.Init(cfg_sim);

    const auto pos_size5 = size5_est.EstimateByColor(camera_to_base, detection, frame).getTranslationVec();
    const auto pos_sim = sim_est.EstimateByColor(camera_to_base, detection, frame).getTranslationVec();

    // Exact 0.22 m config recovers x ~= 3.0 m, z ~= 1.05 m; size 5 (0.21 m) underestimates by ~4.55%.
    EXPECT_NEAR(pos_sim[0], 3.0f, 0.06f);
    EXPECT_NEAR(pos_sim[2], 1.05f, 0.03f);
    const float ratio = pos_size5[0] / pos_sim[0];
    EXPECT_NEAR(ratio, 0.21f / 0.22f, 1e-3f);
}

TEST(BallPoseEstimatorTest, RecoversBelowHorizonAirborneBallAndKeepsGroundBallOnGround) {
    // T1-like camera at z = 1.05 m pitched down slightly (10 deg) so both ground and airborne balls are in view.
    const Intrinsics intrinsics(349.536781f, 467.290145f, 320.0f, 240.0f);
    // Optical axis (+Z_eye) forward (+X_base) pitched down 10 deg; +X_eye -> -Y_base, +Y_eye -> -Z_base.
    const float pitch = 10.0f * static_cast<float>(CV_PI) / 180.0f;
    const float cp = std::cos(pitch);
    const float sp = std::sin(pitch);
    cv::Mat eye_to_base_mat = (cv::Mat_<float>(4, 4) <<
        0.0f, -sp, cp, 0.0f,
       -1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, -cp, -sp, 1.05f,
        0.0f, 0.0f, 0.0f, 1.0f);
    const Pose eye_to_base(eye_to_base_mat);
    const cv::Mat frame(480, 640, CV_8UC3);

    BallPoseEstimator estimator(intrinsics);
    YAML::Node cfg;
    cfg["ball_size"] = 5;
    cfg["ball_diameter_m"] = 0.22f;
    estimator.Init(cfg);

    // 1. Ground ball at (3.0, 0.0, 0.11) with +4 px YOLO padding must stay on ground plane (z == 0.11).
    {
        const cv::Point3f gnd_base(3.0f, 0.0f, 0.11f);
        const cv::Point3f gnd_eye = eye_to_base.inverse() * gnd_base;
        const cv::Point2f uv = intrinsics.Project(gnd_eye);
        const float r_true = cv::norm(gnd_eye);
        const int w = static_cast<int>(std::round(intrinsics.fx * 0.22f / r_true)) + 4;
        const int h = static_cast<int>(std::round(intrinsics.fy * 0.22f / r_true)) + 4;
        DetectionRes det;
        det.bbox = cv::Rect(
            static_cast<int>(std::round(uv.x - w / 2.0f)),
            static_cast<int>(std::round(uv.y - h / 2.0f)),
            w, h);
        const auto est = estimator.EstimateByColor(eye_to_base, det, frame).getTranslationVec();
        EXPECT_NEAR(est[0], 3.0f, 0.08f);
        EXPECT_NEAR(est[2], 0.11f, 1e-4f);
    }

    // 2. Airborne ball below horizon at (2.2, 0.2, 0.65) -> ground intersection would be ~5.17 m (< 8.5 m),
    //    yet universal RGB aerial estimator must recover true 3D (x ~= 2.2, z ~= 0.65) for all players!
    {
        const cv::Point3f air_base(2.2f, 0.2f, 0.65f);
        const cv::Point3f air_eye = eye_to_base.inverse() * air_base;
        const cv::Point2f uv = intrinsics.Project(air_eye);
        const float r_true = cv::norm(air_eye);
        const int w = static_cast<int>(std::round(intrinsics.fx * 0.22f / r_true));
        const int h = static_cast<int>(std::round(intrinsics.fy * 0.22f / r_true));
        DetectionRes det;
        det.bbox = cv::Rect(
            static_cast<int>(std::round(uv.x - w / 2.0f)),
            static_cast<int>(std::round(uv.y - h / 2.0f)),
            w, h);
        const auto est = estimator.EstimateByColor(eye_to_base, det, frame).getTranslationVec();
        EXPECT_NEAR(est[0], 2.2f, 0.12f);
        EXPECT_NEAR(est[1], 0.2f, 0.08f);
        EXPECT_NEAR(est[2], 0.65f, 0.08f);
    }
}

TEST(BallPoseEstimatorTest, RejectsPartialClippedBBoxInAerialEstimator) {
    const Intrinsics intrinsics(349.536781f, 467.290145f, 320.0f, 240.0f);
    // Standard robot camera frame looking horizontally forward (+X_base):
    // +Z_eye -> +X_base, +X_eye -> -Y_base, +Y_eye -> -Z_base.
    cv::Mat cam_mat = (cv::Mat_<float>(4, 4) <<
        0.0f,  0.0f, 1.0f, 0.0f,
       -1.0f,  0.0f, 0.0f, 0.0f,
        0.0f, -1.0f, 0.0f, 1.05f,
        0.0f,  0.0f, 0.0f, 1.0f);
    const Pose camera_to_base(cam_mat);
    const cv::Mat frame(480, 640, CV_8UC3);

    BallPoseEstimator estimator(intrinsics);
    YAML::Node cfg;
    cfg["ball_size"] = 5;
    cfg["ball_diameter_m"] = 0.22f;
    estimator.Init(cfg);

    // Ball clipped at the top border (y = 2 < 8 px margin, above horizon -> !ground_ok):
    // aerial estimator must refuse instead of producing a bogus inflated range.
    DetectionRes clipped_top;
    clipped_top.bbox = cv::Rect(305, 2, 30, 22);
    EXPECT_EQ(estimator.EstimateByColor(camera_to_base, clipped_top, frame), Pose());

    // Ball clipped at the right border (x + w = 638 > 640 - 8, centered on horizon -> !ground_ok):
    // must also be refused by the aerial estimator.
    DetectionRes clipped_right;
    clipped_right.bbox = cv::Rect(614, 225, 24, 30);
    EXPECT_EQ(estimator.EstimateByColor(camera_to_base, clipped_right, frame), Pose());

    // Below-horizon ball clipped at left border (x = 2 < 8 px): must NOT trigger aerial
    // scaling (stays on ground intersection z == radius rather than corrupted size estimate).
    DetectionRes clipped_left_low;
    clipped_left_low.bbox = cv::Rect(2, 290, 28, 36);
    const auto low_pos = estimator.EstimateByColor(camera_to_base, clipped_left_low, frame).getTranslationVec();
    EXPECT_NEAR(low_pos[2], 0.11f, 1e-4f);
}

TEST(PoseEstimatorTest, GroundIntersectionRemainsAtZeroHeight) {
    const Intrinsics intrinsics(100.0f, 100.0f, 50.0f, 50.0f);
    const Pose camera_to_base(0.0f, 0.0f, 1.0f, 0.0f, CV_PI, 0.0f);

    const auto position = CalculatePositionByIntersection(
        camera_to_base, cv::Point2f(60.0f, 60.0f), intrinsics);

    EXPECT_NEAR(position.z, 0.0f, 1e-5f);
}

TEST(PoseEstimatorTest, RejectsRayPointingAwayFromGroundPlane) {
    const Intrinsics intrinsics(100.0f, 100.0f, 50.0f, 50.0f);
    const Pose camera_to_base(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    cv::Point3f position;

    EXPECT_FALSE(TryCalculatePositionByIntersection(
        camera_to_base, cv::Point2f(50.0f, 50.0f), intrinsics, 0.0f, position));
}

TEST(PoseEstimatorTest, FixedTargetIsInvariantAcrossHeadAngles) {
    const Intrinsics intrinsics(642.414673f, 641.951172f, 639.024414f, 353.080536f);
    cv::Mat eye_to_head_matrix = (cv::Mat_<float>(4, 4) <<
        -0.00851856079f, -0.297874361f, 0.954567015f, -0.0115087703f,
        -0.999961972f, 0.000737651193f, -0.00869347993f, 0.00595669867f,
        0.00188542693f, -0.954604805f, -0.297869325f, -0.0339295864f,
        0.0f, 0.0f, 0.0f, 1.0f);
    const Pose eye_to_head(eye_to_head_matrix);
    const cv::Point3f fixed_ball_center(3.0f, 0.35f, 0.09f);
    const std::array<std::tuple<float, float>, 6> head_angles{{
        {-10.0f, 0.0f},
        {0.0f, -15.0f},
        {0.0f, 0.0f},
        {0.0f, 15.0f},
        {10.0f, 0.0f},
        {20.0f, 0.0f},
    }};

    for (const auto &[pitch_deg, yaw_deg] : head_angles) {
        const Pose head_to_base(
            0.0f, 0.0f, 1.15f, 0.0f,
            pitch_deg * static_cast<float>(CV_PI) / 180.0f,
            yaw_deg * static_cast<float>(CV_PI) / 180.0f);
        const Pose eye_to_base = head_to_base * eye_to_head;
        const cv::Point3f ball_in_eye = eye_to_base.inverse() * fixed_ball_center;
        ASSERT_GT(ball_in_eye.z, 0.0f);

        const cv::Point2f ball_pixel = intrinsics.Project(ball_in_eye);
        const cv::Point3f reconstructed = CalculatePositionByIntersection(
            eye_to_base, ball_pixel, intrinsics, fixed_ball_center.z);

        EXPECT_NEAR(reconstructed.x, fixed_ball_center.x, 1e-4f);
        EXPECT_NEAR(reconstructed.y, fixed_ball_center.y, 1e-4f);
        EXPECT_NEAR(reconstructed.z, fixed_ball_center.z, 1e-5f);
    }
}

} // namespace
} // namespace booster_vision
