#include <filesystem>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>

#include "booster_vision/model/detector.h"
#include "booster_vision/model/segmentor.h"

namespace {

std::string g_model_dir;
std::string g_img_path;

void VerifyDetectorModel(const std::string &filename) {
    const std::filesystem::path model_path = std::filesystem::path(g_model_dir) / filename;
    if (!std::filesystem::is_regular_file(model_path)) {
        GTEST_SKIP() << "Model not present: " << model_path;
    }

    YAML::Node cfg;
    cfg["model_path"] = model_path.string();
    cfg["confidence_threshold"] = 0.25f;
    cfg["nms_threshold"] = 0.45f;

    auto detector = booster_vision::YoloV8Detector::CreateYoloV8Detector(cfg, "");
    ASSERT_NE(detector, nullptr);

    cv::Mat img = cv::imread(g_img_path);
    if (img.empty()) {
        GTEST_SKIP() << "Test image not readable (missing or LFS stub): " << g_img_path;
    }

    const auto dets = detector->Inference(img);
    EXPECT_GT(dets.size(), 0u) << "Expected >=1 detection for " << filename;
    for (const auto &d : dets) {
        EXPECT_GE(d.class_id, 0);
        EXPECT_LT(d.class_id, static_cast<int>(booster_vision::YoloV8Detector::kClassLabels.size()));
        EXPECT_GT(d.confidence, 0.25f);
        EXPECT_LE(d.confidence, 1.001f);
        EXPECT_GE(d.bbox.x, 0);
        EXPECT_GE(d.bbox.y, 0);
        EXPECT_LE(d.bbox.x + d.bbox.width, img.cols);
        EXPECT_LE(d.bbox.y + d.bbox.height, img.rows);
        EXPECT_GE(d.bbox.width, 3);
        EXPECT_GE(d.bbox.height, 3);
        EXPECT_EQ(d.class_name, booster_vision::YoloV8Detector::kClassLabels[d.class_id]);
    }

    // Strict threshold must not return more detections than lower threshold
    detector->setConfidenceThreshold(0.95f);
    const auto dets_strict = detector->Inference(img);
    EXPECT_LE(dets_strict.size(), dets.size());

    // Blank frame must return zero detections
    cv::Mat blank = cv::Mat::zeros(img.size(), CV_8UC3);
    detector->setConfidenceThreshold(0.35f);
    const auto blank_dets = detector->Inference(blank);
    EXPECT_EQ(blank_dets.size(), 0u);
}

void VerifySegmentorModel(const std::string &filename) {
    const std::filesystem::path model_path = std::filesystem::path(g_model_dir) / filename;
    if (!std::filesystem::is_regular_file(model_path)) {
        GTEST_SKIP() << "Model not present: " << model_path;
    }

    YAML::Node cfg;
    cfg["model_path"] = model_path.string();
    cfg["confidence_threshold"] = 0.30f;
    cfg["nms_threshold"] = 0.70f;

    auto segmentor = booster_vision::YoloV8Segmentor::CreateYoloV8Segmentor(cfg, "");
    ASSERT_NE(segmentor, nullptr);

    cv::Mat img = cv::imread(g_img_path);
    if (img.empty()) {
        GTEST_SKIP() << "Test image not readable (missing or LFS stub): " << g_img_path;
    }

    const auto segs = segmentor->Inference(img);
    for (const auto &s : segs) {
        EXPECT_GE(s.class_id, 0);
        EXPECT_LT(s.class_id, static_cast<int>(booster_vision::YoloV8Segmentor::kClassLabels.size()));
        EXPECT_GT(s.confidence, 0.30f);
        EXPECT_LE(s.confidence, 1.001f);
        EXPECT_EQ(s.mask.rows, img.rows);
        EXPECT_EQ(s.mask.cols, img.cols);
        EXPECT_EQ(s.mask.type(), CV_8UC1);
        EXPECT_GE(s.bbox.x, 0);
        EXPECT_GE(s.bbox.y, 0);
        EXPECT_LE(s.bbox.x + s.bbox.width, img.cols);
        EXPECT_LE(s.bbox.y + s.bbox.height, img.rows);
        EXPECT_EQ(s.class_name, booster_vision::YoloV8Segmentor::kClassLabels[s.class_id]);
    }
}

} // namespace

TEST(OnnxModelsTest, Yolov8DetSim) {
    VerifyDetectorModel("yolov8_det_sim.onnx");
}

TEST(OnnxModelsTest, Yolo26DetSim) {
    VerifyDetectorModel("yolo26_det_sim.onnx");
}

TEST(OnnxModelsTest, Yolov8DetRobot) {
    VerifyDetectorModel("yolov8_det_robot.onnx");
}

TEST(OnnxModelsTest, Yolo26DetRobot) {
    VerifyDetectorModel("yolo26_det_robot.onnx");
}

TEST(OnnxModelsTest, Yolov8SegSim) {
    VerifySegmentorModel("yolov8_seg_sim.onnx");
}

TEST(OnnxModelsTest, Yolo26SegSim) {
    VerifySegmentorModel("yolo26_seg_sim.onnx");
}

TEST(OnnxModelsTest, Yolov8SegRobot) {
    VerifySegmentorModel("yolov8_seg_robot.onnx");
}

TEST(OnnxModelsTest, Yolo26SegRobot) {
    VerifySegmentorModel("yolo26_seg_robot.onnx");
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    if (argc >= 3) {
        g_model_dir = argv[1];
        g_img_path = argv[2];
    }
    return RUN_ALL_TESTS();
}
