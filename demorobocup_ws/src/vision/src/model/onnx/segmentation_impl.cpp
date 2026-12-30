#include "booster_vision/model/onnx/segmentation_impl.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "onnx_common.hpp"

namespace booster_vision {

YoloV8SegmentorONNX::~YoloV8SegmentorONNX() {
    onnx_detail::FreeBuffer(data_buffer_, element_type_);
}

void YoloV8SegmentorONNX::Init(std::string model_path) {
    onnx_detail::ValidateModelFileExists(model_path, "Segmentation");
    try {
        env_ = Ort::Env(ORT_LOGGING_LEVEL_WARNING, "YoloSeg");
        Ort::SessionOptions session_option;
        onnx_detail::ConfigureSessionProvider(session_option, "Segmentation");
        std::cout << "[Segmentation] Loading ONNX model: " << model_path << std::endl;

        session_ = std::make_shared<Ort::Session>(env_, model_path.c_str(), session_option);
        onnx_detail::AllocateBufferAndCollectIO(
            *session_,
            "Segmentation",
            model_input_size_,
            element_type_,
            data_buffer_,
            input_name_storage_,
            output_name_storage_,
            input_node_names_,
            output_node_names_);

        if (session_->GetOutputCount() < 2) {
            throw std::runtime_error(
                "segmentation onnx model must provide 2 outputs (det + proto), got " +
                std::to_string(session_->GetOutputCount()));
        }

        options_ = Ort::RunOptions{nullptr};

        auto start = std::chrono::high_resolution_clock::now();
        cv::Mat warmup_img = cv::Mat::zeros(model_input_size_, CV_8UC3);
        Ort::Value input_tensor = (element_type_ == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
            ? onnx_detail::PrepareInputTensor<float>(warmup_img, model_input_size_, data_buffer_)
            : onnx_detail::PrepareInputTensor<Ort::Float16_t>(warmup_img, model_input_size_, data_buffer_);
        for (int i = 0; i < 5; ++i) {
            session_->Run(
                options_,
                input_node_names_.data(),
                &input_tensor,
                1,
                output_node_names_.data(),
                output_node_names_.size());
        }
        auto end = std::chrono::high_resolution_clock::now();
        std::cout << "[Segmentation] warmup takes: "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count()
                  << "ms" << std::endl;
    } catch (const std::exception &e) {
        throw std::runtime_error("segmentation onnx model init failed: " + std::string(e.what()));
    }
}

template <typename T>
std::vector<booster_vision::SegmentationRes> YoloV8SegmentorONNX::InferenceImpl(const cv::Mat &img) {
    const int img_width = img.cols;
    const int img_height = img.rows;

    Ort::Value input_tensor = onnx_detail::PrepareInputTensor<T>(img, model_input_size_, data_buffer_);

    auto start = std::chrono::high_resolution_clock::now();
    auto output_tensors = session_->Run(
        options_,
        input_node_names_.data(),
        &input_tensor,
        1,
        output_node_names_.data(),
        output_node_names_.size());
    auto end = std::chrono::high_resolution_clock::now();
    std::cout << "segmentation inference takes: "
              << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count()
              << "ms" << std::endl;

    start = std::chrono::high_resolution_clock::now();

    Ort::TypeInfo det_type_info = output_tensors[0].GetTypeInfo();
    auto det_info = det_type_info.GetTensorTypeAndShapeInfo();
    std::vector<int64_t> det_dims = det_info.GetShape();
    auto *det_output = output_tensors[0].GetTensorMutableData<T>();

    Ort::TypeInfo proto_type_info = output_tensors[1].GetTypeInfo();
    auto proto_info = proto_type_info.GetTensorTypeAndShapeInfo();
    std::vector<int64_t> proto_dims = proto_info.GetShape();
    auto *proto_output = output_tensors[1].GetTensorMutableData<T>();

    if (det_dims.size() != 3 || proto_dims.size() != 4) {
        throw std::runtime_error(
            "unexpected segmentation ONNX output ranks: det=" + std::to_string(det_dims.size()) +
            ", proto=" + std::to_string(proto_dims.size()));
    }

    const int mask_dims = static_cast<int>(proto_dims[1]);
    const int mask_height = static_cast<int>(proto_dims[2]);
    const int mask_width = static_cast<int>(proto_dims[3]);
    const int dim1 = static_cast<int>(det_dims[1]);
    const int dim2 = static_cast<int>(det_dims[2]);

    cv::Mat proto_data;
    if (element_type_ == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
        proto_data = cv::Mat(mask_dims, mask_height * mask_width, CV_16F, proto_output);
        proto_data.convertTo(proto_data, CV_32F);
    } else {
        proto_data = cv::Mat(mask_dims, mask_height * mask_width, CV_32F, proto_output);
    }

    std::vector<int> class_ids;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;
    std::vector<std::vector<float>> mask_coeffs;
    std::vector<int> selected_indices;

    const float resize_scale =
        (img_width >= img_height)
            ? (img_width / static_cast<float>(model_input_size_.width))
            : (img_height / static_cast<float>(model_input_size_.height));

    const auto make_clamped_box = [&](float x1, float y1, float x2, float y2, cv::Rect &out_box) -> bool {
        const int left = std::clamp(static_cast<int>(std::floor(x1 * resize_scale)), 0, img_width - 1);
        const int top = std::clamp(static_cast<int>(std::floor(y1 * resize_scale)), 0, img_height - 1);
        const int right = std::clamp(static_cast<int>(std::ceil(x2 * resize_scale)), 0, img_width);
        const int bottom = std::clamp(static_cast<int>(std::ceil(y2 * resize_scale)), 0, img_height);
        const int width = right - left;
        const int height = bottom - top;
        if (width < 3 || height < 3) {
            return false;
        }
        out_box = cv::Rect(left, top, width, height);
        return true;
    };

    // End-to-end NMS-free segmentation format (e.g. YOLO26-seg):
    // [1, N, 6 + mask_dims] = [x1, y1, x2, y2, score, class_id, coeff_0..coeff_{M-1}]
    const bool is_end2end = (dim2 == 6 + mask_dims && dim1 > dim2);
    if (is_end2end) {
        cv::Mat raw_data;
        if (element_type_ == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
            raw_data = cv::Mat(dim1, dim2, CV_16F, det_output);
            raw_data.convertTo(raw_data, CV_32F);
        } else {
            raw_data = cv::Mat(dim1, dim2, CV_32F, det_output);
        }

        const int max_class_id = static_cast<int>(YoloV8Segmentor::kClassLabels.size());
        const auto *data = reinterpret_cast<const float *>(raw_data.data);
        for (int i = 0; i < dim1; ++i) {
            const float *row = data + i * dim2;
            const float score = row[4];
            if (score <= confidence_) {
                continue;
            }
            const int cls_id = static_cast<int>(std::lround(row[5]));
            if (cls_id < 0 || cls_id >= max_class_id) {
                continue;
            }
            cv::Rect box;
            if (!make_clamped_box(row[0], row[1], row[2], row[3], box)) {
                continue;
            }
            const int idx = static_cast<int>(boxes.size());
            boxes.push_back(box);
            confidences.push_back(score);
            class_ids.push_back(cls_id);
            mask_coeffs.emplace_back(row + 6, row + 6 + mask_dims);
            selected_indices.push_back(idx);
        }
    } else {
        // Standard anchor-free segmentation format (e.g. YOLOv8-seg):
        // [1, 4 + num_classes + mask_dims, num_anchors]
        const int num_channels = dim1;
        const int num_anchors = dim2;
        const int num_classes = num_channels - 4 - mask_dims;
        if (num_classes <= 0 || num_anchors <= 0) {
            throw std::runtime_error(
                "unexpected segmentation ONNX output shape: [1, " + std::to_string(dim1) +
                ", " + std::to_string(dim2) + "]");
        }

        cv::Mat raw_data;
        if (element_type_ == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
            raw_data = cv::Mat(num_channels, num_anchors, CV_16F, det_output);
            raw_data.convertTo(raw_data, CV_32F);
        } else {
            raw_data = cv::Mat(num_channels, num_anchors, CV_32F, det_output);
        }
        raw_data = raw_data.t();

        auto *data = reinterpret_cast<float *>(raw_data.data);
        for (int i = 0; i < num_anchors; ++i) {
            float *row = data + i * num_channels;
            float *class_scores = row + 4;
            cv::Mat scores(1, num_classes, CV_32FC1, class_scores);
            cv::Point class_id;
            double max_class_score = 0.0;
            cv::minMaxLoc(scores, nullptr, &max_class_score, nullptr, &class_id);

            if (max_class_score > confidence_) {
                const float x = row[0];
                const float y = row[1];
                const float w = row[2];
                const float h = row[3];

                cv::Rect box;
                if (make_clamped_box(x - 0.5f * w, y - 0.5f * h, x + 0.5f * w, y + 0.5f * h, box)) {
                    boxes.push_back(box);
                    confidences.push_back(static_cast<float>(max_class_score));
                    // Single-class line segmentation models (e.g. sim_data_seg_0126.onnx) emit 1 score
                    // representing field lines (class_id 1 in kClassLabels = {"CircleLine", "Line"}).
                    const int mapped_class = (num_classes == 1 && YoloV8Segmentor::kClassLabels.size() > 1)
                        ? 1
                        : class_id.x;
                    class_ids.push_back(mapped_class);
                    mask_coeffs.emplace_back(row + 4 + num_classes, row + 4 + num_classes + mask_dims);
                }
            }
        }

        cv::dnn::NMSBoxes(boxes, confidences, confidence_, nms_threshold_, selected_indices);
    }

    std::vector<booster_vision::SegmentationRes> results;
    results.reserve(selected_indices.size());

    for (int idx : selected_indices) {
        booster_vision::SegmentationRes result;
        result.bbox = boxes[idx];
        result.class_id = class_ids[idx];
        result.confidence = confidences[idx];
        result.class_name = YoloV8Segmentor::kClassLabels[class_ids[idx]];

        cv::Mat coeff_mat(1, mask_dims, CV_32FC1, mask_coeffs[idx].data());
        cv::Mat mask_flat = coeff_mat * proto_data;
        cv::Mat mask_mat = mask_flat.reshape(1, mask_height);
        cv::exp(-mask_mat, mask_mat);
        mask_mat = 1.0f / (1.0f + mask_mat);

        cv::resize(mask_mat, mask_mat, model_input_size_, 0, 0, cv::INTER_LINEAR);

        int mask_left = std::max(0, std::min(static_cast<int>(boxes[idx].x / resize_scale), model_input_size_.width - 1));
        int mask_top = std::max(0, std::min(static_cast<int>(boxes[idx].y / resize_scale), model_input_size_.height - 1));
        int mask_right = std::min(model_input_size_.width, static_cast<int>((boxes[idx].x + boxes[idx].width) / resize_scale));
        int mask_bottom = std::min(model_input_size_.height, static_cast<int>((boxes[idx].y + boxes[idx].height) / resize_scale));

        cv::Rect mask_roi(mask_left, mask_top, mask_right - mask_left, mask_bottom - mask_top);
        result.mask = cv::Mat::zeros(img_height, img_width, CV_8UC1);
        if (mask_roi.width > 0 && mask_roi.height > 0) {
            cv::Mat cropped_mask = mask_mat(mask_roi);
            cv::Mat final_mask;
            cv::resize(cropped_mask, final_mask, boxes[idx].size(), 0, 0, cv::INTER_LINEAR);

            cv::Mat binary_mask;
            cv::threshold(final_mask, binary_mask, 0.5, 255, cv::THRESH_BINARY);
            binary_mask.convertTo(binary_mask, CV_8UC1);
            binary_mask.copyTo(result.mask(boxes[idx]));

            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(binary_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            for (auto &contour : contours) {
                for (auto &pt : contour) {
                    pt.x += boxes[idx].x;
                    pt.y += boxes[idx].y;
                }
            }
            result.contour = std::move(contours);
        }
        results.push_back(std::move(result));
    }

    end = std::chrono::high_resolution_clock::now();
    std::cout << "segmentation post process takes: "
              << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count()
              << "ms" << std::endl;
    return results;
}

std::vector<booster_vision::SegmentationRes> YoloV8SegmentorONNX::Inference(const cv::Mat &img) {
    if (element_type_ == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
        return InferenceImpl<float>(img);
    }
    return InferenceImpl<Ort::Float16_t>(img);
}

} // namespace booster_vision
