#include "perception_2/yolo_trt.hpp"

#include <cuda_runtime.h>
#include <NvInferRuntime.h>

#include <algorithm>
#include <fstream>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <vector>

class TrtLogger : public nvinfer1::ILogger
{
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {
      std::cerr << "[TensorRT] " << msg << std::endl;
    }
  }
};

YoloTRT::YoloTRT(
  const std::string & engine_path,
  float score_thresh,
  float nms_thresh,
  int top_k)
: score_thresh_(score_thresh), nms_thresh_(nms_thresh), top_k_(top_k)
{
  logger_ = std::make_unique<TrtLogger>();

  std::ifstream engine_file(engine_path, std::ios::binary);
  if (!engine_file) {
    throw std::runtime_error("Error opening engine file: " + engine_path);
  }

  engine_file.seekg(0, std::ios::end);
  size_t engine_size = engine_file.tellg();
  engine_file.seekg(0, std::ios::beg);
  std::vector<char> engine_data(engine_size);
  engine_file.read(engine_data.data(), engine_size);

  runtime_.reset(nvinfer1::createInferRuntime(*logger_));
  if (!runtime_) {
    throw std::runtime_error("Failed to create TensorRT Runtime");
  }

  engine_.reset(runtime_->deserializeCudaEngine(engine_data.data(), engine_size));
  if (!engine_) {
    throw std::runtime_error("Failed to deserialize CUDA engine");
  }

  context_.reset(engine_->createExecutionContext());
  if (!context_) {
    throw std::runtime_error("Failed to create execution context");
  }

  for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
    const char * name = engine_->getIOTensorName(i);
    if (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT) {
      input_name_ = name;
    } else {
      output_name_ = name;
    }
  }

  if (input_name_.empty() || output_name_.empty()) {
    throw std::runtime_error("Failed to find I/O tensors");
  }

  auto input_dims = engine_->getTensorShape(input_name_.c_str());
  batch_size_ = input_dims.d[0];
  input_channels_ = input_dims.d[1];
  input_h_ = input_dims.d[2];
  input_w_ = input_dims.d[3];
  input_size_ = batch_size_ * input_channels_ * input_h_ * input_w_ * sizeof(float);

  auto out_dims_trt = engine_->getTensorShape(output_name_.c_str());
  output_dims_.assign(out_dims_trt.d, out_dims_trt.d + out_dims_trt.nbDims);
  output_size_ = std::accumulate(
    output_dims_.begin(),
    output_dims_.end(),
    static_cast<int64_t>(1),
    std::multiplies<int64_t>()) * sizeof(float);
  split_channels_.resize(3);
  float_channels_.resize(3);
  input_data_.resize(static_cast<size_t>(input_w_) * input_h_ * input_channels_);
  host_output_.resize(output_size_ / sizeof(float));

  cudaError_t err = cudaStreamCreate(reinterpret_cast<cudaStream_t *>(&stream_));
  if (err != cudaSuccess) {
    throw std::runtime_error("Failed to create CUDA stream");
  }

  err = cudaMalloc(&d_input_, input_size_);
  if (err != cudaSuccess) {
    throw std::runtime_error("Failed to allocate CUDA memory for input");
  }

  err = cudaMalloc(&d_output_, output_size_);
  if (err != cudaSuccess) {
    throw std::runtime_error("Failed to allocate CUDA memory for output");
  }
}

YoloTRT::~YoloTRT()
{
  if (stream_) {
    cudaStreamDestroy(reinterpret_cast<cudaStream_t>(stream_));
  }
  if (d_input_) {
    cudaFree(d_input_);
  }
  if (d_output_) {
    cudaFree(d_output_);
  }
}

void YoloTRT::preprocess(
  const cv::Mat & frame_bgr,
  float * gpu_input,
  const cv::Size & frame_size)
{
  float r = std::min(
    static_cast<float>(input_w_) / frame_size.width,
    static_cast<float>(input_h_) / frame_size.height);
  ratio_ = r;
  int new_w = static_cast<int>(round(frame_size.width * r));
  int new_h = static_cast<int>(round(frame_size.height * r));

  pad_w_ = (input_w_ - new_w) / 2;
  pad_h_ = (input_h_ - new_h) / 2;

  resized_.create(new_h, new_w, CV_8UC3);
  cv::resize(frame_bgr, resized_, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);

  letterboxed_.create(input_h_, input_w_, CV_8UC3);
  letterboxed_.setTo(cv::Scalar(114, 114, 114));
  resized_.copyTo(letterboxed_(cv::Rect(pad_w_, pad_h_, new_w, new_h)));

  rgb_.create(input_h_, input_w_, CV_8UC3);
  cv::cvtColor(letterboxed_, rgb_, cv::COLOR_BGR2RGB);

  cv::split(rgb_, split_channels_);

  const size_t plane_size = static_cast<size_t>(input_w_) * input_h_;
  for (int c = 0; c < input_channels_; ++c) {
    split_channels_[c].convertTo(float_channels_[c], CV_32F, 1.0 / 255.0);
    const float * begin = float_channels_[c].ptr<float>(0);
    std::copy_n(begin, plane_size, input_data_.data() + c * plane_size);
  }

  cudaMemcpyAsync(
    gpu_input,
    input_data_.data(),
    input_size_,
    cudaMemcpyHostToDevice,
    reinterpret_cast<cudaStream_t>(stream_));
}

std::vector<int> YoloTRT::nms(
  const std::vector<cv::Rect> & boxes,
  const std::vector<float> & scores,
  const std::vector<int> & class_ids)
{
  if (boxes.empty()) {
    return {};
  }

  std::vector<int> indices(scores.size());
  std::iota(indices.begin(), indices.end(), 0);

  std::sort(indices.begin(), indices.end(), [&](int a, int b) {
    return scores[a] > scores[b];
  });

  std::vector<int> keep;
  while (!indices.empty()) {
    int i = indices[0];
    keep.push_back(i);
    if (keep.size() >= static_cast<size_t>(top_k_)) {
      break;
    }

    std::vector<int> new_indices;
    for (size_t j = 1; j < indices.size(); ++j) {
      int current_idx = indices[j];

      if (class_ids[i] != class_ids[current_idx]) {
        new_indices.push_back(current_idx);
        continue;
      }

      cv::Rect intersection = boxes[i] & boxes[current_idx];
      float inter_area = static_cast<float>(intersection.area());
      float union_area =
        static_cast<float>(boxes[i].area() + boxes[current_idx].area()) - inter_area;
      float iou = inter_area / (union_area + 1e-7f);

      if (iou <= nms_thresh_) {
        new_indices.push_back(current_idx);
      }
    }
    indices = new_indices;
  }

  return keep;
}

std::vector<Detection> YoloTRT::postprocess(float * host_output, const cv::Size & orig_size)
{
  std::vector<cv::Rect> boxes_list;
  std::vector<float> scores_list;
  std::vector<int> classes_list;

  const int num_boxes = output_dims_[2];
  const int num_features = output_dims_[1];
  const int num_classes = num_features - 4;

  for (int i = 0; i < num_boxes; ++i) {
    float best_score = -1.0f;
    int best_class = -1;

    for (int c = 0; c < num_classes; ++c) {
      float score = host_output[(4 + c) * num_boxes + i];
      if (score > best_score) {
        best_score = score;
        best_class = c;
      }
    }

    if (best_score < score_thresh_) {
      continue;
    }

    float cx = host_output[0 * num_boxes + i];
    float cy = host_output[1 * num_boxes + i];
    float w = host_output[2 * num_boxes + i];
    float h = host_output[3 * num_boxes + i];

    float x1 = (cx - 0.5f * w - pad_w_) / ratio_;
    float y1 = (cy - 0.5f * h - pad_h_) / ratio_;
    float x2 = (cx + 0.5f * w - pad_w_) / ratio_;
    float y2 = (cy + 0.5f * h - pad_h_) / ratio_;

    x1 = std::max(0.0f, std::min(x1, static_cast<float>(orig_size.width - 1)));
    y1 = std::max(0.0f, std::min(y1, static_cast<float>(orig_size.height - 1)));
    x2 = std::max(0.0f, std::min(x2, static_cast<float>(orig_size.width - 1)));
    y2 = std::max(0.0f, std::min(y2, static_cast<float>(orig_size.height - 1)));

    if (x2 <= x1 || y2 <= y1) {
      continue;
    }

    boxes_list.emplace_back(cv::Rect(cv::Point(x1, y1), cv::Point(x2, y2)));
    scores_list.push_back(best_score);
    classes_list.push_back(best_class);
  }

  if (boxes_list.empty()) {
    return {};
  }

  std::vector<int> keep_idx = nms(boxes_list, scores_list, classes_list);

  std::vector<Detection> dets;
  dets.reserve(keep_idx.size());
  for (int idx : keep_idx) {
    dets.push_back({boxes_list[idx], scores_list[idx], classes_list[idx]});
  }

  return dets;
}

std::vector<Detection> YoloTRT::infer(const cv::Mat & frame_bgr)
{
  preprocess(frame_bgr, static_cast<float *>(d_input_), frame_bgr.size());

  context_->setTensorAddress(input_name_.c_str(), d_input_);
  context_->setTensorAddress(output_name_.c_str(), d_output_);

  if (!context_->enqueueV3(reinterpret_cast<cudaStream_t>(stream_))) {
    std::cerr << "Failed to enqueue inference" << std::endl;
    return {};
  }

  cudaMemcpyAsync(
    host_output_.data(),
    d_output_,
    output_size_,
    cudaMemcpyDeviceToHost,
    reinterpret_cast<cudaStream_t>(stream_));
  cudaStreamSynchronize(reinterpret_cast<cudaStream_t>(stream_));

  return postprocess(host_output_.data(), frame_bgr.size());
}
