#ifndef LAB_TEST_YOLO_TRT_HPP_
#define LAB_TEST_YOLO_TRT_HPP_

#include <memory>
#include <string>
#include <vector>

#include <NvInfer.h>
#include <opencv2/opencv.hpp>

struct Detection
{
  cv::Rect box;
  float score;
  int class_id;
};

class YoloTRT
{
public:
  YoloTRT(
    const std::string & engine_path,
    float score_thresh = 0.25f,
    float nms_thresh = 0.45f,
    int top_k = 300);
  ~YoloTRT();

  std::vector<Detection> infer(const cv::Mat & frame_bgr);

  int getInputH() const {return input_h_;}
  int getInputW() const {return input_w_;}

private:
  void preprocess(const cv::Mat & frame_bgr, float * gpu_input, const cv::Size & frame_size);
  std::vector<Detection> postprocess(float * host_output, const cv::Size & orig_size);
  std::vector<int> nms(
    const std::vector<cv::Rect> & boxes,
    const std::vector<float> & scores,
    const std::vector<int> & class_ids);

  std::unique_ptr<nvinfer1::ILogger> logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;

  void * d_input_{nullptr};
  void * d_output_{nullptr};
  void * stream_{nullptr};

  std::string input_name_;
  std::string output_name_;
  int batch_size_{1};
  int input_channels_{3};
  int input_h_{0};
  int input_w_{0};
  size_t input_size_{0};
  size_t output_size_{0};
  std::vector<int64_t> output_dims_;
  cv::Mat resized_;
  cv::Mat letterboxed_;
  cv::Mat rgb_;
  std::vector<cv::Mat> split_channels_;
  std::vector<cv::Mat> float_channels_;
  std::vector<float> input_data_;
  std::vector<float> host_output_;

  float ratio_{1.0f};
  int pad_w_{0};
  int pad_h_{0};

  float score_thresh_;
  float nms_thresh_;
  int top_k_;
};

#endif  // LAB_TEST_YOLO_TRT_HPP_
