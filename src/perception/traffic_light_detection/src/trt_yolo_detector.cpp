#include "traffic_light_detection/trt_yolo_detector.hpp"

namespace wato::perception{
    struct TrtYoloDetector::Impl{};
    
    TrtYoloDetector::TrtYoloDetector() : impl_(std::make_unique<Impl>()) {}
    TrtYoloDetector::~TrtYoloDetector() = default;

    bool TrtYoloDetector::init(const std::string &, float) { return false; }
    std::vector<Detection> TrtYoloDetector::infer(const cv::Mat &) { return{}; }
}