#pragma once
#include <memory>
#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace wato::perception{
    struct Detection{
        float x1, y1, x2, y2;
        int class_id;
        float score;
    };

    class TrtYoloDetector{
        public:
            TrtYoloDetector();
            ~TrtYoloDetector();
            bool init(const std::string & engine_path, float score_threshold = 0.6f);
            std::vector<Detection> infer(const cv::Mat & bgr);
        private:
            struct Impl;
            std::unique_ptr<Impl> impl_;
    };
}