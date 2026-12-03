#include <chrono>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "traffic_light_detection/trt_yolo_detector.hpp"

int main(int argc, char ** argv){
    if(argc < 3) { std::cerr << "usage: test_detector <engine> <image>\n"; return 1; }
    std::string out_path = argc > 3 ? argv[3] : "/ws/bags/result.jpg";

    wato::perception::TrtYoloDetector det;
    if(!det.init(argv[1])) { std::cerr << "init failed\n"; return 1; }
    std::cout << "init ok\n";
    
    cv::Mat img = cv::imread(argv[2]);
    if(img.empty()) { std::cerr << "cannot read image\n"; return 1; }

    auto dets = det.infer(img);
    std::cout << dets.size() << " detections\n";
    for(const auto &d : dets) {
        const char* name = d.class_id == 9 ? "traffic_light" : "stop_sign";
        std::cout << "  " << name << " " << d.score << "  [" << d.x1 << ", " << d.y1 << ", " << d.x2 << ", " << d.y2 << "]\n";
        cv::Scalar color = d.class_id == 9 ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 0, 255);
        cv::rectangle(img, cv::Point(d.x1, d.y1), cv::Point(d.x2, d.y2), color, 2);
        cv::putText(img, cv::format("%s, %.2f", name, d.score), cv::Point(d.x1, d.y1 - 4), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    }
    cv::imwrite(out_path, img);
    std::cout << "wrote " << out_path << "\n";

    for(int i = 0; i < 10; ++i) det.infer(img);
    auto t0 = std::chrono::steady_clock::now();
    for(int i = 0; i < 100; ++i) det.infer(img);
    auto t1 = std::chrono::steady_clock::now();
    std::cout << "avg infer: " << std::chrono::duration<double, std::milli>(t1 - t0).count() / 100 << " ms\n";

    return 0;
}