#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include "traffic_light_detection/trt_yolo_detector.hpp"

int main(int argc, char ** argv){
    if(argc < 3) { std::cerr << "usage: test_detector <engine> <image>\n"; return 1; }
    wato::perception::TrtYoloDetector det;

    if(!det.init(argv[1])) { std::cerr << "init failed\n"; return 1; }
    
    cv::Mat img = cv::imread(argv[2]);
    auto dets = det.infer(img);
    std::cout << dets.size() << " detections\n";

    return 0;
}