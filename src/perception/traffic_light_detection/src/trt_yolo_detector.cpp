#include "traffic_light_detection/trt_yolo_detector.hpp"

#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/dnn.hpp>

#include <fstream>
#include <iostream>
#include <algorithm>
#include <cmath>

namespace wato::perception{
    namespace{
        class TrtLogger : public nvinfer1::ILogger{
            void log(Severity severity, const char* msg) noexcept override{
                if(severity <= Severity::kWARNING){
                    std::cerr << "[TensorRT] " << msg << "\n";
                }
            }
        };
        TrtLogger g_logger;
    }
    struct TrtYoloDetector::Impl{
        std::unique_ptr<nvinfer1::IRuntime> runtime;
        std::unique_ptr<nvinfer1::ICudaEngine> engine;
        std::unique_ptr<nvinfer1::IExecutionContext> context;
        
        std::string input_name, output_name;
        nvinfer1::Dims input_dims{}, output_dims{};

        void* d_input = nullptr;
        void* d_output = nullptr;
        std::vector<float> h_output;
        cudaStream_t stream = nullptr;
        float score_threshold = 0.60f;

        ~Impl(){
            if(d_input) cudaFree(d_input);
            if(d_output) cudaFree(d_output);
            if(stream) cudaStreamDestroy(stream);

            context.reset();
            engine.reset();
            runtime.reset();
        }
    };

    static size_t volume(const nvinfer1::Dims &d){
        size_t v = 1;
        for(int i = 0; i < d.nbDims;  i++) v *= d.d[i];
        return v;
    }

    static std::string dimsStr(const nvinfer1::Dims &d){
        std::string s;
        for(int i = 0; i < d.nbDims; i++) s += (i ? "x" : "") + std::to_string(d.d[i]);
        return s;
    }

    bool TrtYoloDetector::init(const std::string &engine_path, float score_threshold){
        impl_->score_threshold = score_threshold;

        // read engine file
        std::ifstream file (engine_path, std::ios::binary | std::ios::ate);
        if (!file) { std::cerr << "cannot open " << engine_path << "\n"; return false; }
        size_t size = file.tellg();
        file.seekg(0);
        std::vector<char> data(size);
        file.read(data.data(), size);

        impl_->runtime.reset(nvinfer1::createInferRuntime(g_logger));
        if(!impl_->runtime) return false;
        impl_->engine.reset(impl_->runtime->deserializeCudaEngine(data.data(), size));
        if(!impl_->engine) { std::cerr << "deserialize failed\n"; return false; }
        impl_->context.reset(impl_->engine->createExecutionContext());
        if(!impl_->context) return false;

        for(int i = 0; i < impl_->engine->getNbIOTensors(); i++){
            const char* name = impl_->engine->getIOTensorName(i);
            if(impl_->engine->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT){
                impl_->input_name = name;
                impl_->input_dims = impl_->engine->getTensorShape(name);
            }
            else{
                impl_->output_name = name;
                impl_->output_dims = impl_->engine->getTensorShape(name);
            }
        }
        std::cout << "input " << impl_->input_name << " " << dimsStr(impl_->input_dims) << "\n"
            << "output " << impl_->output_name << " " << dimsStr(impl_->output_dims) << "\n";
        if(impl_->engine->getTensorDataType(impl_->input_name.c_str()) != nvinfer1::DataType::kFLOAT){
            std::cerr << "only FP32 input supported for now\n";
            return false;
        }

        if(cudaMalloc(&impl_->d_input, volume(impl_->input_dims) * sizeof(float)) != cudaSuccess) return false;
        if(cudaMalloc(&impl_->d_output, volume(impl_->output_dims) * sizeof(float)) != cudaSuccess) return false;
        impl_->h_output.resize(volume(impl_->output_dims));
        if(cudaStreamCreate(&impl_->stream) != cudaSuccess) return false;
        impl_->context->setTensorAddress(impl_->input_name.c_str(), impl_->d_input);
        impl_->context->setTensorAddress(impl_->output_name.c_str(), impl_->d_output);

        return true;
    }
    
    TrtYoloDetector::TrtYoloDetector() : impl_(std::make_unique<Impl>()) {}
    TrtYoloDetector::~TrtYoloDetector() = default;


    std::vector<Detection> TrtYoloDetector::infer(const cv::Mat &bgr) {
        if(bgr.empty() || !impl_->context) return {};
        const int in_h = impl_->input_dims.d[2];
        const int in_w = impl_->input_dims.d[3]; // 640 x 640

        // Preprocessing
        float scale = std::min(in_w / static_cast<float>(bgr.cols), in_h / static_cast<float>(bgr.rows));
        int new_w = static_cast<int>(std::round(bgr.cols*scale));
        int new_h = static_cast<int>(std::round(bgr.rows*scale));
        int pad_x = (in_w - new_w) / 2;
        int pad_y = (in_h - new_h) / 2;

        cv::Mat resized;
        cv::resize(bgr, resized, cv::Size(new_w, new_h));
        cv::Mat letterbox(in_h, in_w, CV_8UC3, cv::Scalar(114, 114, 114));
        resized.copyTo(letterbox(cv::Rect(pad_x, pad_y, new_w, new_h)));

        cv::Mat blob = cv::dnn::blobFromImage(letterbox, 1.0 / 255.0, cv::Size(), cv::Scalar(), true, false);

        cudaMemcpyAsync(impl_->d_input, blob.ptr<float>(), blob.total() * sizeof(float), cudaMemcpyHostToDevice, impl_->stream);
        if(!impl_->context->enqueueV3(impl_->stream)){
            std::cerr << "enqueueV3 failed\n";
            return {};
        }
        cudaMemcpyAsync(impl_->h_output.data(), impl_->d_output, impl_->h_output.size() * sizeof(float), cudaMemcpyDeviceToHost, impl_->stream);
        cudaStreamSynchronize(impl_->stream);

        // post processing
        const int N = impl_->output_dims.d[2];
        const float* out = impl_->h_output.data();
        static constexpr int kClasses[] = {9, 11}; // 9 for traffic lightm, 11 for stop sign
        static constexpr float kNmsIou = 0.45f;

        std::vector<Detection> dets;
        for(int c : kClasses){
            std::vector<cv::Rect2d> boxes;
            std::vector<float> scores;

            for(int i = 0; i < N; ++i){
                float s = out[(4 + c) * N + i];
                if(s < impl_->score_threshold) continue;

                float cx = out[0 * N + i], cy = out[1 * N + i];
                float w = out[2 * N + i], h = out[3 * N + i];

                float x1 = std::clamp((cx - w / 2 - pad_x) / scale, 0.f, static_cast<float>(bgr.cols));
                float y1 = std::clamp((cy - h / 2 - pad_y) / scale, 0.f, static_cast<float>(bgr.rows));
                float x2 = std::clamp((cx + w / 2 - pad_x) / scale, 0.f, static_cast<float>(bgr.cols));
                float y2 = std::clamp((cy + h / 2 - pad_y) / scale, 0.f, static_cast<float>(bgr.rows));

                boxes.emplace_back(x1, y1, x2 - x1, y2 - y1);
                scores.push_back(s);
            }

            std::vector<int> keep;
            cv::dnn::NMSBoxes(boxes, scores, impl_->score_threshold, kNmsIou, keep);
            for(int k : keep){
                const auto &b = boxes[k];
                dets.push_back({static_cast<float>(b.x), static_cast<float>(b.y), static_cast<float>(b.x + b.width),
                                static_cast<float>(b.y + b.height), c, scores[k]});
            }
        }
        return dets;
    }
}