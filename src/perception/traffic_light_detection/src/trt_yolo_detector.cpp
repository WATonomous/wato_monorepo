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
        float score_threshold = 0.65f;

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

        // temporary test
        const int N = impl_->output_dims.d[2];
        const float * out = impl_->h_output.data();
        float best_tl = 0.f, best_ss = 0.f;
        for(int i = 0; i < N; i++){
            best_tl = std::max(best_tl, out[(4 + 9) * N + i]);
            best_ss = std::max(best_ss, out[(4 + 11) * N + i]);
        }
        std::cout << "max traffic light score " << best_tl << ", max stop sign score " << best_ss << "\n";

        return {};
    }
}