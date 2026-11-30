// Native fixed-shape ScaleBFM TensorRT 8 backend; no robot I/O.
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <array>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
thread_local std::string error_message;
struct Logger : nvinfer1::ILogger {
    void log(Severity s, const char* msg) noexcept override {
        if (s <= Severity::kERROR) error_message = msg;
    }
} logger;
void check(cudaError_t e) { if (e != cudaSuccess) throw std::runtime_error(cudaGetErrorString(e)); }
struct Engine {
    nvinfer1::IRuntime* runtime = nullptr;
    nvinfer1::ICudaEngine* engine = nullptr;
    nvinfer1::IExecutionContext* context = nullptr;
    std::array<void*, 4> buffers{};
    std::array<int, 4> binding{};
    cudaStream_t stream = nullptr;
    ~Engine() { cleanup(); }
    void cleanup() noexcept {
        if (stream) cudaStreamSynchronize(stream);
        for (auto p : buffers) if (p) cudaFree(p);
        if (stream) cudaStreamDestroy(stream);
        delete context; delete engine; delete runtime;
    }
    explicit Engine(const char* path) {
        try {
            std::ifstream in(path, std::ios::binary | std::ios::ate);
            if (!in) throw std::runtime_error("cannot open TensorRT engine");
            auto size = in.tellg();
            if (size <= 0) throw std::runtime_error("empty TensorRT engine");
            std::vector<char> bytes(static_cast<size_t>(size));
            in.seekg(0); in.read(bytes.data(), size);
            if (!in) throw std::runtime_error("cannot read TensorRT engine");
            runtime = nvinfer1::createInferRuntime(logger);
            if (!runtime) throw std::runtime_error("cannot create TensorRT runtime");
            engine = runtime->deserializeCudaEngine(bytes.data(), bytes.size());
            if (!engine || engine->getNbBindings() != 4) throw std::runtime_error("invalid TensorRT engine bindings");
            context = engine->createExecutionContext();
            if (!context) throw std::runtime_error("cannot create TensorRT context");
            const char* names[] = {"proprioception", "actions", "task", "raw_action"};
            const std::vector<std::vector<int>> shapes = {{1,3,64},{1,3,29},{1,6,267},{1,29}};
            const size_t counts[] = {192,87,1602,29};
            check(cudaStreamCreate(&stream));
            for (int i=0;i<4;i++) {
                int b = engine->getBindingIndex(names[i]);
                if (b < 0 || engine->getBindingDataType(b) != nvinfer1::DataType::kFLOAT || engine->bindingIsInput(b) != (i < 3))
                    throw std::runtime_error("TensorRT binding name/type/direction mismatch");
                auto d = engine->getBindingDimensions(b);
                if (d.nbDims != static_cast<int>(shapes[i].size())) throw std::runtime_error("TensorRT rank mismatch");
                for (int j=0;j<d.nbDims;j++) if (d.d[j] != shapes[i][j]) throw std::runtime_error("TensorRT shape mismatch");
                binding[i] = b;
                check(cudaMalloc(&buffers[b], counts[i] * sizeof(float)));
            }
        } catch (...) { cleanup(); throw; }
    }
    void run(const float* p, const float* a, const float* t, float* out) {
        const float* src[] = {p,a,t}; const size_t counts[] = {192,87,1602};
        for (int i=0;i<3;i++) check(cudaMemcpyAsync(buffers[binding[i]], src[i], counts[i]*sizeof(float), cudaMemcpyHostToDevice, stream));
        if (!context->enqueueV2(buffers.data(), stream, nullptr)) throw std::runtime_error("TensorRT enqueue failed");
        check(cudaMemcpyAsync(out, buffers[binding[3]], 29*sizeof(float), cudaMemcpyDeviceToHost, stream));
        check(cudaStreamSynchronize(stream));
    }
};
}
extern "C" {
const char* atlas_trt_error() { return error_message.c_str(); }
void* atlas_trt_create(const char* path) {
    try { error_message.clear(); return new Engine(path); }
    catch (const std::exception& e) { error_message = e.what(); return nullptr; }
}
int atlas_trt_run(void* ptr, const float* p, const float* a, const float* t, float* out) {
    try { if (!ptr || !p || !a || !t || !out) throw std::runtime_error("null TensorRT argument");
        static_cast<Engine*>(ptr)->run(p,a,t,out); return 0; }
    catch (const std::exception& e) { error_message = e.what(); return -1; }
}
void atlas_trt_destroy(void* ptr) { delete static_cast<Engine*>(ptr); }
}
