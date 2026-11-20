/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "policy_runtime/inference_runtime.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <stdexcept>

#ifdef USE_TORCH
#include <ATen/Parallel.h>
#include <torch/script.h>
#endif
#ifdef USE_ONNX
#include <onnxruntime_cxx_api.h>
#endif

namespace InferenceRuntime {

/**
 * @brief Torch model implementation class
 *
 * Model inference implementation based on PyTorch TorchScript
 */
class TorchModel : public Model {
private:
    bool loaded_ = false;     ///< Whether model is loaded
    std::string model_path_;  ///< Model file path

#ifdef USE_TORCH
    torch::jit::script::Module model_;  ///< TorchScript model object
#endif

public:
    TorchModel();
    ~TorchModel();

    bool load(const std::string& model_path) override;
    bool is_loaded() const override { return loaded_; }
    std::vector<float> forward(
        const std::vector<std::vector<float>>& inputs) override;
    std::string get_model_type() const override { return "torch"; }

private:
#ifdef USE_TORCH
    /**
     * @brief Convert vector data to Torch tensor
     * @param data Input data vector
     * @param shape Tensor shape
     * @return Torch tensor
     */
    torch::Tensor vector_to_torch(const std::vector<float>& data,
                                  const std::vector<int64_t>& shape);

    /**
     * @brief Convert Torch tensor to vector data
     * @param tensor Input tensor
     * @return Data vector
     */
    std::vector<float> torch_to_vector(const torch::Tensor& tensor);
#endif
};

/**
 * @brief ONNX model implementation class
 *
 * Model inference implementation based on ONNX Runtime
 */
class ONNXModel : public Model {
private:
    bool loaded_ = false;     ///< Whether model is loaded
    std::string model_path_;  ///< Model file path

#ifdef USE_ONNX
    std::unique_ptr<Ort::Session> session_;            ///< ONNX inference session
    std::unique_ptr<Ort::Env> env_;                    ///< ONNX runtime environment
    Ort::MemoryInfo memory_info_;                      ///< Memory information
    std::vector<std::string> input_node_names_;        ///< Input node names
    std::vector<std::string> output_node_names_;       ///< Output node names
    std::vector<std::vector<int64_t>> input_shapes_;   ///< Input shapes
    std::vector<std::vector<int64_t>> output_shapes_;  ///< Output shapes
#endif

public:
    ONNXModel();
    ~ONNXModel();

    bool load(const std::string& model_path) override;
    bool is_loaded() const override { return loaded_; }
    std::vector<float> forward(
        const std::vector<std::vector<float>>& inputs) override;
    std::string get_model_type() const override { return "onnx"; }

private:
#ifdef USE_ONNX
    /**
     * @brief Setup input/output node information
     */
    void setup_input_output_info();

    /**
     * @brief Extract data from ONNX outputs
     * @param outputs ONNX inference outputs
     * @return Extracted data vector
     */
    std::vector<float> extract_output_data(
        const std::vector<Ort::Value>& outputs);
#endif
};

// ============================================================================
// TorchModel Implementation
// ============================================================================

TorchModel::TorchModel() {
#ifdef USE_TORCH
    // Set threads before model load
    torch::set_num_threads(1);
#endif
}

TorchModel::~TorchModel() {}

bool TorchModel::load(const std::string& model_path) {
    try {
#ifdef USE_TORCH
        // Load TorchScript model
        model_ = torch::jit::load(model_path, torch::kCPU);
        model_.eval();
        model_path_ = model_path;
        loaded_ = true;
        std::cout << "Successfully loaded Torch model: " << model_path
                  << std::endl;
        return true;
#else
        std::cout << "Torch support not compiled. Please define USE_TORCH."
                  << std::endl;
        loaded_ = false;
        return false;
#endif
    } catch (const std::exception& e) {
        std::cout << "Failed to load Torch model: " << e.what() << std::endl;
        loaded_ = false;
        return false;
    }
}

std::vector<float> TorchModel::forward(
    const std::vector<std::vector<float>>& inputs) {
    if (!loaded_ || inputs.size() != 1 || inputs[0].empty()) {
        return {};
    }

#ifdef USE_TORCH
    try {
        // Convert input vector to Torch tensor (use first input only)
        const auto& input = inputs[0];
        auto input_tensor =
            vector_to_torch(input, {1, static_cast<int64_t>(input.size())});

        // Disable gradient computation before each forward pass
        const torch::NoGradGuard no_grad;

        // Execute forward inference
        auto output = model_.forward({input_tensor}).toTensor();

        // Convert output tensor to vector
        return torch_to_vector(output);
    } catch (const std::exception& e) {
        std::cout << "Torch inference error: " << e.what() << std::endl;
        return {};
    }
#else
    return {};
#endif
}

#ifdef USE_TORCH
torch::Tensor TorchModel::vector_to_torch(const std::vector<float>& data,
                                          const std::vector<int64_t>& shape) {
    // Own the input data; the model may modify its input tensor.
    auto tensor = torch::tensor(data, torch::kFloat32).reshape(shape);
    return tensor;
}

std::vector<float> TorchModel::torch_to_vector(const torch::Tensor& tensor) {
    // Ensure tensor is contiguous and on CPU
    auto cpu_tensor = tensor.is_contiguous() ? tensor : tensor.contiguous();
    if (cpu_tensor.device().type() != torch::kCPU) {
        cpu_tensor = cpu_tensor.to(torch::kCPU);
    }

    // Get data pointer and size
    float* data_ptr = cpu_tensor.data_ptr<float>();
    int64_t num_elements = cpu_tensor.numel();

    // Copy data to vector
    return std::vector<float>(data_ptr, data_ptr + num_elements);
}
#endif

// ============================================================================
// ONNXModel Implementation
// ============================================================================

ONNXModel::ONNXModel()
#ifdef USE_ONNX
    : memory_info_(
          Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
#endif
{
#ifdef USE_ONNX
    // Initialize ONNX Runtime environment
    env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "ONNXModel");
#endif
}

ONNXModel::~ONNXModel() {
#ifdef USE_ONNX
    session_.reset();
    env_.reset();
#endif
}

bool ONNXModel::load(const std::string& model_path) {
    try {
#ifdef USE_ONNX
        // Configure session options
        Ort::SessionOptions session_options;
        session_options.SetIntraOpNumThreads(1);
        session_options.SetInterOpNumThreads(1);
        session_options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
        session_options.AddConfigEntry("session.intra_op.allow_spinning", "0");
        session_options.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_EXTENDED);

        // Create inference session
        session_ = std::make_unique<Ort::Session>(*env_, model_path.c_str(),
                                                  session_options);

        // Setup input/output information
        setup_input_output_info();

        model_path_ = model_path;
        loaded_ = true;
        std::cout << "Successfully loaded ONNX model: " << model_path
                  << std::endl;
        return true;
#else
        std::cout << "ONNX support not compiled. Please define USE_ONNX."
                  << std::endl;
        loaded_ = false;
        return false;
#endif
    } catch (const std::exception& e) {
        std::cout << "Failed to load ONNX model: " << e.what() << std::endl;
        loaded_ = false;
        return false;
    }
}

std::vector<float> ONNXModel::forward(
    const std::vector<std::vector<float>>& inputs) {
    if (!loaded_ || inputs.size() != 1 || inputs[0].empty()) {
        return {};
    }

#ifdef USE_ONNX
    try {
        // Get input (use first input only)
        const auto& input = inputs[0];
        auto input_shape = input_shapes_[0];
        input_shape[0] = 1;
        if (input_shape[1] == -1) {
            input_shape[1] = static_cast<int64_t>(input.size());
        }
        if (input_shape[1] != static_cast<int64_t>(input.size())) {
            throw std::runtime_error(
                "ONNX input dimension does not match observation size");
        }

        // Create input tensor
        auto input_tensor = Ort::Value::CreateTensor<float>(
            memory_info_, const_cast<float*>(input.data()), input.size(),
            input_shape.data(), input_shape.size());

        // Prepare input/output names
        const char* input_names[] = {input_node_names_[0].c_str()};
        const char* output_names[] = {output_node_names_[0].c_str()};

        // Execute inference
        auto outputs = session_->Run(Ort::RunOptions{nullptr}, input_names,
                                     &input_tensor, 1, output_names, 1);

        // Extract output data
        return extract_output_data(outputs);
    } catch (const std::exception& e) {
        std::cout << "ONNX inference error: " << e.what() << std::endl;
        return {};
    }
#else
    return {};
#endif
}

#ifdef USE_ONNX
void ONNXModel::setup_input_output_info() {
    input_node_names_.clear();
    output_node_names_.clear();
    input_shapes_.clear();
    output_shapes_.clear();
    if (session_->GetInputCount() != 1 || session_->GetOutputCount() != 1) {
        throw std::runtime_error("Expected a single-input/output model");
    }

    // Get input node information
    size_t num_input_nodes = session_->GetInputCount();
    input_node_names_.reserve(num_input_nodes);
    input_shapes_.reserve(num_input_nodes);

    for (size_t i = 0; i < num_input_nodes; ++i) {
        // Get input name
        auto input_name = session_->GetInputNameAllocated(
            i, Ort::AllocatorWithDefaultOptions());
        input_node_names_.push_back(std::string(input_name.get()));

        // Get input shape
        Ort::TypeInfo input_type_info = session_->GetInputTypeInfo(i);
        auto input_tensor_info = input_type_info.GetTensorTypeAndShapeInfo();
        auto input_dims = input_tensor_info.GetShape();

        if (input_tensor_info.GetElementType() !=
                ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            input_dims.size() != 2 ||
            (input_dims[0] != 1 && input_dims[0] != -1)) {
            throw std::runtime_error(
                "ONNX input must be float32 [1, observations]");
        }
        // Preserve dynamic dimensions; forward resolves them from the actual
        // input.
        input_shapes_.push_back(input_dims);
    }

    // Get output node information
    size_t num_output_nodes = session_->GetOutputCount();
    output_node_names_.reserve(num_output_nodes);
    output_shapes_.reserve(num_output_nodes);

    for (size_t i = 0; i < num_output_nodes; ++i) {
        // Get output name
        auto output_name = session_->GetOutputNameAllocated(
            i, Ort::AllocatorWithDefaultOptions());
        output_node_names_.push_back(std::string(output_name.get()));

        // Get output shape
        Ort::TypeInfo output_type_info = session_->GetOutputTypeInfo(i);
        auto output_tensor_info = output_type_info.GetTensorTypeAndShapeInfo();
        auto output_dims = output_tensor_info.GetShape();

        if (output_tensor_info.GetElementType() !=
            ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
            throw std::runtime_error("ONNX output must be float32");
        }
        output_shapes_.push_back(output_dims);
    }
}

std::vector<float> ONNXModel::extract_output_data(
    const std::vector<Ort::Value>& outputs) {
    if (outputs.empty()) {
        throw std::runtime_error("No outputs from ONNX model");
    }

    // Get first output tensor
    auto& output = outputs[0];
    const float* output_data = output.GetTensorData<float>();
    const size_t num_elements =
        output.GetTensorTypeAndShapeInfo().GetElementCount();

    // Copy output data to vector
    std::vector<float> result(output_data, output_data + num_elements);

    return result;
}
#endif

// ============================================================================
// ModelFactory Implementation
// ============================================================================

std::unique_ptr<Model> ModelFactory::create_model(ModelType type) {
    switch (type) {
        case ModelType::TORCH:
            return std::make_unique<TorchModel>();
        case ModelType::ONNX:
            return std::make_unique<ONNXModel>();
        default:
            return nullptr;
    }
}

ModelFactory::ModelType ModelFactory::detect_model_type(
    const std::string& model_path) {
    // Extract file extension from path
    std::filesystem::path path(model_path);
    std::string extension = path.extension().string();

    // Convert to lowercase for case-insensitive comparison
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char value) { return std::tolower(value); });

    // Determine model type based on extension
    if (extension == ".pt" || extension == ".pth") {
        return ModelType::TORCH;
    } else if (extension == ".onnx") {
        return ModelType::ONNX;
    } else {
        throw std::runtime_error("Unknown model file extension: " + extension +
                                 ". Supported: .pt, .pth, .onnx");
    }
}

std::unique_ptr<Model> ModelFactory::load_model(const std::string& model_path,
                                                ModelType type) {
    // If type is AUTO, automatically detect model type
    if (type == ModelType::AUTO) {
        type = detect_model_type(model_path);
    }

    // Create and load model
    auto model = create_model(type);
    if (model && model->load(model_path)) {
        return model;
    }
    return nullptr;
}

}  // namespace InferenceRuntime
