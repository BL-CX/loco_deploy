/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef INFERENCE_RUNTIME_HPP
#define INFERENCE_RUNTIME_HPP

#include <memory>
#include <string>
#include <vector>

namespace InferenceRuntime {

/**
 * @brief Model interface base class
 *
 * Defines common interface for model loading and inference, supporting both
 * Torch and ONNX backends
 */
class Model {
public:
    virtual ~Model() = default;

    /**
     * @brief Load model file
     * @param model_path Model file path
     * @return Returns true if loading succeeds, false if it fails
     */
    virtual bool load(const std::string& model_path) = 0;

    /**
     * @brief Check if model is loaded
     * @return Returns true if loaded, false otherwise
     */
    virtual bool is_loaded() const = 0;

    /**
     * @brief Forward inference (single input, supports initializer list)
     * @param inputs Vector of input data vectors (usually single element)
     * @return Inference result vector; empty when inference fails
     */
    virtual std::vector<float> forward(
        const std::vector<std::vector<float>>& inputs) = 0;

    /**
     * @brief Get model type string
     * @return Model type ("torch" or "onnx")
     */
    virtual std::string get_model_type() const = 0;
};

/**
 * @brief Model factory class
 *
 * Responsible for creating and loading different types of models
 */
class ModelFactory {
public:
    /**
     * @brief Model type enumeration
     */
    enum class ModelType {
        TORCH,  ///< TorchScript model
        ONNX,   ///< ONNX model
        AUTO    ///< Automatically detect model type
    };

    /**
     * @brief Create model of specified type
     * @param type Model type
     * @return Model smart pointer
     */
    static std::unique_ptr<Model> create_model(
        ModelType type = ModelType::AUTO);

    /**
     * @brief Detect model type based on file path
     * @param model_path Model file path
     * @return Detected model type
     */
    static ModelType detect_model_type(const std::string& model_path);

    /**
     * @brief Load model file
     * @param model_path Model file path
     * @param type Model type (default: auto-detect)
     * @return Successfully loaded model smart pointer, returns nullptr on
     * failure
     */
    static std::unique_ptr<Model> load_model(const std::string& model_path,
                                             ModelType type = ModelType::AUTO);
};

}  // namespace InferenceRuntime

#endif  // INFERENCE_RUNTIME_HPP
