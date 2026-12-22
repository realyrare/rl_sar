/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 *
 * 对比同一策略的 TorchScript(.pt) 与 ONNX(.onnx) 输出，用于确认换成
 * ONNX Runtime 推理后行为不变（RK3588 等板端部署前的必要校验）。
 *
 * 用法:
 *   ./bin/test_model_compare <policy.pt> <policy.onnx> <input_size> [iterations]
 * 例:
 *   ./bin/test_model_compare policy/ancnW1/versions/acr8w_full_noscan57_20261221_v1/robot_lab/policy.pt \
 *                             policy/ancnW1/versions/acr8w_full_noscan57_20261221_v1/robot_lab/policy.onnx 57 50
 * （输入维度按当前版本 config.yaml 的 num_observations：新带装 57，旧骨架 244）
 */

#include <iostream>
#include <vector>
#include <string>
#include <random>
#include <iomanip>
#include <chrono>
#include <cmath>

#include "../library/core/inference_runtime/inference_runtime.hpp"

namespace
{

// 构造一组在真实观测分布内的测试输入（各段量纲不同，见 config.yaml 的 observations）
std::vector<float> make_input(int size, int seed)
{
    std::vector<float> v(size, 0.0f);
    std::mt19937 gen(seed);
    std::uniform_real_distribution<float> u(-1.0f, 1.0f);
    for (int i = 0; i < size; ++i)
    {
        if (i < 3)              // ang_vel  (×0.25)
            v[i] = u(gen) * 0.5f;
        else if (i < 6)         // projected_gravity
            v[i] = (i == 5) ? -1.0f : u(gen) * 0.1f;
        else if (i < 9)         // velocity commands
            v[i] = 0.2f * (i - 5);   // 不作为语义，只要落在 [0, 0.5]
        else if (i < 25)        // joint_pos_rel (12 腿 + 4 轮)
            v[i] = u(gen) * 0.4f;
        else if (i < 41)        // joint_vel (×0.05)
            v[i] = u(gen) * 2.0f;
        else if (i < 57)        // last actions
            v[i] = u(gen) * 0.8f;
        else                    // 244 维版本才有 height_scan；57 维 blind 策略不会走到这里
            v[i] = -0.4f + 0.1f * u(gen);
    }
    return v;
}

double max_abs_diff(const std::vector<float> &a, const std::vector<float> &b)
{
    if (a.size() != b.size())
    {
        return 1e9;
    }
    double m = 0.0;
    for (size_t i = 0; i < a.size(); ++i)
    {
        m = std::max(m, std::fabs((double)a[i] - (double)b[i]));
    }
    return m;
}

double timeit(InferenceRuntime::Model *model, const std::vector<float> &in, int iters, std::vector<float> &out)
{
    // 预热
    out = model->forward({in});
    auto t0 = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < iters; ++i)
    {
        out = model->forward({in});
    }
    auto t1 = std::chrono::high_resolution_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count() / iters;
}

} // namespace

int main(int argc, char **argv)
{
    if (argc < 4)
    {
        std::cout << "用法: " << argv[0] << " <policy.pt> <policy.onnx> <input_size> [iterations]" << std::endl;
        return 1;
    }
    const std::string pt_path = argv[1];
    const std::string onnx_path = argv[2];
    const int input_size = std::stoi(argv[3]);
    const int iters = (argc >= 5) ? std::stoi(argv[4]) : 50;

    auto pt = InferenceRuntime::ModelFactory::load_model(pt_path);
    auto onnx = InferenceRuntime::ModelFactory::load_model(onnx_path);
    if (!pt || !onnx)
    {
        std::cout << "模型加载失败（请确认编译时 USE_TORCH / USE_ONNX 均为 ON）" << std::endl;
        return 1;
    }
    std::cout << "pt   backend: " << pt->get_model_type() << std::endl;
    std::cout << "onnx backend: " << onnx->get_model_type() << std::endl;

    double worst = 0.0;
    const int cases = 5;
    for (int c = 0; c < cases; ++c)
    {
        std::vector<float> in = (c == 0) ? std::vector<float>(input_size, 0.0f) : make_input(input_size, c);
        auto a = pt->forward({in});
        auto b = onnx->forward({in});
        double d = max_abs_diff(a, b);
        worst = std::max(worst, d);
        std::cout << std::fixed << std::setprecision(6)
                  << "case " << c << ": out_dim=" << a.size() << "/" << b.size()
                  << "  max_abs_diff=" << std::scientific << d
                  << "  pt[0:3]=" << std::fixed << std::setprecision(4)
                  << a[0] << "," << a[1] << "," << a[2] << std::endl;
    }

    std::vector<float> tmp;
    std::vector<float> in = make_input(input_size, 1);
    double t_pt = timeit(pt.get(), in, iters, tmp);
    double t_onnx = timeit(onnx.get(), in, iters, tmp);
    std::cout << "\n平均单次推理: pt=" << std::fixed << std::setprecision(3) << t_pt
              << " ms, onnx=" << t_onnx << " ms (各 " << iters << " 次)" << std::endl;

    std::cout << "\n最差 max_abs_diff = " << std::scientific << worst << std::endl;
    if (worst < 1e-4)
    {
        std::cout << "结论: 两个后端数值一致（<1e-4），可直接切 ONNX 推理" << std::endl;
        return 0;
    }
    std::cout << "结论: 差异偏大，先检查导出脚本与输入顺序" << std::endl;
    return 2;
}
