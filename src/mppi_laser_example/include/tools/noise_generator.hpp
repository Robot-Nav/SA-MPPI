#ifndef MPPI_TOOLS_NOISE_GENERATOR_HPP_
#define MPPI_TOOLS_NOISE_GENERATOR_HPP_

#include <condition_variable>
#include <mutex>
#include <random>
#include <thread>

#include <xtensor/xtensor.hpp>
#include <xtensor/xnoalias.hpp>
#include <xtensor/xrandom.hpp>
#include <xtensor/xview.hpp>

#include "models/optimizer_settings.hpp"
#include "models/control_sequence.hpp"
#include "models/state.hpp"

namespace mppi
{

class NoiseGenerator
{
public:
    ~NoiseGenerator() { shutdown(); }

    void initialize(const OptimizerSettings& settings, bool is_holonomic)
    {
        shutdown();
        {
            const std::lock_guard<std::mutex> lock(noise_lock_);
            active_ = true;
        }
        reset(settings, is_holonomic);
        noise_thread_ = std::thread(&NoiseGenerator::noiseThread, this);
    }

    void shutdown()
    {
        {
            const std::lock_guard<std::mutex> lock(noise_lock_);
            active_ = false;
        }
        noise_cond_.notify_all();
        if (noise_thread_.joinable()) noise_thread_.join();
    }

    void generateNextNoises()
    {
        {
            const std::lock_guard<std::mutex> lock(noise_lock_);
            pending_ = true;
        }
        noise_cond_.notify_all();
    }

    void setNoisedControls(State& state, const ControlSequence& sequence)
    {
        std::unique_lock<std::mutex> lock(noise_lock_);
        noise_cond_.wait(lock, [this]() { return !pending_ || !active_; });
        if (!active_) return;
        xt::noalias(state.cvx) = xt::view(sequence.vx, xt::newaxis(), xt::all()) + noises_vx_;
        xt::noalias(state.cwz) = xt::view(sequence.wz, xt::newaxis(), xt::all()) + noises_wz_;
        if (is_holonomic_) {
            xt::noalias(state.cvy) = xt::view(sequence.vy, xt::newaxis(), xt::all()) + noises_vy_;
        }
    }

    void reset(const OptimizerSettings& settings, bool is_holonomic)
    {
        {
            const std::lock_guard<std::mutex> lock(noise_lock_);
            settings_ = settings;
            is_holonomic_ = is_holonomic;
            pending_ = true;
        }
        noise_cond_.notify_all();
    }

    void setHolonomic(bool is_holonomic)
    {
        {
            const std::lock_guard<std::mutex> lock(noise_lock_);
            is_holonomic_ = is_holonomic;
            pending_ = true;
        }
        noise_cond_.notify_all();
    }

private:
    void noiseThread()
    {
        std::unique_lock<std::mutex> lock(noise_lock_);
        while (true) {
            noise_cond_.wait(lock, [this]() { return pending_ || !active_; });
            if (!active_) return;

            const auto& stddev = settings_.sampling_std;
            generate(noises_vx_, stddev.vx);
            generate(noises_wz_, stddev.wz);
            if (is_holonomic_) generate(noises_vy_, stddev.vy);

            pending_ = false;
            lock.unlock();
            noise_cond_.notify_all();
            lock.lock();
        }
    }

    void generate(xt::xtensor<float, 2>& noise, float stddev)
    {
        const std::array<size_t, 2> shape{settings_.batch_size, settings_.time_steps};
        if (stddev > 0.0f) {
            xt::noalias(noise) = xt::random::randn<float>(shape, 0.0f, stddev, engine_);
        } else {
            xt::noalias(noise) = xt::zeros<float>(shape);
        }
    }

    xt::xtensor<float, 2> noises_vx_, noises_vy_, noises_wz_;
    OptimizerSettings settings_;
    bool is_holonomic_ = false;
    std::mt19937 engine_{std::random_device{}()};
    std::thread noise_thread_;
    std::condition_variable noise_cond_;
    std::mutex noise_lock_;
    bool active_ = false;
    bool pending_ = false;
};

}

#endif
