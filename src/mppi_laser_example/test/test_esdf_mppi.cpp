#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "critics/velocity_deadband_critic.hpp"
#include "optimizer.hpp"

namespace
{
using namespace mppi;

void expect(bool value, const char* message)
{
    if (!value) throw std::runtime_error(message);
}

Path pathTo(float x)
{
    Path path;
    path.reset(1);
    path.x(0) = x;
    return path;
}

void configure(EsdfCritic& critic, float weight = 5.0f, float bias = 1.0f)
{
    critic.setParams(weight, 1.0f, 0.0f, 0.6f, 5.0f, 0.5f,
                     0.2, 0.2, 0.1, 0.05f, 4, bias, 0.01f, 0.05f);
    critic.setFootprint({{-0.1f, -0.1f}, {0.1f, -0.1f}, {0.1f, 0.1f}, {-0.1f, 0.1f}});
    expect(critic.isEsdfInitialized(), "valid footprint");
}

void geometry()
{
    RcEsdfMap map;
    map.initialize(0.2, 0.2, 0.1);
    const std::vector<Eigen::Vector2d> polygon{
        {0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}, {0, 0}
    };
    map.generateFromPolygon(polygon);
    double d;
    Eigen::Vector2d g;
    expect(map.query({1.4, 1.5}, d, g) && std::abs(d - 0.4) < 1e-10 &&
           (g - Eigen::Vector2d(1, 0)).norm() < 1e-10, "concave opening outside map");
    expect(map.query({1.0, 1.5}, d, g) && d == 0.0 && g.x() == 1.0, "boundary normal");
    expect(map.query({0.6, 0.6}, d, g) && std::abs(d + std::sqrt(0.32)) < 1e-10,
           "inside concave corner");
    for (int i = 0; i < 2; ++i) {
        Eigen::Vector2d p(0.6, 0.6);
        p[i] += 1e-6;
        Eigen::Vector2d unused;
        double shifted;
        map.query(p, shifted, unused);
        expect(std::abs((shifted - d) / 1e-6 - g[i]) < 1e-5, "gradient finite difference");
    }
    auto reversed = polygon;
    std::reverse(reversed.begin(), reversed.end());
    map.generateFromPolygon(reversed);
    expect(map.query({1.0, 1.5}, d, g) && d == 0.0 && g.x() == 1.0, "reversed winding");
    map.generateFromPolygon({{0, 0}, {1, 1}, {0, 2}, {2, 0}});
    expect(!map.query({0.2, 0.2}, d, g), "self-intersecting replacement");
}

void scoring()
{
    EsdfCritic critic;
    configure(critic);
    State state;
    state.reset(2, 3);
    Trajectories traj;
    traj.reset(2, 3);
    traj.x(0, 1) = 8.0f;
    traj.x(1, 1) = 7.8f;
    traj.x(1, 2) = 7.8f;
    traj.times(0, 1) = traj.times(1, 1) = 1.0f;
    critic.setVoxelSize(1.0f);
    critic.setObstacles({{8.7f, 0.7f}, {8.09f, 0.0f}});
    auto path = pathTo(0.1f);
    xt::xtensor<float, 1> costs = xt::zeros<float>({2});
    float dt = 1.0f;
    std::vector<bool> collisions(2, false);
    CriticData data{state, traj, path, costs, dt, false, {}, {}, nullptr, nullptr, nullptr, &collisions};
    critic.score(data);
    expect(collisions[0] && !collisions[1] && costs(1) == 0.0f,
           "skipped step still checks collisions near goal and outside former grid");

    std::vector<ObstaclePrediction> dyn{{8.0f, 2.0f, 0.0f, -1.75f, 0.16f}};
    critic.setObstacles({});
    data.dynamic_obstacles = &dyn;
    collisions.assign(2, false);
    costs.fill(0.0f);
    critic.score(data);
    expect(collisions[0] && !collisions[1], "dynamic-only prediction with radius");

    auto far_goal = pathTo(15.0f).getGoal();
    data.goal = &far_goal;
    data.dynamic_obstacles = nullptr;
    critic.setObstacles({{8.45f, 0.0f}});
    traj.x(0, 2) = 8.0f;
    costs.fill(0.0f);
    critic.score(data);
    expect(costs(0) > costs(1) && costs(0) > 0.0f, "exact clearance drives the soft cost");
    const auto bias = critic.samplingDirection(traj, 2, {});
    expect(bias.vx < 0.0f && bias.vy == 0.0f && bias.wz == 0.0f, "front obstacle slows forward sampling");

    traj.yaws(0, 2) = static_cast<float>(std::acos(-1.0) / 2.0);
    const auto rotated = critic.samplingDirection(traj, 2, {});
    expect(rotated.vy > 0.0f && std::abs(rotated.vx) < 1e-6f, "gradient uses body-frame axes");
    traj.yaws(0, 2) = 0.0f;
    critic.setObstacles({{8.2f, 0.05f}});
    expect(critic.samplingDirection(traj, 2, {}).wz > 0.0f, "yaw gradient sign");
}

void softCostDuration()
{
    EsdfCritic critic;
    configure(critic);
    critic.setObstacles({{0.3f, 0.0f}});
    const auto path = pathTo(3.0f);
    const auto score = [&](size_t steps, float dt) {
        State state;
        state.reset(1, steps);
        Trajectories trajectory;
        trajectory.reset(1, steps);
        xt::xtensor<float, 1> costs = xt::zeros<float>({1});
        CriticData data{state, trajectory, path, costs, dt, false, {}, {}};
        critic.score(data);
        return costs(0);
    };
    expect(std::abs(score(21, 0.05f) - score(11, 0.1f)) < 1e-6f,
           "soft cost over a fixed duration is independent of the sampling interval");
}

OptimizerSettings settings()
{
    OptimizerSettings s;
    s.time_steps = 5;
    s.thread_count = 2;
    s.model_dt = 0.5f;
    s.gamma = 0.0f;
    s.base_constraints.vx_min = -2.0f;
    s.base_constraints.vx_max = 2.0f;
    s.base_constraints.vy_max = 2.0f;
    s.base_constraints.ax_max = 10.0f;
    s.base_constraints.ay_max = 10.0f;
    s.sampling_std.vx = 0.0f;
    s.sampling_std.vy = 0.0f;
    s.sampling_std.wz = 0.0f;
    return s;
}

class SymmetricSamples : public OmniMotionModel
{
public:
    void applyConstraints(xt::xtensor<float, 2>& vx, xt::xtensor<float, 2>& vy,
                          xt::xtensor<float, 2>&) override
    {
        if (vx.shape(0) != 2) return;
        vx.fill(1.0f);
        xt::view(vy, 0, xt::all()).fill(-1.0f);
        xt::view(vy, 1, xt::all()).fill(1.0f);
    }
};

void optimization()
{
    CriticManager manager;
    auto critic = std::make_unique<EsdfCritic>();
    auto* esdf = critic.get();
    configure(*esdf, 0.0f, 0.0f);
    esdf->setObstacles({{0.5f, 0.0f}});
    manager.addCritic(std::move(critic));
    auto s = settings();
    s.batch_size = 2;
    s.use_sg_filter = true;
    s.shift_control_sequence = true;
    Optimizer optimizer;
    optimizer.initialize(s, std::make_shared<SymmetricSamples>(), &manager, esdf);
    auto cmd = optimizer.evalControl({}, {}, pathTo(5.0f));
    expect(std::abs(cmd.vy) > 0.5f, "weighted collision falls back to a feasible sample");
    const auto trajectory = optimizer.getOptimizedTrajectory();
    expect(std::abs(trajectory(2, 1)) >= 0.4f, "debug trajectory matches the selected rollout before shifting");

    esdf->setObstacles({{0.0f, 0.0f}});
    bool failed = false;
    try {
        optimizer.evalControl({}, {}, pathTo(0.1f));
    } catch (const std::runtime_error&) {
        failed = true;
    }
    expect(failed, "all colliding samples fail even with one iteration");
}

void sampling()
{
    CriticManager manager;
    auto critic = std::make_unique<EsdfCritic>();
    auto* esdf = critic.get();
    configure(*esdf);
    esdf->setObstacles({{0.0f, 0.23f}});
    manager.addCritic(std::move(critic));
    auto s = settings();
    s.batch_size = 512;
    s.model_dt = 0.25f;
    s.gamma = 0.1f;
    s.sampling_std.vy = 0.4f;
    s.use_mean_normalization = true;
    Optimizer optimizer;
    optimizer.initialize(s, std::make_shared<OmniMotionModel>(), &manager, esdf);
    const auto cmd = optimizer.evalControl({}, {}, pathTo(4.0f));
    expect(std::isfinite(cmd.vy), "zero noise axes keep finite control costs");
    const auto& samples = optimizer.getGeneratedTrajectories();
    double unbiased = 0.0;
    double biased = 0.0;
    for (size_t i = 0; i < s.batch_size / 2; ++i) {
        unbiased += samples.y(i, 2);
        biased += samples.y(s.batch_size / 2 + i, 2);
    }
    expect((unbiased - biased) / (s.batch_size / 2) > 0.035,
           "gradient changes actual sampled trajectories before rollout");
}

void detourSampling()
{
    CriticManager manager;
    auto critic = std::make_unique<EsdfCritic>();
    auto* esdf = critic.get();
    configure(*esdf);
    esdf->setObstacles({{0.95f, 0.0f}});
    manager.addCritic(std::move(critic));
    auto s = settings();
    s.batch_size = 192;
    s.time_steps = 24;
    s.model_dt = 0.05f;
    s.sampling_std.vx = 0.1f;
    s.sampling_std.wz = 0.1f;
    Optimizer optimizer;
    optimizer.initialize(s, std::make_shared<DiffDriveMotionModel>(), &manager, esdf);
    const auto lateralRange = [&](float weight) {
        configure(*esdf, 5.0f, weight);
        optimizer.reset();
        optimizer.evalControl({}, {}, pathTo(3.0f));
        const auto& samples = optimizer.getGeneratedTrajectories();
        float left = 0.0f, right = 0.0f;
        for (size_t i = s.batch_size / 2; i < s.batch_size; ++i) {
            left = std::max(left, samples.y(i, s.time_steps - 1));
            right = std::min(right, samples.y(i, s.time_steps - 1));
        }
        return std::array<float, 2>{left, right};
    };
    const auto strong = lateralRange(1.0f);
    const auto weak = lateralRange(0.15f);
    expect(strong[0] > 0.25f && strong[1] < -0.25f,
           "stationary nominal rollout explores both tangents to a frontal obstacle");
    expect(strong[0] - strong[1] > weak[0] - weak[1] + 0.2f,
           "clearance gradient strength changes the steering samples");
}

class DetourScore : public CriticFunction
{
public:
    void initialize() override {}

    void score(CriticData& data) override
    {
        const size_t end = data.trajectories.y.shape(1) - 1;
        for (size_t i = 0; i < data.costs.size(); ++i) {
            const float y = data.trajectories.y(i, end);
            if (std::abs(y) < 0.18f) {
                data.costs(i) += 10.0f;
                continue;
            }
            const int side = y > 0.0f ? 1 : -1;
            if (side != preferred) data.costs(i) += opposite_cost;
            if (side == blocked) (*data.collisions)[i] = true;
        }
    }

    int preferred = 1;
    int blocked = 0;
    float opposite_cost = 0.1f;
};

void detourHysteresis()
{
    CriticManager manager;
    auto critic = std::make_unique<EsdfCritic>();
    auto* esdf = critic.get();
    configure(*esdf, 0.0f);
    esdf->setObstacles({{0.95f, 0.0f}});
    manager.addCritic(std::move(critic));
    auto scores = std::make_unique<DetourScore>();
    auto* guidance = scores.get();
    manager.addCritic(std::move(scores));

    auto s = settings();
    s.batch_size = 256;
    s.time_steps = 24;
    s.model_dt = 0.05f;
    s.temperature = 0.1f;
    s.sampling_std.vx = 0.1f;
    s.sampling_std.wz = 0.1f;
    Optimizer optimizer;
    optimizer.initialize(s, std::make_shared<DiffDriveMotionModel>(), &manager, esdf);

    const auto path = pathTo(3.0f);
    const auto optimize = [&] {
        optimizer.evalControl({}, {}, path);
        return optimizer.getOptimizedTrajectory()(s.time_steps - 1, 1);
    };

    expect(optimize() > 0.18f, "first feasible preferred side is selected");
    guidance->preferred = -1;
    expect(optimize() > 0.18f, "small score changes keep the selected side");
    guidance->opposite_cost = 8.0f;
    expect(optimize() > 0.18f && optimize() > 0.18f, "a brief advantage cannot reverse the detour");
    expect(optimize() < -0.18f, "sustained improvement allows switching sides");
    guidance->blocked = -1;
    expect(optimize() > 0.18f, "collision on the selected side switches to the feasible side");
}

void steeringDeadband()
{
    State state;
    state.reset(3, 1);
    state.wz(1, 0) = 0.04f;
    state.wz(2, 0) = 0.2f;
    Trajectories trajectories;
    trajectories.reset(3, 1);
    auto path = pathTo(3.0f);
    xt::xtensor<float, 1> costs = xt::zeros<float>({3});
    float dt = 0.05f;
    CriticData data{state, trajectories, path, costs, dt, false, {}, {}};
    VelocityDeadbandCritic critic;
    critic.setParams(1.0f, 0.0f, 0.0f, 0.1f);
    critic.score(data);
    expect(costs(0) == 0.0f && costs(1) > 0.0f && costs(2) == 0.0f,
           "zero rotation does not incur angular deadband cost");
}

void steeringAcceleration()
{
    CriticManager critic_manager;
    Optimizer optimizer;
    auto s = settings();
    s.batch_size = 64;
    s.model_dt = 0.05f;
    s.base_constraints.az_max = 2.0f;
    s.sampling_std.wz = 0.3f;
    s.use_sg_filter = true;
    optimizer.initialize(s, std::make_shared<DiffDriveMotionModel>(), &critic_manager);
    const auto cmd = optimizer.evalControl({}, {0.0f, 0.0f, 0.4f}, pathTo(3.0f));
    expect(cmd.wz >= 0.3f - 1e-6f && cmd.wz <= 0.5f + 1e-6f,
           "first command respects angular acceleration after optimization and filtering");
}

void ackermann()
{
    AckermannMotionModel model(0.5f);
    xt::xtensor<float, 2> vx{{0.0f, -0.2f}};
    xt::xtensor<float, 2> vy{{0.0f, 0.0f}};
    xt::xtensor<float, 2> wz{{0.8f, -1.0f}};
    model.applyConstraints(vx, vy, wz);
    expect(wz(0, 0) == 0.0f && wz(0, 1) == -0.4f, "Ackermann steering respects its turning radius");
}
}

int main()
{
    try {
        geometry();
        scoring();
        softCostDuration();
        optimization();
        sampling();
        detourSampling();
        detourHysteresis();
        steeringDeadband();
        steeringAcceleration();
        ackermann();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
