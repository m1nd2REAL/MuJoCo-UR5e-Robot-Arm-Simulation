#include "arm_sim/simulation.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace arm_sim
{
namespace
{
constexpr std::array apcNames
{
    "shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"
};
// 相对于 home 的目标角度变化量，单位为 rad，顺序与 apcNames 一致。
constexpr std::array adOffsets
{
    1.15, 0.53, -0.32, -0.42, 0.67, 1.05
};

int iRequireId(const mjModel* pModel, const mjtObj eType, const char* pcName)
{
    const int iId = mj_name2id(pModel, eType, pcName);
    if (iId < 0)
    {
        throw std::runtime_error(std::string("Missing model element: ") + pcName);
    }
    return iId;
}
}

Simulation::Simulation(const char* pcScenePath)
{
    char acError[2048] = "";
    pModel_.reset(mj_loadXML(pcScenePath, nullptr, acError, sizeof(acError)));
    if (!pModel_)
    {
        throw std::runtime_error(std::string(pcScenePath) + ": " + acError);
    }

    const auto* const pModel = pGetModel();
    iHomeKey_ = iRequireId(pModel, mjOBJ_KEY, "home");
    for (std::size_t zIndex = 0; zIndex < apcNames.size(); ++zIndex)
    {
        aiActuatorIds_[zIndex] = iRequireId(pModel, mjOBJ_ACTUATOR, apcNames[zIndex]);
    }

    pData_.reset(mj_makeData(pModel));
    if (!pData_)
    {
        throw std::runtime_error("mj_makeData failed");
    }
    vReset();
}

void Simulation::vReset()
{
    mj_resetDataKeyframe(pGetModel(), pGetData(), iHomeKey_);
    mj_forward(pGetModel(), pGetData());
}

void Simulation::vStep()
{
    // 用仿真时间采样五次多项式，往返两端的速度和加速度均为零。
    const double dPhase = std::fmod(pData_->time, dPeriod) / dPeriod;
    const double dProgress = 1.0 - std::abs(2.0 * dPhase - 1.0);
    const double dBlend =
        dProgress * dProgress * dProgress * (10.0 + dProgress * (-15.0 + 6.0 * dProgress));
    for (std::size_t zIndex = 0; zIndex < aiActuatorIds_.size(); ++zIndex)
    {
        const int iId = aiActuatorIds_[zIndex];
        // 当前模型的执行器内置位置伺服。运动中只写 ctrl，由 MuJoCo 计算实际关节角。
        pData_->ctrl[iId] = pModel_->key_ctrl[iHomeKey_ * pModel_->nu + iId] + adOffsets[zIndex] * dBlend;
    }
    mj_step(pGetModel(), pGetData());
}
}
