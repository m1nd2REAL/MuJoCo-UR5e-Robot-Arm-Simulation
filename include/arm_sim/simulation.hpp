#pragma once

#include <array>
#include <memory>
#include <mujoco/mujoco.h>

namespace arm_sim
{
class Simulation
{
public:
    explicit Simulation(const char* pcScenePath);
    void vReset();
    void vStep();

    const mjModel* pGetModel() const
    {
        return pModel_.get();
    }

    mjData* pGetData() const
    {
        return pData_.get();
    }

    static constexpr double dPeriod = 6.0;

private:
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> pModel_
    {
        nullptr, mj_deleteModel
    };
    std::unique_ptr<mjData, decltype(&mj_deleteData)> pData_
    {
        nullptr, mj_deleteData
    };
    int iHomeKey_;
    std::array<int, 6> aiActuatorIds_ = std::array<int, 6>();
};

void vRunViewer(Simulation& sSimulation);
}
