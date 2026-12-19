#include "arm_sim/simulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace
{
void vCheckMotion(arm_sim::Simulation& sSimulation)
{
    const auto* const pModel = sSimulation.pGetModel();
    const auto* const pData = sSimulation.pGetData();
    if (pModel->nq != 6 || pModel->nv != 6 || pModel->nu != 6)
    {
        throw std::runtime_error("Expected six axes");
    }

    // 同一关节的起始角和峰值位移按相同的轴序记录。
    struct JointMotion
    {
        std::array<double, 6> adStart;
        std::array<double, 6> adTravel;
    };
    JointMotion sMotion = JointMotion();
    std::copy_n(pData->qpos, 6, sMotion.adStart.begin());
    const int iSteps = std::lround(sSimulation.dPeriod / pModel->opt.timestep);
    int iContactSteps = 0;
    for (int iStep = 0; iStep < iSteps; ++iStep)
    {
        sSimulation.vStep();
        if (pData->ncon)
        {
            ++iContactSteps;
        }
        for (int iJoint = 0; iJoint < 6; ++iJoint)
        {
            if (!std::isfinite(pData->qpos[iJoint]) || !std::isfinite(pData->qvel[iJoint]))
            {
                throw std::runtime_error("Non-finite joint state");
            }
            sMotion.adTravel[iJoint] =
                std::max(sMotion.adTravel[iJoint], std::abs(pData->qpos[iJoint] - sMotion.adStart[iJoint]));
        }
    }

    std::cout << iSteps << " steps, " << pData->time << " s, steps with contacts: " << iContactSteps
              << '\n';
    if (iContactSteps || std::abs(pData->time - sSimulation.dPeriod) > 1e-6)
    {
        throw std::runtime_error("Unexpected contact or simulation time");
    }
    for (const auto& sWarning : pData->warning)
    {
        if (sWarning.number)
        {
            throw std::runtime_error("MuJoCo warning during motion");
        }
    }
    for (int iJoint = 0; iJoint < 6; ++iJoint)
    {
        const double dError = std::abs(pData->qpos[iJoint] - sMotion.adStart[iJoint]);
        std::cout << "J" << iJoint + 1 << " peak displacement " << sMotion.adTravel[iJoint]
                  << " rad, return error " << dError << " rad\n";
        if (sMotion.adTravel[iJoint] < 0.1 || dError > 0.05)
        {
            throw std::runtime_error("Round trip failed");
        }
    }

    sSimulation.vReset();
    if (pData->time != 0 || !std::equal(sMotion.adStart.begin(), sMotion.adStart.end(), pData->qpos))
    {
        throw std::runtime_error("Home reset failed");
    }
}
}

int main(int iArgc, char** ppcArgv)
try
{
    if (iArgc > 2 || (iArgc == 2 && std::string_view(ppcArgv[1]) != "--headless"))
    {
        std::cerr << "Usage: ur5e_sim [--headless]\n";
        return 2;
    }

    arm_sim::Simulation sSimulation(ARM_SCENE);
    std::cout << "MuJoCo " << mj_versionString()
              << " | UR5e | dt = " << sSimulation.pGetModel()->opt.timestep << " s" << std::endl;
    if (iArgc == 2)
    {
        vCheckMotion(sSimulation);
    }
    else
    {
        arm_sim::vRunViewer(sSimulation);
    }
    return 0;
}
catch (const std::exception& sError)
{
    std::cerr << sError.what() << '\n';
    return 1;
}
