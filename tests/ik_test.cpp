#include "arm_sim/ik.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace
{
void vCheck(const bool bOk, const char* pcMessage)
{
    if (!bOk)
    {
        throw std::runtime_error(pcMessage);
    }
}

struct Error
{
    double dMeters;
    double dRadians;
};

Error sMeasure(const mjModel* pModel, mjData* pData, const int iSite, const arm_sim::Pose& sTarget)
{
    // 步进后的 site 数据要按最新的 qpos 重算。
    mj_kinematics(pModel, pData);
    double adRotation[3];
    mju_subQuat(adRotation, sTarget.adQuaternion, pData->site_xquat + 4 * iSite);
    return
    {
        mju_dist3(sTarget.adPosition, pData->site_xpos + 3 * iSite), mju_norm3(adRotation)
    };
}
}

int main(int iArgc, char** ppcArgv)
try
{
    vCheck(iArgc == 2, "Expected scene.xml path");
    char acError[1024] = "";
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> pModel(
        mj_loadXML(ppcArgv[1], nullptr, acError, sizeof(acError)), mj_deleteModel);
    vCheck(pModel != nullptr, acError);
    arm_sim::Ur5eIk sIk;
    vCheck(sIk.bInit(pModel.get()), "Unexpected model");
    std::unique_ptr<mjData, decltype(&mj_deleteData)> pData(mj_makeData(pModel.get()), mj_deleteData);
    vCheck(pData != nullptr, "Cannot allocate test data");
    const int iSite = mj_name2id(pModel.get(), mjOBJ_SITE, "attachment_site");
    mj_resetDataKeyframe(pModel.get(), pData.get(), mj_name2id(pModel.get(), mjOBJ_KEY, "home"));

    // 同时改变位置和姿态，排除仅解位置或仅支持固定姿态的实现。
    arm_sim::Pose sTarget = sIk.sHomePose();
    sTarget.adPosition[0] += 0.05;
    const double adAxis[3]
    {
        1, 0, 0
    };
    double adRotation[4];
    mju_axisAngle2Quat(adRotation, adAxis, 0.15);
    mju_mulQuat(sTarget.adQuaternion, adRotation, sIk.sHomePose().adQuaternion);
    double adSolution[6];
    vCheck(sIk.bSolve(&sTarget, pData->qpos, adSolution), "Reachable target rejected");
    mju_copy(pData->qpos, adSolution, 6);
    const Error sError = sMeasure(pModel.get(), pData.get(), iSite, sTarget);
    std::printf("Pose IK residual: %.3g m, %.3g rad\n", sError.dMeters, sError.dRadians);
    vCheck(sError.dMeters < 1e-7 && sError.dRadians < 1e-7, "IK residual too large");
    sTarget.adPosition[0] = 5.0;
    vCheck(!sIk.bSolve(&sTarget, pData->qpos, adSolution), "Unreachable target accepted");
    sTarget = sIk.sHomePose();
    sTarget.adQuaternion[0] = std::numeric_limits<double>::quiet_NaN();
    vCheck(!sIk.bSolve(&sTarget, pData->qpos, adSolution), "Invalid quaternion accepted");
    vCheck(std::equal(adSolution, adSolution + 6, pData->qpos), "Overwrote last valid solution");

    const auto sBottom = sIk.sCircleTarget(0.5 * sIk.dPeriod);
    vCheck(std::abs(sIk.sHomePose().adPosition[2] - sBottom.adPosition[2] - 0.2) < 1e-9,
           "Expected a 20 cm vertical diameter");
    Error sPeak = Error();
    const int iSteps = std::lround(sIk.dPeriod / pModel->opt.timestep);
    for (int i = 0; i < iSteps; ++i)
    {
        vCheck(sIk.bControlStep(pData.get()), "Circle IK failed");
        mj_step(pModel.get(), pData.get());
        const Error sCurrent = sMeasure(pModel.get(), pData.get(), iSite, sIk.sCircleTarget(pData->time));
        vCheck(std::isfinite(sCurrent.dMeters) && std::isfinite(sCurrent.dRadians), "Non-finite state");
        sPeak.dMeters = std::max(sPeak.dMeters, sCurrent.dMeters);
        sPeak.dRadians = std::max(sPeak.dRadians, sCurrent.dRadians);
        vCheck(!pData->ncon, "Unexpected contact");
        for (int iAxis = 0; iAxis < 6; ++iAxis)
        {
            vCheck(pData->ctrl[iAxis] >= pModel->actuator_ctrlrange[2 * iAxis] &&
                   pData->ctrl[iAxis] <= pModel->actuator_ctrlrange[2 * iAxis + 1], "Control limit exceeded");
            vCheck(pData->qpos[iAxis] >= pModel->jnt_range[2 * iAxis] &&
                   pData->qpos[iAxis] <= pModel->jnt_range[2 * iAxis + 1], "Joint limit exceeded");
        }
    }
    std::printf("%d steps, peak tracking error: %.4f mm, %.4f deg\n", iSteps,
                1000 * sPeak.dMeters, 180 * sPeak.dRadians / mjPI);
    vCheck(std::abs(pData->time - sIk.dPeriod) < 1e-6, "Simulation reset during motion");
    vCheck(sPeak.dMeters < 0.003 && sPeak.dRadians < 0.01, "Tracking error too large");
    for (const auto& sWarning : pData->warning)
    {
        vCheck(sWarning.number == 0, "MuJoCo warning");
    }
    return 0;
}
catch (const std::exception& sError)
{
    std::fprintf(stderr, "%s\n", sError.what());
    return 1;
}
