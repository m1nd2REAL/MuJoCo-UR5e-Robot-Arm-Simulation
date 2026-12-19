#include "arm_sim/ik.hpp"

#include <algorithm>
#include <cmath>

namespace arm_sim
{
Pose Ur5eIk::sCircleTarget(const double dTime) const
{
    // 从 home 出发，在世界 XZ 平面画圆。起点和终点的目标速度均为零。
    constexpr double dRadius = 0.10;
    const double dPhase = 2.0 * mjPI * std::fmod(dTime, dPeriod) / dPeriod;
    const double dAngle = dPhase - std::sin(dPhase);
    Pose sTarget = sHome_;
    sTarget.adPosition[0] += dRadius * std::sin(dAngle);
    sTarget.adPosition[2] += dRadius * (std::cos(dAngle) - 1.0);
    return sTarget;
}

bool Ur5eIk::bControlStep(mjData* pData)
{
    if (!pModel_ || !pData)
    {
        return false;
    }
    if (pData->time == 0.0)
    {
        mj_resetDataKeyframe(pModel_, pData, iHome_);
        mju_copy(adLast_, pData->qpos, 6);
    }

    const Pose sTarget = sCircleTarget(pData->time);
    double adGoal[6];
    if (!bSolve(&sTarget, adLast_, adGoal))
    {
        return false;
    }

    // 位置伺服输出 kp*(ctrl-q)-kd*qvel。补偿目标速度和重力，降低跟踪滞后。
    // bSolve 成功后，工作区的 qpos 与 adGoal 一致，qvel 保持为零。
    mj_forward(pModel_, pWork_.get());
    for (int iAct = 0; iAct < 6; ++iAct)
    {
        const int iJoint = pModel_->actuator_trnid[2 * iAct];
        const double dKp = pModel_->actuator_gainprm[mjNGAIN * iAct];
        const double dKd = -pModel_->actuator_biasprm[mjNBIAS * iAct + 2];
        const double dVelocity = (adGoal[iJoint] - adLast_[iJoint]) / pModel_->opt.timestep;
        const double dCtrl = adGoal[iJoint] + (dKd * dVelocity + pWork_->qfrc_bias[iJoint]) / dKp;
        pData->ctrl[iAct] = pModel_->actuator_ctrllimited[iAct]
            ? std::clamp(dCtrl, pModel_->actuator_ctrlrange[2 * iAct], pModel_->actuator_ctrlrange[2 * iAct + 1])
            : dCtrl;
    }
    mju_copy(adLast_, adGoal, 6);
    return true;
}
}
