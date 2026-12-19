#include "arm_sim/ik.hpp"

#include <algorithm>
#include <cmath>

namespace arm_sim
{
bool Ur5eIk::bInit(const mjModel* pModel)
{
    pModel_ = nullptr;
    pWork_.reset();
    if (!pModel || pModel->nq != 6 || pModel->nv != 6 || pModel->nu != 6 || pModel->njnt != 6)
    {
        return false;
    }
    iSite_ = mj_name2id(pModel, mjOBJ_SITE, "attachment_site");
    iHome_ = mj_name2id(pModel, mjOBJ_KEY, "home");
    if (iSite_ < 0 || iHome_ < 0)
    {
        return false;
    }

    // 此模型每轴一个直驱位置伺服。执行器顺序可以与关节顺序不同。
    bool abMapped[6]
    {
    };
    for (int iAct = 0; iAct < 6; ++iAct)
    {
        const int iJoint = pModel->actuator_trnid[2 * iAct];
        if (pModel->actuator_trntype[iAct] != mjTRN_JOINT || iJoint < 0 || iJoint >= 6 ||
            abMapped[iJoint] || pModel->jnt_type[iJoint] != mjJNT_HINGE ||
            pModel->actuator_gear[6 * iAct] != 1.0 ||
            pModel->actuator_gaintype[iAct] != mjGAIN_FIXED ||
            pModel->actuator_biastype[iAct] != mjBIAS_AFFINE ||
            pModel->actuator_gainprm[mjNGAIN * iAct] <= 0 ||
            pModel->actuator_biasprm[mjNBIAS * iAct + 1] != -pModel->actuator_gainprm[mjNGAIN * iAct])
        {
            return false;
        }
        abMapped[iJoint] = true;
    }
    pWork_.reset(mj_makeData(pModel));
    if (!pWork_)
    {
        return false;
    }
    pModel_ = pModel;
    mj_resetDataKeyframe(pModel_, pWork_.get(), iHome_);
    mj_kinematics(pModel_, pWork_.get());
    mju_copy3(sHome_.adPosition, pWork_->site_xpos + 3 * iSite_);
    mju_copy4(sHome_.adQuaternion, pWork_->site_xquat + 4 * iSite_);
    mju_copy(adLast_, pWork_->qpos, 6);
    return true;
}

bool Ur5eIk::bSolve(const Pose* pTarget, const double* pdSeed, double* pdSolution)
{
    if (!pModel_ || !pTarget || !pdSeed || !pdSolution ||
        !std::isfinite(mju_norm3(pTarget->adPosition)) ||
        !(std::abs(mju_norm(pTarget->adQuaternion, 4) - 1.0) < 1e-6))
    {
        return false;
    }

    // 用独立的 mjData 迭代，避免把试探角度写到正在运行的物理仿真中。
    mjData* const pWork = pWork_.get();
    for (int i = 0; i < 6; ++i)
    {
        if (!std::isfinite(pdSeed[i]))
        {
            return false;
        }
        pWork->qpos[i] = pdSeed[i];
    }

    for (int iIteration = 0; iIteration < 60; ++iIteration)
    {
        for (int i = 0; i < 6; ++i)
        {
            if (pModel_->jnt_limited[i])
            {
                pWork->qpos[i] = std::clamp(pWork->qpos[i], pModel_->jnt_range[2 * i],
                                             pModel_->jnt_range[2 * i + 1]);
            }
        }
        mj_kinematics(pModel_, pWork);
        mj_comPos(pModel_, pWork);

        double adError[6], adLocalRotation[3];
        mju_sub3(adError, pTarget->adPosition, pWork->site_xpos + 3 * iSite_);
        // mju_subQuat 返回局部旋转向量，雅可比的角速度分量使用世界坐标系。
        const double* pdQuat = pWork->site_xquat + 4 * iSite_;
        mju_subQuat(adLocalRotation, pTarget->adQuaternion, pdQuat);
        mju_rotVecQuat(adError + 3, adLocalRotation, pdQuat);
        if (mju_norm3(adError) < 1e-8 && mju_norm3(adError + 3) < 1e-8)
        {
            mju_copy(pdSolution, pWork->qpos, 6);
            return true;
        }

        // 阻尼最小二乘 (JᵀJ + λ²I) Δq = Jᵀe，用 Cholesky 求解，避免显式求逆。
        double adJac[36], adNormal[36], adRhs[6], adDelta[6];
        mj_jacSite(pModel_, pWork, adJac, adJac + 18, iSite_);
        mju_sqrMatTD(adNormal, adJac, nullptr, 6, 6);
        mju_mulMatTVec(adRhs, adJac, adError, 6, 6);
        constexpr double dDamping = 0.005;
        for (int i = 0; i < 6; ++i)
        {
            adNormal[6 * i + i] += dDamping * dDamping;
        }
        if (mju_cholFactor(adNormal, 6, 0) != 6)
        {
            return false;
        }
        mju_cholSolve(adDelta, adNormal, adRhs, 6);
        const double dNorm = mju_norm(adDelta, 6);
        if (!std::isfinite(dNorm))
        {
            return false;
        }
        mju_addToScl(pWork->qpos, adDelta, 0.2 / std::max(0.2, dNorm), 6);
    }
    return false;
}
}
