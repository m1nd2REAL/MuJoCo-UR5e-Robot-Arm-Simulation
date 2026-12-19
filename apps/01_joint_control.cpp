#include <cmath>
#include <mujoco/mujoco.h>

// Studio 在每次 mj_step 前调用这里。只改目标角度，实际角度由物理引擎计算。
void vControlJoint(const mjModel* pModel, mjData* pData)
{
    const int iHomeKey = mj_name2id(pModel, mjOBJ_KEY, "home");
    const int iJ1 = mj_name2id(pModel, mjOBJ_ACTUATOR, "shoulder_pan");
    if (iHomeKey < 0 || iJ1 < 0)
    {
        return;
    }

    // 首次运行或重置时，让所有关节从预设姿态出发。
    if (pData->time == 0.0)
    {
        mj_resetDataKeyframe(pModel, pData, iHomeKey);
    }

    constexpr double dTravel = 1.0; // 单程转角，单位 rad
    constexpr double dPeriod = 4.0; // 完成一次往返的秒数
    const double dStart = pModel->key_ctrl[iHomeKey * pModel->nu + iJ1];
    const double dPhase = 2.0 * mjPI * pData->time / dPeriod;
    pData->ctrl[iJ1] = dStart + 0.5 * dTravel * (1.0 - std::cos(dPhase));
}
