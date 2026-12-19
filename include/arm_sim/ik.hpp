#pragma once

#include <memory>
#include <mujoco/mujoco.h>

namespace arm_sim
{
// attachment_site 在世界坐标系中的位置（米）和单位四元数（w, x, y, z）。
struct Pose
{
    double adPosition[3];
    double adQuaternion[4];
};

class Ur5eIk
{
public:
    // 模型由调用者持有。每次载入或重编译模型后都需要重新初始化。
    bool bInit(const mjModel* pModel);
    // 六个转角按 qpos 顺序排列，单位 rad。失败时不修改输出。
    bool bSolve(const Pose* pTarget, const double* pdSeed, double* pdSolution);
    const Pose& sHomePose() const
    {
        return sHome_;
    }

    // Studio 和无窗口测试共用同一条轨迹与位置伺服指令。
    Pose sCircleTarget(double dTime) const;
    bool bControlStep(mjData* pData);
    static constexpr double dPeriod = 8.0;

private:
    const mjModel* pModel_ = nullptr;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> pWork_
    {
        nullptr, mj_deleteData
    };
    int iSite_ = -1;
    int iHome_ = -1;
    Pose sHome_ = Pose();
    double adLast_[6]
    {
    };
};
}
