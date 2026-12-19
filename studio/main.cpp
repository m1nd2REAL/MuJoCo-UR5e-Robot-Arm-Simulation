#include <cstdio>
#include <filesystem>
#include "absl/flags/flag.h"
#include "absl/flags/parse.h"
#include "arm_sim/ik.hpp"
#include "studio/launcher.h"
#include "studio/ux/plugin.h"

ABSL_FLAG(bool, ik, false, "Track a Cartesian circle with the UR5e end effector");

void vControlJoint(const mjModel* pModel, mjData* pData);

namespace
{
namespace studio = mujoco::studio;

struct IkDemo
{
    arm_sim::Ur5eIk sIk;
    bool bActive = false;
    bool bFailed = false;
};

void vTrackCircle(studio::ModelPlugin* pSelf, const mjModel*, mjData* pData)
{
    auto* pDemo = static_cast<IkDemo*>(pSelf->data);
    if (pData->time == 0.0)
    {
        pDemo->bFailed = false;
    }
    if (!pDemo->bFailed && !pDemo->sIk.bControlStep(pData))
    {
        pDemo->bFailed = true;
        std::fprintf(stderr, "IK failed at %.3f s. Holding controls until reset.\n", pData->time);
    }
}

// 只向渲染场景添加参考轨迹，避免引入额外碰撞体和自由度。
void vDrawCircle(studio::ScenePlugin* pSelf, const mjModel*, mjData* pData, mjvScene* pScene)
{
    const auto* pDemo = static_cast<const IkDemo*>(pSelf->data);
    constexpr int iSegments = 96;
    if (!pDemo->bActive || pScene->maxgeom - pScene->ngeom < iSegments + 1)
    {
        return;
    }
    const auto& sIk = pDemo->sIk;
    const float afLine[4]
    {
        0.10f, 0.85f, 0.88f, 1.0f
    };
    auto sFrom = sIk.sHomePose();
    for (int i = 1; i <= iSegments; ++i)
    {
        const auto sTo = sIk.sCircleTarget(sIk.dPeriod * i / iSegments);
        mjvGeom* pGeom = &pScene->geoms[pScene->ngeom++];
        mjv_initGeom(pGeom, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, afLine);
        mjv_connector(pGeom, mjGEOM_CAPSULE, 0.002, sFrom.adPosition, sTo.adPosition);
        sFrom = sTo;
    }
    const float afPoint[4]
    {
        1.0f, 0.35f, 0.02f, 1.0f
    };
    const double adSize[3]
    {
        0.012, 0.012, 0.012
    };
    const auto sTarget = sIk.sCircleTarget(pData->time);
    mjv_initGeom(&pScene->geoms[pScene->ngeom++], mjGEOM_SPHERE,
                 adSize, sTarget.adPosition, nullptr, afPoint);
}
}

int main(int iArgc, char** ppcArgv)
{
    absl::ParseCommandLine(iArgc, ppcArgv);
    IkDemo sDemo;
    const bool bIk = absl::GetFlag(FLAGS_ik);

    // 只在本工程的场景中启用测试，拖入其他 XML 时交还手动控制。
    studio::ModelPlugin sTest;
    sTest.name = bIk ? "UR5e IK" : "UR5e J1";
    sTest.data = bIk ? &sDemo : nullptr;
    sTest.post_model_loaded = [](studio::ModelPlugin* pSelf, const mjModel* pModel, const char* pcPath)
    {
        std::error_code sErrorCode;
        pSelf->pre_step = nullptr;
        const bool bScene = pcPath && std::filesystem::equivalent(pcPath, ARM_SCENE, sErrorCode);
        if (auto* pDemo = static_cast<IkDemo*>(pSelf->data))
        {
            pDemo->bActive = bScene && pDemo->sIk.bInit(pModel);
            pDemo->bFailed = false;
            if (pDemo->bActive)
            {
                pSelf->pre_step = vTrackCircle;
            }
            else if (bScene)
            {
                std::fprintf(stderr, "Cannot initialize UR5e IK for this model.\n");
            }
        }
        else if (bScene)
        {
            pSelf->pre_step = [](studio::ModelPlugin*, const mjModel* pModel, mjData* pData)
            {
                vControlJoint(pModel, pData);
            };
        }
    };
    studio::RegisterPlugin(sTest);

    if (bIk)
    {
        studio::ScenePlugin sPath;
        sPath.name = "UR5e IK reference";
        sPath.data = &sDemo;
        sPath.enhance_scene = vDrawCircle;
        studio::RegisterPlugin(sPath);
    }

    studio::LauncherConfig sConfig;
    sConfig.title = bIk ? "MuJoCo Studio | UR5e IK" : "MuJoCo Studio | UR5e J1";
    sConfig.model_file = std::filesystem::canonical(ARM_SCENE).string();
    return studio::LaunchStudio(iArgc, ppcArgv, sConfig);
}
