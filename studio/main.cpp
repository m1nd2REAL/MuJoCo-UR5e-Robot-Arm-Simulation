#include <filesystem>
#include "absl/flags/parse.h"
#include "studio/launcher.h"
#include "studio/ux/plugin.h"

void vControlJoint(const mjModel* pModel, mjData* pData);

int main(int iArgc, char** ppcArgv)
{
    absl::ParseCommandLine(iArgc, ppcArgv);
    namespace studio = mujoco::studio;

    // 只在本工程的场景中启用测试，拖入其他 XML 时交还手动控制。
    studio::ModelPlugin sTest;
    sTest.name = "UR5e J1";
    sTest.post_model_loaded = [](studio::ModelPlugin* pSelf, const mjModel*, const char* pcPath)
    {
        std::error_code sErrorCode;
        pSelf->pre_step = nullptr;
        if (pcPath && std::filesystem::equivalent(pcPath, ARM_SCENE, sErrorCode))
        {
            pSelf->pre_step = [](studio::ModelPlugin*, const mjModel* pModel, mjData* pData)
            {
                vControlJoint(pModel, pData);
            };
        }
    };
    studio::RegisterPlugin(sTest);

    studio::LauncherConfig sConfig;
    sConfig.title = "MuJoCo Studio | UR5e J1";
    sConfig.model_file = std::filesystem::canonical(ARM_SCENE).string();
    return studio::LaunchStudio(iArgc, ppcArgv, sConfig);
}
