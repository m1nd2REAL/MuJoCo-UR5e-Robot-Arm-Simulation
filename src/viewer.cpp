#include "arm_sim/simulation.hpp"

#include <SDL.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <thread>

namespace arm_sim
{
namespace
{
struct Graphics
{
    mjvScene sScene = mjvScene();
    mjrContext sContext = mjrContext();

    explicit Graphics(const mjModel* pModel)
    {
        mjv_defaultScene(&sScene);
        mjr_defaultContext(&sContext);
        mjv_makeScene(pModel, &sScene, 512);
        mjr_makeContext(pModel, &sContext, mjFONTSCALE_150);
    }

    ~Graphics()
    {
        mjr_freeContext(&sContext);
        mjv_freeScene(&sScene);
    }
};

void vUpdateCamera(const SDL_Event& sEvent, const mjModel* pModel, mjvCamera& sCamera, const int iHeight)
{
    if (sEvent.type == SDL_MOUSEWHEEL)
    {
        mjv_moveCamera(pModel, mjMOUSE_ZOOM, 0, -0.08 * sEvent.wheel.y, &sCamera);
    }
    else if (sEvent.type == SDL_MOUSEMOTION && iHeight > 0)
    {
        const double dDx = double(sEvent.motion.xrel) / iHeight;
        const double dDy = double(sEvent.motion.yrel) / iHeight;
        if (sEvent.motion.state & SDL_BUTTON_LMASK)
        {
            mjv_moveCamera(pModel, mjMOUSE_ROTATE_V, dDx, dDy, &sCamera);
        }
        if (sEvent.motion.state & SDL_BUTTON_RMASK)
        {
            mjv_moveCamera(pModel, mjMOUSE_MOVE_V, dDx, dDy, &sCamera);
        }
    }
}
}

void vRunViewer(Simulation& sSimulation)
{
    if (SDL_Init(SDL_INIT_VIDEO) != 0)
    {
        throw std::runtime_error(SDL_GetError());
    }
    struct QuitSDL
    {
        ~QuitSDL()
        {
            SDL_Quit();
        }
    };
    QuitSDL sQuit;
    std::unique_ptr<SDL_Window, decltype(&SDL_DestroyWindow)> pWindow(
        SDL_CreateWindow("UR5e | Joint motion", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1120, 760,
                         SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE),
        SDL_DestroyWindow);
    if (!pWindow)
    {
        throw std::runtime_error(SDL_GetError());
    }
    std::unique_ptr<void, decltype(&SDL_GL_DeleteContext)> pGl(SDL_GL_CreateContext(pWindow.get()),
                                                               SDL_GL_DeleteContext);
    if (!pGl)
    {
        throw std::runtime_error(SDL_GetError());
    }
    SDL_GL_SetSwapInterval(1);

    const auto* const pModel = sSimulation.pGetModel();
    auto* const pData = sSimulation.pGetData();
    Graphics sGraphics(pModel);
    mjvCamera sCamera;
    mjv_defaultFreeCamera(pModel, &sCamera);
    mjvOption sOptions;
    mjv_defaultOption(&sOptions);

    using Clock = std::chrono::steady_clock;
    auto sLast = Clock::now();
    double dRemaining = 0;
    bool bPaused = false;
    while (true)
    {
        const auto sNow = Clock::now();
        const double dElapsed = std::chrono::duration<double>(sNow - sLast).count();
        sLast = sNow;
        mjrRect sViewport = mjrRect();
        SDL_GL_GetDrawableSize(pWindow.get(), &sViewport.width, &sViewport.height);
        SDL_Event sEvent;
        while (SDL_PollEvent(&sEvent))
        {
            if (sEvent.type == SDL_QUIT)
            {
                return;
            }
            if (sEvent.type == SDL_KEYDOWN && !sEvent.key.repeat)
            {
                switch (sEvent.key.keysym.sym)
                {
                    case SDLK_ESCAPE:
                        return;
                    case SDLK_SPACE:
                        bPaused = !bPaused;
                        break;
                    case SDLK_r:
                        sSimulation.vReset();
                        dRemaining = 0;
                        break;
                    case SDLK_c:
                        mjv_defaultFreeCamera(pModel, &sCamera);
                        break;
                    case SDLK_RIGHT:
                        if (bPaused)
                        {
                            sSimulation.vStep();
                        }
                        break;
                }
            }
            vUpdateCamera(sEvent, pModel, sCamera, sViewport.height);
        }

        // 渲染和物理步长解耦，窗口被阻塞时限制追赶时间。
        if (!bPaused)
        {
            dRemaining += std::min(dElapsed, 0.1);
            while (dRemaining >= pModel->opt.timestep)
            {
                sSimulation.vStep();
                dRemaining -= pModel->opt.timestep;
            }
        }
        mj_forward(pModel, pData);
        mjv_updateScene(pModel, pData, &sOptions, nullptr, &sCamera, mjCAT_ALL, &sGraphics.sScene);
        mjr_render(sViewport, &sGraphics.sScene, &sGraphics.sContext);
        char acStatus[192];
        std::snprintf(acStatus, sizeof(acStatus),
                      "%s    %.3f s\nJ1 target   %7.3f rad\nJ1 actual   %7.3f rad",
                      bPaused ? "PAUSED" : "UR5e", pData->time, pData->ctrl[0], pData->qpos[0]);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, sViewport, acStatus, nullptr, &sGraphics.sContext);
        mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, sViewport,
                    "Space  Play / pause     Right  Step     R  Home     C  Camera     Esc  Exit", nullptr,
                    &sGraphics.sContext);
        SDL_GL_SwapWindow(pWindow.get());
        std::this_thread::sleep_until(sNow + std::chrono::microseconds(16667));
    }
}
}
