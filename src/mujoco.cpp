// 只留头文件与命名空间
#include <mujoco/mujoco.h>
#define private public
#include "glfw_adapter.h"
#undef private
#include "simulate.h"
#include "array_safety.h"
// 把你的桥接头放进来（无手柄、仅Go2）
#include "RobotBridge.hpp"

namespace {
namespace mj = ::mujoco;
namespace mju = ::mujoco::sample_util;

// 原版常数
const double syncMisalign = 0.1;
const double simRefreshFraction = 0.7;
const int kErrorLength = 1024;

mjModel* m = nullptr;
mjData*  d = nullptr;
mjtNum*  ctrlnoise = nullptr;
} // namespace

using Seconds = std::chrono::duration<double>;

// 原版 LoadModel 函数一字不动
mjModel* LoadModel(const char* file, mj::Simulate& sim) {
    char filename[mj::Simulate::kMaxFilenameLength];
    mju::strcpy_arr(filename, file);
    if (!filename[0]) return nullptr;

    char loadError[kErrorLength] = "";
    mjModel* mnew = nullptr;
    if (mju::strlen_arr(filename) > 4 &&
        !std::strncmp(filename + mju::strlen_arr(filename) - 4, ".mjb",
                      mju::sizeof_arr(filename) - mju::strlen_arr(filename) + 4)) {
        mnew = mj_loadModel(filename, nullptr);
        if (!mnew) mju::strcpy_arr(loadError, "could not load binary model");
    } else {
        mnew = mj_loadXML(filename, nullptr, loadError, kErrorLength);
        int len = mju::strlen_arr(loadError);
        if (len && loadError[len - 1] == '\n') loadError[len - 1] = '\0';
    }
    mju::strcpy_arr(sim.load_error, loadError);
    if (!mnew) {
        std::printf("%s\n", loadError);
        return nullptr;
    }
    if (loadError[0]) {
        std::printf("Model compiled, but simulation warning (paused):\n  %s\n", loadError);
        sim.run = 0;
    }
    return mnew;
}

// 原版 PhysicsLoop 只删弹性带 & SDK 调用
void PhysicsLoop(mj::Simulate& sim) {
    std::chrono::time_point<mj::Simulate::Clock> syncCPU;
    mjtNum syncSim = 0;
    while (!m || !d)                    // 必须等模型加载完成
       std::this_thread::sleep_for(std::chrono::milliseconds(50));
    // 启动你自己的 DDS 桥（仅 Go2，无手柄）
    RobotBridge bridge(m, d);
    bridge.start();

    while (!sim.exitrequest.load()) {
        if (sim.droploadrequest.load()) {
            sim.LoadMessage(sim.dropfilename);
            mjModel* mnew = LoadModel(sim.dropfilename, sim);
            sim.droploadrequest.store(false);
            mjData* dnew = mnew ? mj_makeData(mnew) : nullptr;
            if (mnew && dnew) {
                sim.Load(mnew, dnew, sim.dropfilename);
                mj_deleteData(d); mj_deleteModel(m);
                m = mnew; d = dnew; mj_forward(m, d);
                free(ctrlnoise);
                ctrlnoise = (mjtNum*)malloc(sizeof(mjtNum) * m->nu);
                mju_zero(ctrlnoise, m->nu);
            } else {
                sim.LoadMessageClear();
            }
        }

        if (sim.uiloadrequest.load()) {
            sim.uiloadrequest.fetch_sub(1);
            sim.LoadMessage(sim.filename);
            mjModel* mnew = LoadModel(sim.filename, sim);
            mjData* dnew = mnew ? mj_makeData(mnew) : nullptr;
            if (mnew && dnew) {
                sim.Load(mnew, dnew, sim.filename);
                mj_deleteData(d); mj_deleteModel(m);
                m = mnew; d = dnew; mj_forward(m, d);
                free(ctrlnoise);
                ctrlnoise = (mjtNum*)malloc(sizeof(mjtNum) * m->nu);
                mju_zero(ctrlnoise, m->nu);
            } else {
                sim.LoadMessageClear();
            }
        }
        if (sim.run && sim.busywait) std::this_thread::yield();
        else std::this_thread::sleep_for(std::chrono::milliseconds(1));

        const std::unique_lock<std::recursive_mutex> lock(sim.mtx);
        if (m) {
            if (sim.run) {
                mj_step(m, d);
                bridge.run();          // ← 唯一新增：发布 LowState
                sim.AddToHistory();
            } else {
                mj_forward(m, d);
                sim.speed_changed = true;
            }
        }
    }
}

// 原版 PhysicsThread 一字不动
void PhysicsThread(mj::Simulate* sim, const char* filename) {
    if (filename) {
        sim->LoadMessage(filename);
        m = LoadModel(filename, *sim);
        if (m) d = mj_makeData(m);
        if (d) {
            sim->Load(m, d, filename);
            mj_forward(m, d);
            free(ctrlnoise);
            ctrlnoise = (mjtNum*)malloc(sizeof(mjtNum) * m->nu);
            mju_zero(ctrlnoise, m->nu);
        } else {
            sim->LoadMessageClear();
        }
    }
    PhysicsLoop(*sim);
    free(ctrlnoise);
    mj_deleteData(d);
    mj_deleteModel(m);
    exit(0);
}

// 键盘回调：只留 BACKSPACE 复位，其余删掉
void user_key_cb(GLFWwindow* window, int key, int scancode, int act, int mods) {
    if (act == GLFW_PRESS && key == GLFW_KEY_BACKSPACE) {
        mj_resetData(m, d);
        mj_forward(m, d);
    }
}



//------------------------------------------ main --------------------------------------------------
int main(int argc, char** argv) {
    std::printf("MuJoCo version %s\n", mj_versionString());
    if (mjVERSION_HEADER != mj_version()) mju_error("Headers and library have different versions");

    // 直接命令行取模型，不读 yaml
    const char* model_file = "../scene.xml";

    mjvCamera cam; mjv_defaultCamera(&cam);
    mjvOption opt; mjv_defaultOption(&opt);
    mjvPerturb pert; mjv_defaultPerturb(&pert);
    auto sim = std::make_unique<mj::Simulate>(
        std::make_unique<mj::GlfwAdapter>(), &cam, &opt, &pert, false);
    // 启动物理线程（原版线程模型保留）
    std::thread physicsthreadhandle(&PhysicsThread, sim.get(), model_file);
    // 注册键盘回调（只留复位）
    glfwSetKeyCallback(static_cast<mj::GlfwAdapter*>(sim->platform_ui.get())->window_, user_key_cb);
    // 阻塞渲染
    sim->RenderLoop();
    physicsthreadhandle.join();
    return 0;
}
