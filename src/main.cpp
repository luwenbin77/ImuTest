// IMU 测试工具（可视化上位机）
// 支持 Hipnuc CH0X0/HI04/HI12/HI13/HI14/HI50 系列二进制协议（HI91/HI92）
// 功能: 串口连接、实时曲线、数据面板、3D 姿态立方体、指令控制台、CSV 记录、模拟数据
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

#include "imu_protocol.h"
#include "serial_port.h"

#include <GLFW/glfw3.h>

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ---------------------------------------------------------------------------
// 共享状态（读线程 <-> UI 线程）
// ---------------------------------------------------------------------------
static constexpr size_t kMaxHistory = 6000; // 约 60s @100Hz

struct SharedState {
    std::mutex mu;
    std::deque<imu::ImuSample> history;
    imu::ImuSample latest;
    bool     has_data = false;

    uint64_t frame_count = 0;
    uint64_t crc_errors  = 0;
    uint64_t bytes_rx    = 0;
    double   rate_hz     = 0.0;

    std::string ascii_log;   // 模块 ASCII 回显 / 指令记录
    std::string port_error;  // 串口错误信息

    std::deque<std::string> pending_cmds;  // UI -> 串口线程的待发指令队列
                                          // (串口在子线程内打开, UI 线程无法直接写)

    std::ofstream csv;       // CSV 记录
    uint64_t csv_count = 0;
};

static SharedState g_shared;
static std::atomic<bool> g_running{true};

static double now_s() {
    using namespace std::chrono;
    return duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
}

static void append_ascii(uint8_t b) {
    SharedState& s = g_shared;
    if (b == '\r') return;
    s.ascii_log.push_back(static_cast<char>(b));
    if (s.ascii_log.size() > 8192)
        s.ascii_log.erase(0, s.ascii_log.size() - 8192);
}

static void push_sample(const imu::ImuSample& smp) {
    SharedState& s = g_shared;
    s.history.push_back(smp);
    s.latest = smp;
    s.has_data = true;
    while (s.history.size() > kMaxHistory) s.history.pop_front();
}

static void write_csv_line(const imu::ImuSample& s) {
    SharedState& st = g_shared;
    if (!st.csv.is_open()) return;
    std::ofstream& f = st.csv;
    if (st.csv_count == 0) {
        f << "time_s,tag,timestamp_ms,temp_C,pressure_Pa,"
             "acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z,mag_x,mag_y,mag_z,"
             "roll_deg,pitch_deg,yaw_deg,quat_w,quat_x,quat_y,quat_z\n";
    }
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "%.3f,%u,%u,%.1f,%.1f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,"
                  "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f,%.6f\n",
                  s.t, s.tag, s.timestamp, s.temp, s.pressure,
                  s.acc[0], s.acc[1], s.acc[2],
                  s.gyr[0], s.gyr[1], s.gyr[2],
                  s.mag[0], s.mag[1], s.mag[2],
                  s.eul[0], s.eul[1], s.eul[2],
                  s.quat[0], s.quat[1], s.quat[2], s.quat[3]);
    f << buf;
    ++st.csv_count;
}

// ---------------------------------------------------------------------------
// 串口接收线程
// ---------------------------------------------------------------------------
static void serial_thread(std::string device, int baud) {
    SerialPort port;
    imu::FrameParser parser(append_ascii);
    std::vector<imu::ImuSample> samples;
    uint8_t buf[4096];

    {
        std::lock_guard<std::mutex> lk(g_shared.mu);
        g_shared.port_error.clear();
    }

    if (!port.open(device, baud)) {
        std::lock_guard<std::mutex> lk(g_shared.mu);
        g_shared.port_error = port.last_error();
        return;
    }

    double rate_window_start = now_s();
    uint64_t rate_window_frames = 0;
    auto update_rate = [&](double t) {
        if (t - rate_window_start >= 1.0) {
            g_shared.rate_hz = static_cast<double>(rate_window_frames) / (t - rate_window_start);
            rate_window_start = t;
            rate_window_frames = 0;
        }
    };

    while (g_running.load()) {
        const int n = port.read_bytes(buf, sizeof(buf));
        if (n < 0) {
            std::lock_guard<std::mutex> lk(g_shared.mu);
            g_shared.port_error = "串口读取错误";
            break;
        }
        std::unique_lock<std::mutex> lk(g_shared.mu);
        if (n > 0) {
            g_shared.bytes_rx += static_cast<uint64_t>(n);
            parser.feed(buf, static_cast<size_t>(n));
            g_shared.crc_errors = parser.crc_errors;
            // 一次 feed 可能包含多个完整帧，必须逐帧解码
            for (const auto& frame : parser.frames()) {
                samples.clear();
                imu::decode_payload(frame, samples);
                for (auto& smp : samples) {
                    smp.t = now_s();
                    push_sample(smp);
                    ++g_shared.frame_count;
                    ++rate_window_frames;
                    write_csv_line(smp);
                }
            }
            // 发送 UI 线程排队的指令（写操作放到锁外）
            std::deque<std::string> cmds;
            cmds.swap(g_shared.pending_cmds);
            lk.unlock();
            for (const auto& cmd : cmds) {
                const auto out = imu::make_ascii_command(cmd);
                port.write_bytes(reinterpret_cast<const uint8_t*>(out.data()), out.size());
            }
            lk.lock();
        }
        update_rate(now_s());
        if (n == 0) {
            lk.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    port.close();
}

// ---------------------------------------------------------------------------
// 模拟数据线程（无硬件时测试界面，100Hz）
// ---------------------------------------------------------------------------
static void sim_thread() {
    const double t0 = now_s();
    double next = t0;
    while (g_running.load()) {
        const double t = now_s();
        if (t < next) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        next += 0.01;
        imu::ImuSample s;
        s.t = next;
        s.tag = 0x91;
        const float a = static_cast<float>(next - t0);
        s.eul[0] = 10.f * std::sin(0.7f * a);
        s.eul[1] = 8.f  * std::sin(1.1f * a + 1.0f);
        s.eul[2] = 30.f * std::sin(0.3f * a);
        const float cr = std::cos(s.eul[0] * 0.5f), sr = std::sin(s.eul[0] * 0.5f);
        const float cp = std::cos(s.eul[1] * 0.5f), sp = std::sin(s.eul[1] * 0.5f);
        const float cy = std::cos(s.eul[2] * 0.5f), sy = std::sin(s.eul[2] * 0.5f);
        // 按手册附录 9.2 的东北天-312 旋转顺序合成四元数: q = qz(yaw,绕Z) ⊗ qx(pitch,绕X) ⊗ qy(roll,绕Y)
        // (模块约定: roll 绕 Y 轴, pitch 绕 X 轴, yaw 绕 Z 轴)
        auto qmul = [](const float a[4], const float b[4], float o[4]) {
            const float aw = a[0], ax = a[1], ay = a[2], az = a[3];
            const float bw = b[0], bx = b[1], by = b[2], bz = b[3];
            o[0] = aw * bw - ax * bx - ay * by - az * bz;
            o[1] = aw * bx + ax * bw + ay * bz - az * by;
            o[2] = aw * by - ax * bz + ay * bw + az * bx;
            o[3] = aw * bz + ax * by - ay * bx + az * bw;
        };
        const float qz[4] = {cy, 0.f, 0.f, sy};
        const float qx[4] = {cp, sp, 0.f, 0.f};
        const float qy[4] = {cr, 0.f, sr, 0.f};
        float qt[4];
        qmul(qx, qy, qt);
        qmul(qz, qt, s.quat);
        s.acc[0] = std::sin(2.0f * a) * 0.2f;
        s.acc[1] = std::sin(3.1f * a) * 0.2f;
        s.acc[2] = 1.0f + std::sin(1.4f * a) * 0.05f;
        s.gyr[0] = 3.f * std::sin(2.0f * a);
        s.gyr[1] = 3.f * std::sin(2.5f * a + 0.5f);
        s.gyr[2] = 3.f * std::sin(1.8f * a);
        s.mag[0] = 25.f + 5.f * std::sin(0.5f * a);
        s.mag[1] = 10.f + 5.f * std::cos(0.4f * a);
        s.mag[2] = -45.f;
        s.temp = 35.5f + std::sin(0.1f * a) * 0.5f;
        s.pressure = 101325.f;
        s.timestamp = static_cast<uint32_t>(a * 1000.0);

        std::lock_guard<std::mutex> lk(g_shared.mu);
        push_sample(s);
        ++g_shared.frame_count;
        write_csv_line(s);
        g_shared.rate_hz = 100.0;
    }
}

// ---------------------------------------------------------------------------
// 3D 姿态立方体（ImGui DrawList 软渲染，正交投影 + 画家算法）
// ---------------------------------------------------------------------------
static void draw_orientation_cube(const float quat[4], const ImVec2& pos, const ImVec2& size) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float cx = pos.x + size.x * 0.5f;
    const float cy = pos.y + size.y * 0.5f;
    const float scale = std::min(size.x, size.y) * 0.28f;

    float m[9];
    imu::quat_to_mat3(quat, m);

    // 固定等轴视角：方位角 -30°、仰角 20°，保证世界 Z 轴朝屏幕正上方
    // （与官方 CHCenter 的显示习惯一致：Z 竖直向上、X 指向右下方、Y 指向右上方）
    constexpr float kPi = 3.14159265f;
    const float az = -30.f * kPi / 180.f;   // 绕世界 Z 轴的方位角
    const float el =  20.f * kPi / 180.f;   // 相机仰角
    const float ca = std::cos(az), sa = std::sin(az);
    const float ce = std::cos(el), se = std::sin(el);
    const float u[3] = {-sa, ca, 0.f};                       // 屏幕右方向（世界系）
    const float f[3] = {-ce * ca, -ce * sa, -se};            // 视线方向（指向屏幕内）
    const float up[3] = {                                    // 屏幕上方向 = u × f
        u[1] * f[2] - u[2] * f[1],
        u[2] * f[0] - u[0] * f[2],
        u[0] * f[1] - u[1] * f[0],
    };
    const float v[9] = {
        u[0],  u[1],  u[2],
        up[0], up[1], up[2],
        f[0],  f[1],  f[2],
    };

    static const float verts[8][3] = {
        {-1,-1,-1},{ 1,-1,-1},{ 1, 1,-1},{-1, 1,-1},
        {-1,-1, 1},{ 1,-1, 1},{ 1, 1, 1},{-1, 1, 1},
    };
    float proj[8][2];
    float depth[8];
    for (int i = 0; i < 8; ++i) {
        float w[3];
        for (int r = 0; r < 3; ++r)
            w[r] = m[3*r+0]*verts[i][0] + m[3*r+1]*verts[i][1] + m[3*r+2]*verts[i][2];
        float e[3];
        for (int r = 0; r < 3; ++r)
            e[r] = v[3*r+0]*w[0] + v[3*r+1]*w[1] + v[3*r+2]*w[2];
        proj[i][0] = cx + e[0] * scale;
        proj[i][1] = cy - e[1] * scale;
        depth[i] = e[2];
    }

    static const int faces[6][4] = {
        {4,5,6,7},{1,0,3,2},{0,1,5,4},{2,3,7,6},{1,2,6,5},{0,4,7,3},
    };
    static const float normals[6][3] = {
        {0,0,1},{0,0,-1},{0,-1,0},{0,1,0},{1,0,0},{-1,0,0},
    };
    static const ImU32 face_cols[6] = {
        IM_COL32(70,130,220,150), IM_COL32(220,90,90,150), IM_COL32(90,190,110,150),
        IM_COL32(60,90,150,170),  IM_COL32(160,60,60,170), IM_COL32(60,140,80,170),
    };

    struct Face { int idx; float z; };
    Face order[6];
    for (int f = 0; f < 6; ++f) {
        float z = 0;
        for (int k = 0; k < 4; ++k) z += depth[faces[f][k]];
        z *= 0.25f;
        float nw[3];
        for (int r = 0; r < 3; ++r)
            nw[r] = m[3*r+0]*normals[f][0] + m[3*r+1]*normals[f][1] + m[3*r+2]*normals[f][2];
        const float nvz = v[6]*nw[0] + v[7]*nw[1] + v[8]*nw[2];
        order[f] = {f, z + (nvz > 0 ? 0.f : 10.f)}; // 背面优先绘制
    }
    std::sort(order, order + 6, [](const Face& a, const Face& b) { return a.z < b.z; });

    for (int k = 0; k < 6; ++k) {
        const int f = order[k].idx;
        dl->PathClear();
        for (int c = 0; c < 4; ++c)
            dl->PathLineTo(ImVec2(proj[faces[f][c]][0], proj[faces[f][c]][1]));
        dl->PathFillConvex(face_cols[f]);
        ImVec2 pts[4];
        for (int c = 0; c < 4; ++c) pts[c] = ImVec2(proj[faces[f][c]][0], proj[faces[f][c]][1]);
        dl->AddPolyline(pts, 4, IM_COL32(220, 220, 220, 200), ImDrawFlags_Closed, 1.2f);
    }

    // body 坐标系 X/Y/Z 轴指示
    static const float axes[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
    static const ImU32 axis_cols[3] = {
        IM_COL32(255,80,80,255), IM_COL32(80,220,100,255), IM_COL32(90,150,255,255)};
    for (int a = 0; a < 3; ++a) {
        float w[3], e[3];
        for (int r = 0; r < 3; ++r)
            w[r] = m[3*r+0]*axes[a][0] + m[3*r+1]*axes[a][1] + m[3*r+2]*axes[a][2];
        for (int r = 0; r < 3; ++r)
            e[r] = v[3*r+0]*w[0] + v[3*r+1]*w[1] + v[3*r+2]*w[2];
        const float len = scale * 1.5f;
        dl->AddLine(ImVec2(cx, cy), ImVec2(cx + e[0]*len, cy - e[1]*len), axis_cols[a], 2.5f);
        const char txt[2] = {"XYZ"[a], 0};
        dl->AddText(ImVec2(cx + e[0]*len*1.12f - 5, cy - e[1]*len*1.12f - 8), axis_cols[a], txt);
    }
}

// ---------------------------------------------------------------------------
// UI
// ---------------------------------------------------------------------------
static const int   kBaudList[] = {9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
static const char* kCmdButtons[] = {
    "UNLOGALL", "LOG HI91 ONTIME 0.01", "LOG HI92 ONTIME 0.01",
    "LOG HI91 ONTIME 0.005", "LOG VERSION", "LOG USRCONFIG",
    "SAVECONFIG", "REBOOT", "FRESET",
};

struct UiState {
    char  port_buf[128] = "/dev/ttyUSB0";
    int   baud_idx = 4; // 115200
    bool  connected = false;
    bool  sim_mode = false;
    bool  csv_enabled = false;
    char  csv_path[256] = "";
    char  cmd_buf[256] = "";
    std::thread worker;
};

static void send_command(UiState& ui, SerialPort& port, const std::string& cmd) {
    (void)port; // 串口实际由子线程持有，指令经队列转交 serial_thread 发送
    std::lock_guard<std::mutex> lk(g_shared.mu);
    if (ui.sim_mode) {
        g_shared.ascii_log += ">>> " + cmd + "\n";   // 模拟模式仅回显
    } else {
        g_shared.pending_cmds.push_back(cmd);
        g_shared.ascii_log += ">>> " + cmd + "\n";
    }
}

static void start_worker(UiState& ui) {
    if (ui.worker.joinable()) ui.worker.join();
    if (ui.sim_mode)
        ui.worker = std::thread(sim_thread);
    else
        ui.worker = std::thread(serial_thread, std::string(ui.port_buf), kBaudList[ui.baud_idx]);
}

static void stop_worker(UiState& ui) {
    if (ui.worker.joinable()) {
        g_running.store(false);
        ui.worker.join();
        g_running.store(true);
    }
}

static void reset_stats() {
    std::lock_guard<std::mutex> lk(g_shared.mu);
    g_shared.history.clear();
    g_shared.has_data = false;
    g_shared.frame_count = 0;
    g_shared.crc_errors = 0;
    g_shared.bytes_rx = 0;
    g_shared.rate_hz = 0;
    g_shared.ascii_log.clear();
    g_shared.port_error.clear();
    g_shared.pending_cmds.clear();
}

static void draw_toolbar(UiState& ui, SerialPort& port) {
    (void)port; // 串口由子线程持有，UI 只负责端口名/波特率选择
    if (ImGui::Button("选择端口")) ImGui::OpenPopup("port_list");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(220);
    ImGui::InputText("##port", ui.port_buf, sizeof(ui.port_buf));
    if (ImGui::BeginPopup("port_list")) {
        const auto ports = SerialPort::list_ports();
        if (ports.empty()) {
            ImGui::TextDisabled("未检测到已插入的串口设备，请检查 USB 线");
        } else {
            for (const auto& p : ports)
                if (ImGui::Selectable(p.c_str()))
                    std::snprintf(ui.port_buf, sizeof(ui.port_buf), "%s", p.c_str());
        }
        ImGui::EndPopup();
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(110);
    if (ImGui::BeginCombo("##baud", std::to_string(kBaudList[ui.baud_idx]).c_str())) {
        for (int i = 0; i < IM_ARRAYSIZE(kBaudList); ++i)
            if (ImGui::Selectable(std::to_string(kBaudList[i]).c_str(), i == ui.baud_idx))
                ui.baud_idx = i;
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    ImGui::Checkbox("模拟数据", &ui.sim_mode);
    ImGui::SameLine();

    if (!ui.connected) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.55f, 0.25f, 1.f));
        if (ImGui::Button("连接")) {
            stop_worker(ui);
            reset_stats();
            ui.connected = true;
            start_worker(ui);
        }
        ImGui::PopStyleColor();
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.65f, 0.25f, 0.2f, 1.f));
        if (ImGui::Button("断开")) {
            stop_worker(ui);
            ui.connected = false;
        }
        ImGui::PopStyleColor();
    }
    ImGui::SameLine();
    ImGui::Checkbox("记录CSV", &ui.csv_enabled);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(240);
    ImGui::InputText("##csvpath", ui.csv_path, sizeof(ui.csv_path));
    ImGui::SameLine();
    if (ImGui::Button("清空")) reset_stats();

    // CSV 文件管理（子线程 write_csv_line 也在访问 csv，必须持锁）
    {
        std::lock_guard<std::mutex> lk(g_shared.mu);
        if (ui.csv_enabled) {
            if (!g_shared.csv.is_open()) {
                std::string path = ui.csv_path;
                if (path.empty()) {
                    char ts[64];
                    const std::time_t tt = std::time(nullptr);
                    std::tm tmv{};
                    localtime_r(&tt, &tmv);
                    std::strftime(ts, sizeof(ts), "imu_log_%Y%m%d_%H%M%S.csv", &tmv);
                    path = ts;
                    std::snprintf(ui.csv_path, sizeof(ui.csv_path), "%s", path.c_str());
                }
                g_shared.csv.open(path, std::ios::out | std::ios::trunc);
                g_shared.csv_count = 0;
            }
        } else if (g_shared.csv.is_open()) {
            g_shared.csv.flush();
            g_shared.csv.close();
        }
    }
}

// ImPlot 数据获取器（函数指针形式）
struct HistCtx {
    const std::deque<imu::ImuSample>* h;
    const float* (*sel)(const imu::ImuSample&);
    int ch;
};

static ImPlotPoint hist_getter(int idx, void* user_data) {
    const HistCtx* c = static_cast<const HistCtx*>(user_data);
    const imu::ImuSample& s = (*c->h)[idx];
    return ImPlotPoint(s.t - c->h->front().t, c->sel(s)[c->ch]);
}

static const float* sel_acc(const imu::ImuSample& s) { return s.acc; }
static const float* sel_gyr(const imu::ImuSample& s) { return s.gyr; }
static const float* sel_mag(const imu::ImuSample& s) { return s.mag; }
static const float* sel_eul(const imu::ImuSample& s) { return s.eul; }

static void draw_plots() {
    std::lock_guard<std::mutex> lk(g_shared.mu);
    const auto& h = g_shared.history;
    if (h.empty()) {
        ImGui::TextDisabled("等待数据... 请连接设备或勾选\"模拟数据\"");
        return;
    }
    if (ImGui::BeginTabBar("plots_tab")) {
        auto group = [&](const char* tab, const char* title, const char* unit,
                         const float* (*sel)(const imu::ImuSample&)) {
            if (!ImGui::BeginTabItem(tab)) return;
            if (ImPlot::BeginPlot(title, ImVec2(-1, -1))) {
                ImPlot::SetupAxes("t (s)", unit, ImPlotFlags_None, ImPlotAxisFlags_AutoFit);
                static const char* names[3] = {"X", "Y", "Z"};
                static const ImVec4 cols[3] = {
                    ImVec4(0.95f, 0.35f, 0.35f, 1.f),
                    ImVec4(0.35f, 0.85f, 0.45f, 1.f),
                    ImVec4(0.40f, 0.55f, 0.95f, 1.f)};
                for (int c = 0; c < 3; ++c) {
                    ImPlot::SetNextLineStyle(cols[c], 1.3f);
                    HistCtx ctx{&h, sel, c};
                    ImPlot::PlotLineG(std::string(tab).append(names[c]).c_str(),
                                      hist_getter, &ctx, static_cast<int>(h.size()));
                }
                ImPlot::EndPlot();
            }
            ImGui::EndTabItem();
        };
        group("加速度", "加速度 (G / m/s^2)", nullptr, sel_acc);
        group("角速度", "角速度 (deg/s)", nullptr, sel_gyr);
        group("磁场", "磁场 (uT)", nullptr, sel_mag);
        group("姿态角", "姿态角 (deg)", nullptr, sel_eul);
        ImGui::EndTabBar();
    }
}

static void draw_left_panel() {
    std::lock_guard<std::mutex> lk(g_shared.mu);
    if (ImGui::BeginTable("data", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH |
                          ImGuiTableFlags_SizingStretchProp)) {
        const imu::ImuSample& s = g_shared.latest;
        auto row = [](const char* k, const char* fmt, auto... args) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(k);
            ImGui::TableNextColumn(); ImGui::Text(fmt, args...);
        };
        row("数据包", "0x%02X", s.tag);
        row("加速度", "%.4f %.4f %.4f", s.acc[0], s.acc[1], s.acc[2]);
        row("角速度(dps)", "%.3f %.3f %.3f", s.gyr[0], s.gyr[1], s.gyr[2]);
        row("磁场(uT)", "%.3f %.3f %.3f", s.mag[0], s.mag[1], s.mag[2]);
        row("横滚(deg)", "%.3f", s.eul[0]);
        row("俯仰(deg)", "%.3f", s.eul[1]);
        row("航向(deg)", "%.3f", s.eul[2]);
        row("四元数", "%.3f %.3f %.3f %.3f", s.quat[0], s.quat[1], s.quat[2], s.quat[3]);
        row("温度(C)", "%.1f", s.temp);
        row("气压(Pa)", "%.1f", s.pressure);
        row("时间戳(ms)", "%u", s.timestamp);
        row("PPS(ms)", "%u", s.pps_stamp);
        ImGui::EndTable();
    }
    if (!g_shared.has_data) ImGui::TextDisabled("(无数据)");
}

static void draw_bottom(UiState& ui, SerialPort& port) {
    ImGui::Text("指令控制台 (自动追加 \\r\\n)");
    ImGui::SetNextItemWidth(340);
    bool send_now = ImGui::InputText("##cmd", ui.cmd_buf, sizeof(ui.cmd_buf),
                                     ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();
    send_now |= ImGui::Button("发送");
    if (send_now && ui.cmd_buf[0]) {
        send_command(ui, port, ui.cmd_buf);
        ui.cmd_buf[0] = 0;
    }
    for (const char* c : kCmdButtons) {
        const float btn_w = ImGui::CalcTextSize(c).x + ImGui::GetStyle().FramePadding.x * 2.f;
        // 行内剩余空间足够才并排，否则自然换行
        if (ImGui::GetContentRegionAvail().x >= btn_w)
            ImGui::SameLine();
        if (ImGui::Button(c)) send_command(ui, port, c);
    }
    ImGui::Separator();
    ImGui::TextUnformatted("模块输出 / 指令回显");
    {
        std::lock_guard<std::mutex> lk(g_shared.mu);
        ImGui::BeginChild("asciilog", ImVec2(0, 0), ImGuiChildFlags_Border);
        ImGui::TextUnformatted(g_shared.ascii_log.c_str());
        if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4)
            ImGui::SetScrollHereY(1.0f);
        ImGui::EndChild();
    }
}

// ---------------------------------------------------------------------------
// 字体加载：ImGui 默认字体不含中文字形（会显示成 "?"），
// 这里优先加载系统 CJK 字体，并只为界面实际用到的汉字构建字形表（避免整表过大）
// ---------------------------------------------------------------------------
struct FontCandidate {
    const char* path;
    int         face_index; // .ttc 集合中的子字体序号（Noto Sans CJK: 0=JP 1=KR 2=SC 3=TC）
};

// 界面中出现过的全部中文，保证字形覆盖
static const char* kUiCjkText =
    "选择端口模拟数据连接断开记录清空错误帧数速率接收字节已"
    "数据包加速度角磁场横滚俯仰航向四元数温度气压时间戳无"
    "等待请设备或勾姿态指令控制台自动追加发送模块输出回显"
    "串口失败未打读取打开设置波特率刷新个关闭打开保存复位"
    "暂停继续导出图表量程原始报文十六进制视图共秒毫秒"
    "，。：；！？（）【】、…—－";

// ImGui 内置的 stb_truetype 不支持 CFF/OTF 轮廓，加载 CFF 字体时字体对象虽然创建成功，
// 但一个字形都没有（后续 BuildLookupTable 会断言）。这里先检查文件里是否有 TrueType 的 'glyf' 表。
static bool font_has_glyf_table(const char* path, int face_index) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;

    auto rd32 = [&](char* out) { return static_cast<bool>(f.read(out, 4)); };
    auto read_be32 = [&](uint32_t& v) {
        uint8_t b[4];
        if (!f.read(reinterpret_cast<char*>(b), 4)) return false;
        v = (uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | b[3];
        return true;
    };

    char tag[4] = {0};
    if (!rd32(tag)) return false;
    long sfnt_off = 0;
    if (std::memcmp(tag, "ttcf", 4) == 0) {          // TrueType/OpenType 集合
        uint32_t ver = 0, num_fonts = 0;
        if (!read_be32(ver) || !read_be32(num_fonts)) return false;
        if (face_index < 0 || static_cast<uint32_t>(face_index) >= num_fonts) face_index = 0;
        for (int i = 0; i <= face_index; ++i) {
            uint32_t off = 0;
            if (!read_be32(off)) return false;
            if (i == face_index) sfnt_off = static_cast<long>(off);
        }
    } else {
        sfnt_off = 0;                                 // 单字体文件
    }

    f.clear();
    f.seekg(sfnt_off);
    if (!rd32(tag)) return false;                     // sfnt version
    uint16_t num_tables = 0;
    {
        uint8_t b[2];
        if (!f.read(reinterpret_cast<char*>(b), 2)) return false;
        num_tables = static_cast<uint16_t>((b[0] << 8) | b[1]);
    }
    f.seekg(sfnt_off + 12);                           // 跳过头
    for (uint16_t i = 0; i < num_tables; ++i) {
        char rec[4] = {0};
        if (!f.read(rec, 4)) return false;
        if (std::memcmp(rec, "glyf", 4) == 0) return true;
        f.seekg(12, std::ios::cur);                   // checksum + offset + length
    }
    return false;
}

static bool load_ui_font(ImGuiIO& io, float size_px) {
    // CJK 候选（DroidSansFallback 等为纯 CJK 字体，不含拉丁字形，需要与拉丁字体合并）
    static const FontCandidate candidates[] = {
        {"/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf", 0},
        {"/usr/share/fonts/truetype/wqy/wqy-microhei.ttc", 0},
        {"/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc", 0},
        {"/usr/share/fonts/truetype/arphic/uming.ttc", 0},
        {"/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc", 2},
        {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 2}, // CFF 集合，通常不支持
        {"/System/Library/Fonts/PingFang.ttc", 0},
        {"C:/Windows/Fonts/simhei.ttf", 0},
        {"C:/Windows/Fonts/msyh.ttc", 0},              // CFF
    };
    // 拉丁基础字体（数字/字母/符号）
    static const char* kLatinFonts[] = {
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        "/usr/share/fonts/truetype/freefont/FreeSans.ttf",
        "/System/Library/Fonts/Helvetica.ttc",
        "C:/Windows/Fonts/segoeui.ttf",
    };

    // 1) 基础字体：拉丁字符
    bool base_ok = false;
    for (const char* p : kLatinFonts) {
        if (access(p, R_OK) != 0) continue;
        ImFontConfig cfg;
        cfg.OversampleH = 2;
        cfg.OversampleV = 1;
        cfg.PixelSnapH  = true;
        if (io.Fonts->AddFontFromFileTTF(p, size_px, &cfg, io.Fonts->GetGlyphRangesDefault())) {
            base_ok = true;
            break;
        }
    }
    if (!base_ok) io.Fonts->AddFontDefault();

    // 2) 合并中文字形（MergeMode 只补充基础字体没有的字形）
    ImFontGlyphRangesBuilder builder;
    builder.AddRanges(io.Fonts->GetGlyphRangesChineseSimplifiedCommon());
    builder.AddText(kUiCjkText);

    // 注意: ImFontConfig 只保存 GlyphRanges 指针，图集在首帧才真正构建，
    // 因此范围数据必须是静态存储期（否则指针悬空 -> 字体没有任何字形）
    static ImVector<ImWchar> s_ranges;
    s_ranges.clear();
    builder.BuildRanges(&s_ranges);
    const ImWchar* ranges = s_ranges.Data;

    for (const auto& c : candidates) {
        if (access(c.path, R_OK) != 0) continue;
        if (!font_has_glyf_table(c.path, c.face_index)) {
            std::fprintf(stderr, "[font] 跳过（非 TrueType 轮廓/无 glyf 表）: %s\n", c.path);
            continue;
        }
        ImFontConfig cfg;
        cfg.MergeMode     = true;
        cfg.FontNo        = c.face_index;
        cfg.OversampleH   = 2;
        cfg.OversampleV   = 1;
        cfg.PixelSnapH    = true;
        cfg.RasterizerMultiply = 1.05f;
        ImFont* font = io.Fonts->AddFontFromFileTTF(c.path, size_px, &cfg, ranges);
        if (font) {
            std::fprintf(stderr, "[font] 已加载中文字体: %s (index %d)\n", c.path, c.face_index);
            return true;
        }
    }
    std::fprintf(stderr, "[font] 未找到中文字体，界面中文将显示为 '?'\n"
                         "[font] 可安装: sudo apt install fonts-noto-cjk\n");
    return false;
}

int main(int argc, char** argv) {
    bool auto_sim = false;
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "--sim") == 0) auto_sim = true;

    if (!glfwInit()) return 1;
    // 板卡 GL 驱动可能仅支持 OpenGL 3.1（如 RK3588 Panfrost Mali-G610），
    // 不强制 Core Profile / Forward-Compat，优先 3.1，失败则不设版本要求重试
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    GLFWwindow* window = glfwCreateWindow(1440, 900, "IMU Test Tool (Hipnuc HI91/HI92)", nullptr, nullptr);
    if (!window) {
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        GLFWwindow* retry = glfwCreateWindow(1440, 900, "IMU Test Tool (Hipnuc HI91/HI92)", nullptr, nullptr);
        if (!retry) { glfwTerminate(); return 1; }
        window = retry;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    load_ui_font(io, 18.0f);
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 130");

    UiState ui;
    SerialPort port;
    if (auto_sim) {
        ui.sim_mode = true;
        ui.connected = true;
        start_worker(ui);
    }

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->Pos);
        ImGui::SetNextWindowSize(vp->Size);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.f);
        ImGui::Begin("##main", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
        ImGui::PopStyleVar();

        draw_toolbar(ui, port);

        {
            std::lock_guard<std::mutex> lk(g_shared.mu);
            if (!g_shared.port_error.empty())
                ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "错误: %s",
                                   g_shared.port_error.c_str());
            ImGui::Text("帧数: %llu   速率: %.1f Hz   接收字节: %llu   CRC错误: %llu   CSV已记录: %llu",
                        (unsigned long long)g_shared.frame_count, g_shared.rate_hz,
                        (unsigned long long)g_shared.bytes_rx,
                        (unsigned long long)g_shared.crc_errors,
                        (unsigned long long)g_shared.csv_count);
        }
        ImGui::Separator();

        const float bottom_h = 210.f;
        const float left_w = 330.f;
        const ImVec2 avail = ImGui::GetContentRegionAvail();

        // 左侧: 数据面板 + 3D 姿态
        // 先在锁内快照最新样本，避免渲染时子线程并发写入 latest
        imu::ImuSample latest_snap;
        {
            std::lock_guard<std::mutex> lk(g_shared.mu);
            latest_snap = g_shared.latest;
        }
        ImGui::BeginChild("left", ImVec2(left_w, avail.y - bottom_h));
        draw_left_panel();
        ImGui::Spacing();
        const ImVec2 cube_pos = ImGui::GetCursorScreenPos();
        ImVec2 cube_size = ImGui::GetContentRegionAvail();
        cube_size.y = std::max(cube_size.y, 150.f);
        draw_orientation_cube(latest_snap.quat, cube_pos, cube_size);
        ImGui::Dummy(cube_size);
        ImGui::EndChild();

        // 右侧: 实时曲线
        ImGui::SameLine();
        ImGui::BeginChild("right", ImVec2(0, avail.y - bottom_h));
        draw_plots();
        ImGui::EndChild();

        // 底部: 控制台
        ImGui::BeginChild("bottom", ImVec2(0, 0));
        draw_bottom(ui, port);
        ImGui::EndChild();

        ImGui::End();

        ImGui::Render();
        int w, h;
        glfwGetFramebufferSize(window, &w, &h);
        glViewport(0, 0, w, h);
        const ImVec4 bg = ImVec4(0.08f, 0.09f, 0.11f, 1.f);
        glClearColor(bg.x, bg.y, bg.z, bg.w);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    stop_worker(ui);
    if (g_shared.csv.is_open()) g_shared.csv.close();

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
