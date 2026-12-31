#pragma once

// 修改后重新编译上传。速度单位 ticks/s，时间单位 ms。
namespace CartConfig {

// 赛道与曲柄投放。距离按左右轮平均脉冲计，掉头按单轮行程计。
constexpr long alignTicks = 958;  // 探头到投放口，约 300 mm
constexpr long turnTicks = 1250;  // 原地掉头 180°
constexpr long boxTicks = 958;    // S0 到最终停车位置
constexpr int pushPWM = 200;      // 正负号控制投放电机方向
constexpr unsigned long pushMs = 475;  // 带载转一圈

// 循迹外环。左右目标速度 = 基速 × (1 ∓ trim / trimScale)。
constexpr unsigned long steerMs = 20;
constexpr float steerKp = 60.0f;
constexpr float steerKd = 0.12f;
constexpr float trimLimit = 140.0f;
constexpr float trimScale = 250.0f;
constexpr unsigned long lostLineMs = 350; // f and g: hold last steering correction

// 速度内环。PI 输入为目标减实测，单位 ticks/s。
constexpr unsigned long speedMs = 10;
constexpr float filterAlpha = 0.4f;  // 新测量值占比
// 带载开环标定。各列速度必须严格递增，90 档为附近读数的估计值。
struct WheelPoint { int pwm, left, right; };
constexpr WheelPoint wheelCurve[] = {
    // PWM, 左轮 ticks/s, 右轮 ticks/s
    { 80,  417,  395},
    { 85,  546,  516},
    { 90,  640,  600},
    {105,  802,  758},
    {110,  899,  809},
    {130, 1202, 1078},
    {150, 1467, 1290},
    {165, 1587, 1430},
    {180, 1693, 1584},
    {200, 1876, 1732},
    {220, 2129, 1790}
};
// 仅闭环起步时提供短暂的 PWM 下限，已产生有效位移时立即解除。
constexpr int startPWM = 130;
constexpr unsigned long startMs = 150;
// 第一轮试验值。限幅只作用于积分输入，保留比例项的阶跃响应。
constexpr float speedKp = 0.15f; // PWM / (ticks/s)
constexpr float speedKi = 0.12f; // PWM / tick
constexpr float integralErrorLimit = 160.0f; // ticks/s
constexpr float targetStepThreshold = 300.0f; // ticks/s
constexpr float stepIntegralKeep = 0.25f; // 大阶跃时保留的积分比例

// 仅 s 直行测试。每领先 1 tick，领先轮减速、落后轮加速各 1 tick/s。
constexpr bool enablePositionSync = true;
constexpr float syncKp = 1.0f;
constexpr float syncLimit = 0.20f;  // 单轮最大修正量占基速的比例
static_assert(syncKp >= 0 && syncLimit >= 0 && syncLimit < 1, "Invalid sync settings");
static_assert(speedKp >= 0 && speedKi >= 0 && integralErrorLimit > 0, "Invalid PI settings");
static_assert(targetStepThreshold > 0 && stepIntegralKeep >= 0 && stepIntegralKeep <= 1, "Invalid step settings");
constexpr float integralLimit = 80.0f;
constexpr int minPWM = -100;  // 负值允许反向制动，设为 0 禁用
constexpr int maxPWM = 220;
constexpr unsigned long stallMs = 350;
static_assert(startMs < stallMs && startPWM >= 0 && startPWM <= maxPWM, "Invalid start boost");
constexpr long progressTicks = 3;  // 超时前所需净前进脉冲数

// 独立测试。闭环基速仍由串口输入。
constexpr int measurePWM = 150;
constexpr unsigned long measureMs = 2000;  // m
constexpr unsigned long calibrationMs = 3000;  // c70 ... c220
constexpr unsigned long windowMs = 500; // compare last two windows
constexpr int minCalibrationPWM = 70;
static_assert(calibrationMs > 2 * windowMs && windowMs > 100, "Invalid windows");
static_assert(minCalibrationPWM > 0 && minCalibrationPWM <= maxPWM, "Invalid calibration PWM");
constexpr unsigned long testMs = 5000;     // s、f、t 的最长时间

// r 同速阶跃，d 差速阶跃。各行是阶段结束时间和两轮目标速度。
struct StepPoint { unsigned int untilMs, left, right; };
constexpr StepPoint straightSteps[] = {
    {2000,800,800}, {3000,350,350}, {4000,1100,1100}, {5000,500,500}
};
constexpr StepPoint differentialSteps[] = {
    {2000,800,800}, {2500,352,1248}, {3500,800,800},
    {4000,1248,352}, {5000,800,800}
};
constexpr unsigned long stepReportMs = 20;
constexpr unsigned long brakeObserveMs = 500;

static_assert(trimLimit >= 0 && trimLimit < trimScale, "Invalid steering range");
static_assert(minPWM >= -255 && minPWM <= 0 && maxPWM > 0 && maxPWM <= 255, "Invalid PWM limits");
static_assert(filterAlpha > 0 && filterAlpha <= 1, "Invalid filter weight");
static_assert(steerMs > 0 && speedMs > 0 && speedMs <= 100, "Invalid control period");
} // namespace CartConfig
