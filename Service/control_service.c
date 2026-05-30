#include "control_service.h"
#include "drv_actuator.h"
#include "log_service.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

/*
 * control_service.c
 *
 * 控制服务只处理“离散控制事件”：
 * - MODE 短按切换系统模式
 * - SPEED 短按切换手动档位
 * - LIGHT 短按切换照明灯
 * - UPGRADE 长按进入升级等待状态
 *
 * 自动调速、防回流、电机 PWM 不放在这里，分别由 auto_control_service、
 * anti_backflow_service、motor_control_service 周期处理。
 */

#define CONTROL_KEY_BEEP_MS       60
#define CONTROL_ALARM_BLINK_MS    500
#define CONTROL_ERROR_BLINK_MS    150
#define CONTROL_ALARM_BEEP_ON_MS  150
#define CONTROL_ALARM_BEEP_OFF_MS 350

static RGBColor_t s_rgb_last_color = RGB_COLOR_OFF;
static uint8_t s_rgb_last_valid = 0;
static uint8_t s_buzzer_last_on = 0;
static uint8_t s_buzzer_last_valid = 0;

static void Control_Service_LockState(void)
{
    if (sys_data_mutex != 0)
    {
        (void)xSemaphoreTake(sys_data_mutex, portMAX_DELAY);
    }
}

static void Control_Service_UnlockState(void)
{
    if (sys_data_mutex != 0)
    {
        xSemaphoreGive(sys_data_mutex);
    }
}

static RGBColor_t Control_Service_ModeToRgb(SystemMode_t mode)
{
    /*
     * RGB 状态灯约定：
     * OFF    -> 白色
     * MANUAL -> 蓝色
     * AUTO   -> 绿色
     * ALARM  -> 红色闪烁
     * UPDATE -> 紫色
     * ERROR  -> 红色快闪
     */
    switch (mode)
    {
    case SYS_MODE_MANUAL:
        return RGB_COLOR_BLUE;

    case SYS_MODE_AUTO:
        return RGB_COLOR_GREEN;

    case SYS_MODE_ALARM:
        return RGB_COLOR_RED;

    case SYS_MODE_UPDATE:
        return RGB_COLOR_PURPLE;

    case SYS_MODE_ERROR:
        return RGB_COLOR_RED;

    case SYS_MODE_OFF:
        return RGB_COLOR_WHITE;

    default:
        return RGB_COLOR_RED;
    }
}

static const char *Control_Service_ModeText(SystemMode_t mode)
{
    switch (mode)
    {
    case SYS_MODE_OFF:
        return "OFF";
    case SYS_MODE_MANUAL:
        return "MANUAL";
    case SYS_MODE_AUTO:
        return "AUTO";
    case SYS_MODE_ALARM:
        return "ALARM";
    case SYS_MODE_UPDATE:
        return "UPDATE";
    case SYS_MODE_ERROR:
        return "ERROR";
    default:
        return "OTHER";
    }
}

static uint8_t Control_Service_ModeIsBlink(SystemMode_t mode)
{
    return (mode == SYS_MODE_ALARM || mode == SYS_MODE_ERROR) ? 1u : 0u;
}

static uint8_t Control_Service_BlinkIsOn(SystemMode_t mode)
{
    TickType_t now;
    TickType_t blink_ticks;

    now = xTaskGetTickCount();
    blink_ticks = pdMS_TO_TICKS((mode == SYS_MODE_ERROR) ?
                                CONTROL_ERROR_BLINK_MS :
                                CONTROL_ALARM_BLINK_MS);

    if (blink_ticks == 0)
    {
        blink_ticks = 1;
    }

    return (((now / blink_ticks) & 0x01u) == 0u) ? 1u : 0u;
}

static SystemMode_t Control_Service_ReadMode(void)
{
    SystemMode_t mode;

    Control_Service_LockState();
    mode = g_system_state.mode;
    Control_Service_UnlockState();

    return mode;
}

static void Control_Service_ApplyRgb(RGBColor_t color)
{
    if (!s_rgb_last_valid || s_rgb_last_color != color)
    {
        (void)RGB_Led_SetColor(color);
        s_rgb_last_color = color;
        s_rgb_last_valid = 1;
    }
}

static void Control_Service_SetBuzzer(uint8_t on)
{
    ActuatorValue_t value;

    if (!s_buzzer_last_valid || s_buzzer_last_on != on)
    {
        value.on = on ? 1u : 0u;
        value.rgb_color = RGB_COLOR_OFF;
        (void)Actuator_Set(&g_beep_actuator, &value);

        Control_Service_LockState();
        g_system_state.output.buzzer_on = on ? 1u : 0u;
        Control_Service_UnlockState();

        s_buzzer_last_on = on ? 1u : 0u;
        s_buzzer_last_valid = 1;
    }
}

static void Control_Service_UpdateBuzzerByMode(SystemMode_t mode)
{
    TickType_t now;
    TickType_t cycle_ticks;
    TickType_t on_ticks;
    TickType_t phase;

    if (mode != SYS_MODE_ALARM)
    {
        Control_Service_SetBuzzer(0);
        return;
    }

    now = xTaskGetTickCount();
    on_ticks = pdMS_TO_TICKS(CONTROL_ALARM_BEEP_ON_MS);
    cycle_ticks = pdMS_TO_TICKS(CONTROL_ALARM_BEEP_ON_MS +
                                CONTROL_ALARM_BEEP_OFF_MS);

    if (on_ticks == 0)
    {
        on_ticks = 1;
    }

    if (cycle_ticks <= on_ticks)
    {
        cycle_ticks = on_ticks + 1;
    }

    phase = now % cycle_ticks;
    Control_Service_SetBuzzer((phase < on_ticks) ? 1u : 0u);
}

static void Control_Service_UpdateRgbByMode(SystemMode_t mode)
{
    RGBColor_t color;

    color = Control_Service_ModeToRgb(mode);
    if (Control_Service_ModeIsBlink(mode) && !Control_Service_BlinkIsOn(mode))
    {
        color = RGB_COLOR_OFF;
    }

    Control_Service_LockState();
    g_system_state.output.rgb_state = (uint8_t)color;
    Control_Service_UnlockState();

    Control_Service_ApplyRgb(color);
}

static const char *Control_Service_FanText(FanLevel_t level)
{
    switch (level)
    {
    case FAN_LEVEL_STOP:
        return "STOP";
    case FAN_LEVEL_LOW:
        return "LOW";
    case FAN_LEVEL_MID:
        return "MID";
    case FAN_LEVEL_HIGH:
        return "HIGH";
    default:
        return "UNKNOWN";
    }
}

static void Control_Service_SetLight(uint8_t on)
{
    ActuatorValue_t value;

    value.on = on ? 1 : 0;
    value.rgb_color = RGB_COLOR_OFF;
    (void)Actuator_Set(&g_led_light_actuator, &value);
}

static void Control_Service_BeepOnce(void)
{
    ActuatorValue_t value;

    /*
     * 按键提示音属于人机交互反馈。
     * 蜂鸣时间很短，直接在 control_task 中延时关闭即可，
     * 不额外创建蜂鸣器任务，避免小系统任务数量继续膨胀。
     */
    value.rgb_color = RGB_COLOR_OFF;

    value.on = 1;
    (void)Actuator_Set(&g_beep_actuator, &value);

    vTaskDelay(pdMS_TO_TICKS(CONTROL_KEY_BEEP_MS));

    value.on = 0;
    (void)Actuator_Set(&g_beep_actuator, &value);
}

static void Control_Service_HandleModeShort(void)
{
    SystemMode_t next_mode;

    Control_Service_LockState();

    switch (g_system_state.mode)
    {
    case SYS_MODE_OFF:
        next_mode = SYS_MODE_MANUAL;
        break;

    case SYS_MODE_MANUAL:
        next_mode = SYS_MODE_AUTO;
        break;

    case SYS_MODE_AUTO:
    default:
        next_mode = SYS_MODE_OFF;
        break;
    }

    g_system_state.mode = next_mode;
    if (next_mode == SYS_MODE_OFF)
    {
        /*
         * OFF 模式必须清空手动档位。
         * motor_control_service 下一周期会看到 target=0 并停止电机。
         */
        g_system_state.fan_level = FAN_LEVEL_STOP;
    }

    Control_Service_UnlockState();

    Control_Service_UpdateRgbByMode(next_mode);
    LOG_INFO("KEY MODE -> %s", Control_Service_ModeText(next_mode));
}

static void Control_Service_HandleSpeedShort(void)
{
    FanLevel_t next_level;
    SystemMode_t mode;

    Control_Service_LockState();

    mode = g_system_state.mode;
    if (mode != SYS_MODE_MANUAL)
    {
        Control_Service_UnlockState();
        LOG_WARN("KEY SPEED ignored in %s mode", Control_Service_ModeText(mode));
        return;
    }

    switch (g_system_state.fan_level)
    {
    case FAN_LEVEL_STOP:
        next_level = FAN_LEVEL_LOW;
        break;

    case FAN_LEVEL_LOW:
        next_level = FAN_LEVEL_MID;
        break;

    case FAN_LEVEL_MID:
        next_level = FAN_LEVEL_HIGH;
        break;

    case FAN_LEVEL_HIGH:
    default:
        next_level = FAN_LEVEL_STOP;
        break;
    }

    g_system_state.fan_level = next_level;

    Control_Service_UnlockState();

    LOG_INFO("KEY SPEED -> %s", Control_Service_FanText(next_level));
}

static void Control_Service_HandleLightShort(void)
{
    uint8_t next_light;

    Control_Service_LockState();

    next_light = g_system_state.output.light_on ? 0 : 1;
    g_system_state.output.light_on = next_light;

    Control_Service_UnlockState();

    Control_Service_SetLight(next_light);
    LOG_INFO("KEY LIGHT -> %s", next_light ? "ON" : "OFF");
}

static void Control_Service_HandleUpgradeLong(void)
{
    Control_Service_LockState();

    g_system_state.mode = SYS_MODE_UPDATE;
    Control_Service_UnlockState();

    Control_Service_UpdateRgbByMode(SYS_MODE_UPDATE);
    LOG_INFO("KEY UPGRADE long press -> wait bootloader");
}

void Control_Service_Init(void)
{
    ActuatorValue_t light_value;

    /*
     * 输出执行器统一在控制服务初始化：
     * RGB 状态灯、照明灯、蜂鸣器都先进入明确的关闭状态，
     * 再根据 g_system_state 刷新当前显示。
     */
    (void)Actuator_Init(&g_rgb_led_actuator);
    (void)Actuator_Init(&g_led_light_actuator);
    (void)Actuator_Init(&g_beep_actuator);
    s_buzzer_last_valid = 0;
    Control_Service_SetBuzzer(0);

    light_value.on = g_system_state.output.light_on ? 1 : 0;
    light_value.rgb_color = RGB_COLOR_OFF;
    (void)Actuator_Set(&g_led_light_actuator, &light_value);

    s_rgb_last_valid = 0;
    Control_Service_UpdateRgbByMode(g_system_state.mode);
}

void Control_Service_ProcessEvent(const SystemEvent_t *event)
{
    if (event == 0)
    {
        return;
    }

    switch (event->event_type)
    {
    case SYS_EVT_KEY_MODE_SHORT:
        Control_Service_BeepOnce();
        Control_Service_HandleModeShort();
        break;

    case SYS_EVT_KEY_SPEED_SHORT:
        Control_Service_BeepOnce();
        Control_Service_HandleSpeedShort();
        break;

    case SYS_EVT_KEY_LIGHT_SHORT:
        Control_Service_BeepOnce();
        Control_Service_HandleLightShort();
        break;

    case SYS_EVT_KEY_UPDATE_LONG:
        Control_Service_HandleUpgradeLong();
        break;

    default:
        break;
    }
}

void Control_Service_ProcessPeriodic(void)
{
    SystemMode_t mode;

    mode = Control_Service_ReadMode();
    Control_Service_UpdateRgbByMode(mode);
    Control_Service_UpdateBuzzerByMode(mode);
}
