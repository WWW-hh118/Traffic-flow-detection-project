/*
 * 嵌入式智能交通灯自适应控制系统 —— 三段式车流量动态配时
 * 统计周期：25秒
 * 流量阈值：<20 低车流；20~35 标准；>35 高车流
 * 高车流(>35)：PA1绿灯+2，PA0红灯-2；PA8红灯+2，PB6绿灯-2
 * 低车流(<20)：PA1绿灯-2，PA0红灯+2；PA8红灯-2，PB6绿灯+2
 * 无黄灯、无全红过渡相位
 * 支持串口接收格式：
 * 1. Vehicles: 1
 * 2. CAR:1
 * 3. 检测到车辆数：1
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <finsh.h>
#include <board.h>
#include <string.h>
#include <stdlib.h>

// ==================== 引脚定义 ====================
#define LED_RED1_PIN        GET_PIN(A, 0)   // PA0 车行道红灯
#define LED_GREEN1_PIN      GET_PIN(A, 1)   // PA1 车行道绿灯
#define LED_RED2_PIN        GET_PIN(A, 8)   // PA8 人行道红灯
#define LED_GREEN2_PIN      GET_PIN(B, 6)   // PB6 人行道绿灯

// ==================== 配时参数（全新三段阈值配置） ====================
#define BASE_CAR_GREEN     30              // 车行基础绿灯时长
#define BASE_PED_GREEN     30              // 人行基础绿灯时长
#define TIME_OFFSET        2               // 流量高低时增减偏移秒数
#define LOW_THRESHOLD      20              // 低车流阈值
#define HIGH_THRESHOLD     35              // 高车流阈值
#define COUNT_WINDOW_SEC   25              // 统计窗口25秒
#define MIN_TIME_LIMIT     10              // 最小通行时长，防止负延时

// ==================== 串口参数 ====================
#define UART2_DEVICE_NAME   "uart2"
#define CMD_BUFFER_SIZE     64
static rt_device_t uart2_dev = RT_NULL;
static char cmd_buffer[CMD_BUFFER_SIZE];
static rt_uint8_t cmd_index = 0;
static struct rt_semaphore uart2_rx_sem;

// ==================== 车流量变量 ====================
static int g_car_count = 0;                 // 当前25秒窗口累计车辆
static int g_car_count_snapshot = 0;        // 上一25秒窗口结算快照
static struct rt_mutex car_count_mutex;

// ==================== 函数声明 ====================
static void all_leds_off(void);
static void control_led(const char *cmd);
static int parse_car_count(const char *str, int *value);
static void car_count_add(int n);
static int car_count_snapshot_and_clear(void);
static int car_count_get_snapshot(void);
static int car_count_get_live(void);
static void car_count_set_snapshot(int n);
// 新增：同时计算车行绿灯、人行绿灯两个动态时长
static void calc_traffic_time(int *car_green_out, int *ped_green_out);

// ==================================================
// LED 控制（无修改）
// ==================================================
static void all_leds_off(void)
{
    rt_pin_write(LED_RED1_PIN, PIN_LOW);
    rt_pin_write(LED_GREEN1_PIN, PIN_LOW);
    rt_pin_write(LED_RED2_PIN, PIN_LOW);
    rt_pin_write(LED_GREEN2_PIN, PIN_LOW);
}
static void control_led(const char *cmd)
{
    all_leds_off();
    if (strcmp(cmd, "led stop") == 0)
    {
        rt_pin_write(LED_RED1_PIN, PIN_HIGH);
        rt_pin_write(LED_RED2_PIN, PIN_HIGH);
        rt_kprintf("Manual: RED1 & RED2 ON (Stop)\n");
    }
    else if (strcmp(cmd, "led go") == 0)
    {
        rt_pin_write(LED_GREEN1_PIN, PIN_HIGH);
        rt_pin_write(LED_RED2_PIN, PIN_HIGH);
        rt_kprintf("Manual: GREEN1 & RED2 ON (Go)\n");
    }
    else if (strcmp(cmd, "led left") == 0)
    {
        rt_pin_write(LED_RED1_PIN, PIN_HIGH);
        rt_pin_write(LED_GREEN2_PIN, PIN_HIGH);
        rt_kprintf("Manual: RED1 & GREEN2 ON (Left)\n");
    }
    else
    {
        rt_kprintf("Unknown command: '%s'\n", cmd);
    }
}

// ==================================================
// 车流量线程安全操作（无修改）
// ==================================================
static void car_count_add(int n)
{
    rt_mutex_take(&car_count_mutex, RT_WAITING_FOREVER);
    g_car_count += n;
    rt_mutex_release(&car_count_mutex);
}
static int car_count_snapshot_and_clear(void)
{
    int snapshot;
    rt_mutex_take(&car_count_mutex, RT_WAITING_FOREVER);
    snapshot = g_car_count;
    g_car_count_snapshot = snapshot;
    g_car_count = 0;
    rt_mutex_release(&car_count_mutex);
    return snapshot;
}
static int car_count_get_snapshot(void)
{
    int snapshot;
    rt_mutex_take(&car_count_mutex, RT_WAITING_FOREVER);
    snapshot = g_car_count_snapshot;
    rt_mutex_release(&car_count_mutex);
    return snapshot;
}
static int car_count_get_live(void)
{
    int live;
    rt_mutex_take(&car_count_mutex, RT_WAITING_FOREVER);
    live = g_car_count;
    rt_mutex_release(&car_count_mutex);
    return live;
}
static void car_count_set_snapshot(int n)
{
    rt_mutex_take(&car_count_mutex, RT_WAITING_FOREVER);
    g_car_count_snapshot = n;
    rt_mutex_release(&car_count_mutex);
}

// ==================================================
// 串口数据解析（无修改）
// ==================================================
static int parse_car_count(const char *str, int *value)
{
    const char *pos = RT_NULL;
    if (str == RT_NULL || value == RT_NULL)
        return -1;
    pos = strstr(str, "Vehicles");
    if (pos == RT_NULL) pos = strstr(str, "vehicles");
    if (pos == RT_NULL) pos = strstr(str, "CAR");
    if (pos == RT_NULL) pos = strstr(str, "car");
    if (pos == RT_NULL) pos = strstr(str, "车辆数");
    if (pos == RT_NULL) return -1;
    while (*pos && (*pos < '0' || *pos > '9')) pos++;
    if (*pos == '\0') return -1;
    *value = atoi(pos);
    return 0;
}

// ==================================================
// UART2 接收中断回调 / 接收线程（无修改）
// ==================================================
static rt_err_t uart2_input(rt_device_t dev, rt_size_t size)
{
    rt_sem_release(&uart2_rx_sem);
    return RT_EOK;
}
static void uart2_recv_thread(void *parameter)
{
    char ch;
    while (1)
    {
        while (rt_device_read(uart2_dev, 0, &ch, 1) != 1)
            rt_sem_take(&uart2_rx_sem, RT_WAITING_FOREVER);
        if (ch == '\n' || ch == '\r')
        {
            if (cmd_index > 0)
            {
                int car_val = 0;
                cmd_buffer[cmd_index] = '\0';
                rt_kprintf("[UART2] %s\n", cmd_buffer);
                if (parse_car_count(cmd_buffer, &car_val) == 0)
                {
                    car_count_add(car_val);
                    rt_kprintf("[COUNT] +%d car(s), window total: %d\n",
                               car_val, car_count_get_live());
                }
                else if (strncmp(cmd_buffer, "led", 3) == 0)
                    control_led(cmd_buffer);
                else
                    rt_kprintf("[UART2] Unknown data: %s\n", cmd_buffer);
                cmd_index = 0;
            }
        }
        else
        {
            if (cmd_index < CMD_BUFFER_SIZE - 1)
                cmd_buffer[cmd_index++] = ch;
            else
            {
                rt_kprintf("[UART2] Buffer overflow, clear buffer!\n");
                cmd_index = 0;
            }
        }
    }
}

// ==================================================
// 25秒车流量统计线程（无逻辑改动）
// ==================================================
static void car_count_window_thread(void *parameter)
{
    while (1)
    {
        int snapshot;
        rt_thread_mdelay(COUNT_WINDOW_SEC * 1000);
        snapshot = car_count_snapshot_and_clear();
        rt_kprintf("[WINDOW] %ds car count: %d\n", COUNT_WINDOW_SEC, snapshot);
    }
}

// ==================================================
// 核心：三段流量动态配时计算函数
// ==================================================
static void calc_traffic_time(int *car_green_out, int *ped_green_out)
{
    int snapshot = car_count_get_snapshot();
    int car_t = BASE_CAR_GREEN;
    int ped_t = BASE_PED_GREEN;

    if (snapshot > HIGH_THRESHOLD)
    {
        // 高车流 >35：车行绿灯+2，人行绿灯-2
        car_t += TIME_OFFSET;
        ped_t -= TIME_OFFSET;
        rt_kprintf("[ADAPTIVE] HIGH TRAFFIC (%d > %d) | CAR_GREEN+%d, PED_GREEN-%d\n",
                   snapshot, HIGH_THRESHOLD, TIME_OFFSET, TIME_OFFSET);
    }
    else if (snapshot < LOW_THRESHOLD)
    {
        // 低车流 <20：车行绿灯-2，人行绿灯+2
        car_t -= TIME_OFFSET;
        ped_t += TIME_OFFSET;
        rt_kprintf("[ADAPTIVE] LOW TRAFFIC (%d < %d) | CAR_GREEN-%d, PED_GREEN+%d\n",
                   snapshot, LOW_THRESHOLD, TIME_OFFSET, TIME_OFFSET);
    }
    else
    {
        // 标准流量20~35：无偏移
        rt_kprintf("[ADAPTIVE] NORMAL TRAFFIC (%d ~ %d) | base time no change\n",
                   snapshot, LOW_THRESHOLD, HIGH_THRESHOLD);
    }

    // 下限保护，不低于最小时长
    if (car_t < MIN_TIME_LIMIT) car_t = MIN_TIME_LIMIT;
    if (ped_t < MIN_TIME_LIMIT) ped_t = MIN_TIME_LIMIT;

    *car_green_out = car_t;
    *ped_green_out = ped_t;
}

// ==================================================
// 交通灯自动线程：删除全部黄灯、全红过渡
// 相位1：车行通行 PA1绿灯 / PA8人行红灯 持续car_green_time
// 相位2：人行通行 PB6绿灯 / PA0车行红灯 持续ped_green_time
// 对应关系：
// PA0车行红灯时长 = ped_green_time
// PA8人行红灯时长 = car_green_time
// PB6人行绿灯时长 = ped_green_time
// PA1车行绿灯时长 = car_green_time
// ==================================================
static void traffic_auto_thread(void *parameter)
{
    rt_kprintf("[TRAFFIC] Three-stage adaptive traffic light started.\n");
    while (1)
    {
        int car_green_t, ped_green_t;
        calc_traffic_time(&car_green_t, &ped_green_t);

        // 相位1：车行绿灯 PA1 亮；人行道红灯 PA8 亮
        rt_kprintf("[PHASE 1] CAR PASS | PA1 GREEN:%ds, PA8 RED:%ds\n",
                   car_green_t, car_green_t);
        all_leds_off();
        rt_pin_write(LED_GREEN1_PIN, PIN_HIGH);
        rt_pin_write(LED_RED2_PIN, PIN_HIGH);
        rt_thread_mdelay(car_green_t * 1000);

        // 相位2：人行绿灯 PB6 亮；车行道红灯 PA0 亮
        rt_kprintf("[PHASE 2] PED PASS | PB6 GREEN:%ds, PA0 RED:%ds\n",
                   ped_green_t, ped_green_t);
        all_leds_off();
        rt_pin_write(LED_RED1_PIN, PIN_HIGH);
        rt_pin_write(LED_GREEN2_PIN, PIN_HIGH);
        rt_thread_mdelay(ped_green_t * 1000);

        rt_kprintf("[PHASE] Single cycle finished.\n\n");
    }
}

// ==================================================
// UART2 / LED 初始化（无修改）
// ==================================================
static void uart2_init(void)
{
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    uart2_dev = rt_device_find(UART2_DEVICE_NAME);
    if (uart2_dev == RT_NULL)
    {
        rt_kprintf("Error: UART2 device not found!\n");
        return;
    }
    config.baud_rate = BAUD_RATE_115200;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity = PARITY_NONE;
    config.bufsz = 128;
    if (rt_device_control(uart2_dev, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK)
    {
        rt_kprintf("UART2 config failed!\n");
        return;
    }
    if (rt_device_open(uart2_dev, RT_DEVICE_FLAG_INT_RX) != RT_EOK)
    {
        rt_kprintf("UART2 open failed!\n");
        return;
    }
    rt_device_set_rx_indicate(uart2_dev, uart2_input);
    rt_sem_init(&uart2_rx_sem, "uart2_rx", 0, RT_IPC_FLAG_PRIO);
    rt_kprintf("UART2 initialized, baud rate: 115200\n");
}
static void led_init(void)
{
    rt_pin_mode(LED_RED1_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(LED_GREEN1_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(LED_RED2_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(LED_GREEN2_PIN, PIN_MODE_OUTPUT);
    all_leds_off();
}

// ==================================================
// FinSH 命令：led / car 调试（无修改）
// ==================================================
static void led_cmd(int argc, char **argv)
{
    char full_cmd[32];
    if (argc < 2)
    {
        rt_kprintf("Usage: led <stop|go|left>\n");
        return;
    }
    rt_snprintf(full_cmd, sizeof(full_cmd), "led %s", argv[1]);
    control_led(full_cmd);
}
MSH_CMD_EXPORT_ALIAS(led_cmd, led, manual LED control);

static void car_cmd(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("Usage:\n");
        rt_kprintf("  car add       - add 1 car to current window\n");
        rt_kprintf("  car add 5     - add 5 cars to current window\n");
        rt_kprintf("  car set 10    - set last window snapshot to 10\n");
        rt_kprintf("  car live      - show current window count\n");
        return;
    }
    if (strcmp(argv[1], "add") == 0)
    {
        int n = 1;
        if (argc >= 3) n = atoi(argv[2]);
        car_count_add(n);
        rt_kprintf("Added %d car(s), current window total: %d\n",
                   n, car_count_get_live());
    }
    else if (strcmp(argv[1], "set") == 0)
    {
        int n;
        if (argc < 3)
        {
            rt_kprintf("Usage: car set <num>\n");
            return;
        }
        n = atoi(argv[2]);
        car_count_set_snapshot(n);
        rt_kprintf("Set last window snapshot to %d\n", n);
    }
    else if (strcmp(argv[1], "live") == 0)
    {
        rt_kprintf("Current window car count: %d\n", car_count_get_live());
    }
    else
    {
        rt_kprintf("Unknown car subcommand!\n");
    }
}
MSH_CMD_EXPORT_ALIAS(car_cmd, car, simulate car passing);

// ==================================================
// FinSH status 状态查询（适配三段配时，完整显示各灯时长）
// ==================================================
static void status_cmd(int argc, char **argv)
{
    int live = car_count_get_live();
    int snapshot = car_count_get_snapshot();
    int car_green, ped_green;
    calc_traffic_time(&car_green, &ped_green);

    rt_kprintf("\n====== Three-Stage Traffic System Status ======\n");
    rt_kprintf("Current window count      : %d\n", live);
    rt_kprintf("Last window snapshot      : %d\n", snapshot);
    rt_kprintf("Low threshold(<)          : %d cars\n", LOW_THRESHOLD);
    rt_kprintf("High threshold(>)         : %d cars\n", HIGH_THRESHOLD);
    rt_kprintf("Statistic window          : %ds\n", COUNT_WINDOW_SEC);
    rt_kprintf("Base car green(PA1)       : %ds\n", BASE_CAR_GREEN);
    rt_kprintf("Base ped green(PB6)       : %ds\n", BASE_PED_GREEN);
    rt_kprintf("Min allowed time          : %ds\n", MIN_TIME_LIMIT);
    rt_kprintf("Dynamic PA1 green time    : %ds\n", car_green);
    rt_kprintf("Dynamic PA0 red time      : %ds\n", ped_green);
    rt_kprintf("Dynamic PA8 red time      : %ds\n", car_green);
    rt_kprintf("Dynamic PB6 green time    : %ds\n", ped_green);
    rt_kprintf("==============================================\n\n");
}
MSH_CMD_EXPORT_ALIAS(status_cmd, status, show traffic full status);

// ==================================================
// 主函数，开机打印更新三段配时规则
// ==================================================
int main(void)
{
    rt_thread_t uart2_thread;
    rt_thread_t window_thread;
    rt_thread_t traffic_thread;
    led_init();
    rt_mutex_init(&car_count_mutex, "car_mtx", RT_IPC_FLAG_PRIO);
    uart2_init();

    uart2_thread = rt_thread_create("uart2_rx", uart2_recv_thread, RT_NULL, 1024, 25, 10);
    if (uart2_thread != RT_NULL) rt_thread_startup(uart2_thread);
    else rt_kprintf("Create uart2_rx thread failed!\n");

    window_thread = rt_thread_create("car_window", car_count_window_thread, RT_NULL, 1024, 15, 10);
    if (window_thread != RT_NULL) rt_thread_startup(window_thread);
    else rt_kprintf("Create car_window thread failed!\n");

    traffic_thread = rt_thread_create("traffic", traffic_auto_thread, RT_NULL, 2048, 20, 10);
    if (traffic_thread != RT_NULL) rt_thread_startup(traffic_thread);
    else rt_kprintf("Create traffic thread failed!\n");

    rt_kprintf("\n==== Three-Stage Adaptive Traffic Light ====\n");
    rt_kprintf("UART input support: Vehicles:X / CAR:X / 检测到车辆数：X\n");
    rt_kprintf("Statistic cycle: %ds, low:%d, high:%d, offset:%ds\n",
               COUNT_WINDOW_SEC, LOW_THRESHOLD, HIGH_THRESHOLD, TIME_OFFSET);
    rt_kprintf("Rule 1: car >%d → PA1+2 PA0-2 | PA8+2 PB6-2\n", HIGH_THRESHOLD);
    rt_kprintf("Rule 2: car <%d → PA1-2 PA0+2 | PA8-2 PB6+2\n", LOW_THRESHOLD);
    rt_kprintf("Rule 3: %d~%d → all base time, NO yellow/all red\n", LOW_THRESHOLD, HIGH_THRESHOLD);
    rt_kprintf("============================================\n\n");

    while (1)
        rt_thread_mdelay(1000);
    return 0;
}
