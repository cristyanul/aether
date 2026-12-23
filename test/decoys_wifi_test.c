// The Wi-Fi task's channels and transmissions, run on the host: this file stands in for the few driver and
// FreeRTOS calls it makes. run_host_tests.sh puts empty files where the ESP-IDF headers would be.
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define SOC_WIFI_SUPPORTED 1
#define ESP_LOGW(...) ((void)0)
#define pdMS_TO_TICKS(ms) (ms)
typedef int esp_err_t;
typedef enum { WIFI_MODE_STA, WIFI_MODE_APSTA } wifi_mode_t;
typedef enum { WIFI_SECOND_CHAN_NONE } wifi_second_chan_t;
typedef enum { WIFI_IF_STA } wifi_interface_t;
enum { ESP_OK = 0 };

static uint32_t now, end, rnd = 1;
static int channel, hops, sent, personas, heard_ms[15];
static wifi_mode_t mode;
static bool listening;
static jmp_buf done;

static uint32_t esp_log_timestamp(void) { return now; }
static uint32_t esp_random(void) { rnd ^= rnd << 13; rnd ^= rnd >> 17; rnd ^= rnd << 5; return rnd; }
static esp_err_t esp_wifi_get_mode(wifi_mode_t *m) { *m = mode; return ESP_OK; }
static esp_err_t esp_wifi_set_channel(uint8_t ch, wifi_second_chan_t s)
{
    (void)s;
    assert(ch >= 1 && ch <= 13);
    hops += ch != channel;
    channel = ch;
    return ESP_OK;
}
static esp_err_t esp_wifi_80211_tx(wifi_interface_t i, const void *f, int n, bool seq)
{
    (void)i; (void)f; (void)n; (void)seq;
    sent++;
    return ESP_OK;
}
static void vTaskDelay(uint32_t ms)
{
    heard_ms[channel] += (int)ms;
    now += ms;
    if (now >= end) longjmp(done, 1);
}
static void xTaskCreate(void (*f)(void *), const char *n, int stack, void *a, int prio, void *h)
{
    (void)f; (void)n; (void)stack; (void)a; (void)prio; (void)h;
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"   // ESP-IDF builds without this warning
#include "../main/decoys_wifi.c"
#pragma GCC diagnostic pop

static aether_cfg_t cfg;
aether_cfg_t *config_get(void) { return &cfg; }
bool remote_alert_listening(void) { return listening; }
static uint8_t wanted_channel;
uint8_t finder_channel(void) { return wanted_channel; }
bool jam_detect_alert(void) { return false; }
bool detector_alert(void) { return false; }
bool sentinel_lte_anomaly(void) { return false; }
bool world_sensor_drone_active(void) { return false; }
uint32_t profiles_scale_interval(uint32_t ms, uint32_t min_ms) { return ms > min_ms ? ms : min_ms; }
int swarm_node_count(void) { return 1; }
int swarm_my_slot(void) { return 0; }
void swarm_broadcast_persona(swarm_persona_t *p) { (void)p; personas++; }
bool swarm_receive_persona(swarm_persona_t *p) { (void)p; return false; }

static void run(uint32_t ms)
{
    channel = 1;
    hops = sent = personas = 0;
    memset(heard_ms, 0, sizeof(heard_ms));
    end = now + ms;
    if (!setjmp(done)) task_wifi(NULL);
}

int main(void)
{
    cfg.wifi_interval_ms = 100;
    cfg.awdl_enabled = true;

    // Decoys off: in every posture it hops as in Silent Sensor, and sends nothing.
    for (int posture = 0; posture <= POSTURE_FULL_CROWD; posture++) {
        for (int swarm = 0; swarm <= 1; swarm++) {
            cfg.posture = (uint8_t)posture;
            cfg.swarm_enabled = swarm;
            cfg.wifi_enabled = false;
            run(600000);
            assert(hops > 600 && !sent && s_rate == 0 && s_awdl_rate == 0);
            for (int ch = 1; ch <= 13; ch++) assert(heard_ms[ch] > 0);
            assert(heard_ms[1] > 60000 && heard_ms[6] > 60000 && heard_ms[11] > 60000);
            assert(!personas);
        }
    }

    // An alert waits for its network: every channel is heard within 20 s, a rare one too.
    cfg.swarm_enabled = false;
    listening = true;
    run(20000);
    for (int ch = 1; ch <= 13; ch++) assert(heard_ms[ch] > 0);
    listening = false;

    // A search stays with its device about half of the time, and every channel is still heard.
    wanted_channel = 9;
    run(600000);
    assert(heard_ms[9] > 270000 && heard_ms[9] < 330000);
    for (int ch = 1; ch <= 13; ch++) assert(heard_ms[ch] > 0);
    wanted_channel = 0;

    // The web page's access point stays on its channel, and a join under way is left alone.
    mode = WIFI_MODE_APSTA;
    run(60000);
    assert(!hops && !sent);
    mode = WIFI_MODE_STA;
    decoys_wifi_set_paused(true);
    run(60000);
    assert(!hops && !sent);
    decoys_wifi_set_paused(false);

    // Decoys on: they are sent, except in Silent Sensor.
    cfg.wifi_enabled = true;
    cfg.posture = POSTURE_SILENT_SENSOR;
    run(60000);
    assert(hops > 60 && !sent);
    cfg.posture = POSTURE_FULL_CROWD;
    run(60000);
    assert(hops > 60 && sent > 60);
    printf("OK\n");
    return 0;
}
