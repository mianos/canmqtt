#include "BleBike.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

namespace blebike {
namespace {

constexpr char TAG[] = "ble";

// 16-bit UUIDs on the Bluetooth base. The app filters on the service UUID, so
// these are part of the contract.
constexpr uint16_t kSvcUuid  = 0xB1C0;
constexpr uint16_t kSnapUuid = 0xB1C1;
constexpr uint16_t kCmdUuid  = 0xB1C2;
constexpr uint16_t kRspUuid  = 0xB1C3;

constexpr int kSnapMs = 200;  // 5 Hz

SemaphoreHandle_t s_lock;
struct State {
    double speed = 0, rpm = 0, engineC = 0, ambientC = 0, fuel = 0;
    double frontBar = 0, rearBar = 0, odo = 0, grips = 0;
    double throttle = 0, throttleValve = 0, rearKmh = 0, frontM = 0, rearM = 0;
    // 16 bytes: the longest enum text is "soft_smooth" at 11 characters, and
    // "not_fitted" at 10 - an 8 byte buffer truncated them mid-word.
    char gear[16] = "?";
    char ignition[16] = "?";
    char engine[16] = "?";
    char stand[16] = "?";
    char turn[16] = "?";
    char high[16] = "?";
    char esa[16] = "?";
    char esaPre[16] = "?";
    char absState[16] = "?";
    char brake[16] = "?";
    char lamp[16] = "?";
    char oil[16] = "?";
    char clutch[16] = "?";
    bool out[2] = {false, false};
} s_state;

CommandFn s_onCommand;
bool s_connected = false;
bool s_subscribed = false;
uint16_t s_conn = 0;
uint16_t s_snapHandle = 0;
uint16_t s_rspHandle = 0;
uint8_t s_addrType = 0;
uint16_t s_mtu = 23;
uint32_t s_seq = 0;

char s_cmd[1024];
size_t s_cmdLen = 0;

ble_uuid16_t s_svcUuid  = {{BLE_UUID_TYPE_16}, kSvcUuid};
ble_uuid16_t s_snapUuid = {{BLE_UUID_TYPE_16}, kSnapUuid};
ble_uuid16_t s_cmdUuid  = {{BLE_UUID_TYPE_16}, kCmdUuid};
ble_uuid16_t s_rspUuid  = {{BLE_UUID_TYPE_16}, kRspUuid};

int access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt* ctxt, void* arg);

// Filled in at init rather than with designated initialisers: the structs have
// more members than are worth spelling out, and -Werror counts the omissions.
struct ble_gatt_chr_def s_chrs[4];
struct ble_gatt_svc_def s_svcs[2];

void buildGatt() {
    memset(s_chrs, 0, sizeof s_chrs);
    memset(s_svcs, 0, sizeof s_svcs);

    s_chrs[0].uuid = &s_snapUuid.u;
    s_chrs[0].access_cb = access;
    s_chrs[0].flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY;
    s_chrs[0].val_handle = &s_snapHandle;

    s_chrs[1].uuid = &s_cmdUuid.u;
    s_chrs[1].access_cb = access;
    s_chrs[1].flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP;

    s_chrs[2].uuid = &s_rspUuid.u;
    s_chrs[2].access_cb = access;
    s_chrs[2].flags = BLE_GATT_CHR_F_NOTIFY;
    s_chrs[2].val_handle = &s_rspHandle;

    s_svcs[0].type = BLE_GATT_SVC_TYPE_PRIMARY;
    s_svcs[0].uuid = &s_svcUuid.u;
    s_svcs[0].characteristics = s_chrs;
}

void copyText(char* dst, size_t size, const std::string& src) {
    if (size == 0) return;
    const size_t n = std::min(size - 1, src.size());
    memcpy(dst, src.data(), n);
    dst[n] = '\0';
}

void notify(uint16_t handle, const char* data, size_t len) {
    if (!s_connected || handle == 0) return;
    const size_t chunk = s_mtu > 23 ? s_mtu - 3 : 20;
    for (size_t off = 0; off < len; off += chunk) {
        struct os_mbuf* om = ble_hs_mbuf_from_flat(data + off, std::min(chunk, len - off));
        if (om == nullptr) return;
        if (ble_gatts_notify_custom(s_conn, handle, om) != 0) return;
    }
}

// Built under the lock so a value cannot change between fields.
size_t buildSnapshot(char* buf, size_t size) {
    State st;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    st = s_state;
    const uint32_t seq = ++s_seq;
    xSemaphoreGive(s_lock);

    const int n = snprintf(
        buf, size,
        "{\"v\":1,\"seq\":%u,\"spd\":%.0f,\"rpm\":%.0f,\"gear\":\"%s\","
        "\"eng\":%.1f,\"amb\":%.1f,\"fuel_pct\":%.1f,\"tyre_f\":%.2f,\"tyre_r\":%.2f,"
        "\"odo\":%.0f,\"grips\":%.0f,\"ign\":\"%s\",\"run\":\"%s\","
        "\"stand\":\"%s\",\"high\":\"%s\",\"turn\":\"%s\","
        "\"esa\":\"%s\",\"esa_pre\":\"%s\",\"thr\":%.0f,\"thrv\":%.0f,\"vr\":%.0f,\"abs\":\"%s\",\"brake\":\"%s\",\"lamp\":\"%s\",\"oil\":\"%s\",\"clutch\":\"%s\",\"out\":[%d,%d]}\n",
        static_cast<unsigned>(seq), st.speed, st.rpm, st.gear, st.engineC, st.ambientC,
        st.fuel, st.frontBar, st.rearBar, st.odo, st.grips, st.ignition, st.engine,
        st.stand, st.high, st.turn, st.esa, st.esaPre, st.throttle,
        st.throttleValve, st.rearKmh, st.absState, st.brake, st.lamp, st.oil, st.clutch,
        st.out[0] ? 1 : 0, st.out[1] ? 1 : 0);
    if (n < 0) return 0;
    return std::min(static_cast<size_t>(n), size - 1);
}

int access(uint16_t, uint16_t, struct ble_gatt_access_ctxt* ctxt, void*) {
    const ble_uuid_t* uuid = ctxt->chr->uuid;

    if (ble_uuid_cmp(uuid, &s_snapUuid.u) == 0) {
        if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_UNLIKELY;
        char buf[768];
        const size_t len = buildSnapshot(buf, sizeof buf);
        return os_mbuf_append(ctxt->om, buf, len) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    if (ble_uuid_cmp(uuid, &s_cmdUuid.u) == 0) {
        if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_UNLIKELY;
        // Chunked by the client: accumulate until a newline ends the command.
        const uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len >= sizeof s_cmd) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        if (s_cmdLen + len >= sizeof s_cmd) s_cmdLen = 0;
        if (os_mbuf_copydata(ctxt->om, 0, len, s_cmd + s_cmdLen) != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        s_cmdLen += len;
        char* nl = static_cast<char*>(memchr(s_cmd, '\n', s_cmdLen));
        if (nl != nullptr) {
            *nl = '\0';
            std::string reply;
            if (s_onCommand) reply = s_onCommand(std::string(s_cmd));
            s_cmdLen = 0;
            if (!reply.empty()) {
                reply += "\n";
                notify(s_rspHandle, reply.data(), reply.size());
            }
        }
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

void advertise();

int gapEvent(struct ble_gap_event* ev, void*) {
    switch (ev->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (ev->connect.status == 0) {
                s_conn = ev->connect.conn_handle;
                s_connected = true;
                s_mtu = ble_att_mtu(s_conn);
                ESP_LOGI(TAG, "phone connected, mtu %u", static_cast<unsigned>(s_mtu));
            } else {
                advertise();
            }
            return 0;
        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "phone disconnected");
            s_connected = false;
            s_subscribed = false;
            s_conn = 0;
            s_cmdLen = 0;
            advertise();
            return 0;
        case BLE_GAP_EVENT_ADV_COMPLETE:
            advertise();
            return 0;
        case BLE_GAP_EVENT_SUBSCRIBE:
            s_subscribed = ev->subscribe.cur_notify != 0;
            return 0;
        case BLE_GAP_EVENT_MTU:
            s_mtu = ev->mtu.value;
            return 0;
        default:
            return 0;
    }
}

void advertise() {
    struct ble_hs_adv_fields fields = {};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids16 = &s_svcUuid;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    fields.name = reinterpret_cast<const uint8_t*>("mqttcan");
    fields.name_len = 7;
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) ESP_LOGW(TAG, "adv fields: %d", rc);

    struct ble_gap_adv_params params = {};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_addrType, nullptr, BLE_HS_FOREVER, &params, gapEvent, nullptr);
    if (rc != 0) ESP_LOGW(TAG, "adv start: %d", rc);
}

void onSync() {
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_addrType);
    if (ble_svc_gap_device_name_set("mqttcan") != 0) ESP_LOGW(TAG, "device name");
    advertise();
    ESP_LOGI(TAG, "advertising as mqttcan, service 0x%04X", kSvcUuid);
}

void hostTask(void*) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void snapTask(void*) {
    static char buf[768];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(kSnapMs));
        if (!s_connected || !s_subscribed) continue;
        const size_t len = buildSnapshot(buf, sizeof buf);
        if (len > 0) notify(s_snapHandle, buf, len);
    }
}

}  // namespace

void init(CommandFn onCommand) {
    s_onCommand = std::move(onCommand);
    s_lock = xSemaphoreCreateMutex();
    buildGatt();
    nimble_port_init();

    // Before the host task: from the sync callback the table is already published.
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_gatts_count_cfg(s_svcs);
    ble_gatts_add_svcs(s_svcs);
    ble_hs_cfg.sync_cb = onSync;
    nimble_port_freertos_init(hostTask);
}

void start() { xTaskCreate(snapTask, "ble_snap", 4096, nullptr, 3, nullptr); }

void noteSignal(const std::string& name, const std::string& text, double value,
                bool isEnum) {
    if (s_lock == nullptr) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (name == "front_wheel_speed_kmh") s_state.speed = value;
    else if (name == "rpm") s_state.rpm = value;
    else if (name == "engine_temp_c") s_state.engineC = value;
    else if (name == "ambient_air_temp_c" || name == "air_temp_c") s_state.ambientC = value;
    else if (name == "fuel_to_reserve_pct") s_state.fuel = value;
    else if (name == "rdc_front_bar") s_state.frontBar = value;
    else if (name == "rdc_rear_bar") s_state.rearBar = value;
    else if (name == "odometer_km") s_state.odo = value;
    else if (name == "heated_grips") s_state.grips = value;
    else if (name == "throttle_pct") s_state.throttle = value;
    else if (name == "throttle_valve_pct") s_state.throttleValve = value;
    else if (name == "rear_wheel_speed_kmh") s_state.rearKmh = value;
    else if (name == "front_distance_m") s_state.frontM = value;
    else if (name == "rear_distance_m") s_state.rearM = value;
    else if (isEnum) {
        if (name == "gear") copyText(s_state.gear, sizeof s_state.gear, text);
        else if (name == "ignition") copyText(s_state.ignition, sizeof s_state.ignition, text);
        else if (name == "engine") copyText(s_state.engine, sizeof s_state.engine, text);
        else if (name == "side_stand") copyText(s_state.stand, sizeof s_state.stand, text);
        else if (name == "turn_signals") copyText(s_state.turn, sizeof s_state.turn, text);
        else if (name == "high_beam") copyText(s_state.high, sizeof s_state.high, text);
        else if (name == "esa_damping") copyText(s_state.esa, sizeof s_state.esa, text);
        else if (name == "esa_preload") copyText(s_state.esaPre, sizeof s_state.esaPre, text);
        else if (name == "abs") copyText(s_state.absState, sizeof s_state.absState, text);
        else if (name == "brake_levers") copyText(s_state.brake, sizeof s_state.brake, text);
        else if (name == "oil_level") copyText(s_state.oil, sizeof s_state.oil, text);
        else if (name == "lamp_fault") copyText(s_state.lamp, sizeof s_state.lamp, text);
        else if (name == "clutch_kill") copyText(s_state.clutch, sizeof s_state.clutch, text);
    }
    xSemaphoreGive(s_lock);
}

void noteOutput(const std::string& name, bool on) {
    if (s_lock == nullptr) return;
    int idx = -1;
    if (name == "driving0") idx = 0;
    else if (name == "driving1") idx = 1;
    if (idx < 0) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.out[idx] = on;
    xSemaphoreGive(s_lock);
}

}  // namespace blebike
