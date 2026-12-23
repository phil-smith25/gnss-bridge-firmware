#include "BLEBridge.h"
#include "Bridge.h"
#include "esp_log.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char* TAG = "BLEBridge";

BLEBridge* BLEBridge::s_instance = nullptr;

// Nordic UART and Moving Base BLE UUID Definitions to match iOS BLEClient exactly
static const ble_uuid128_t SVC_ROVER_UUID = BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E);
static const ble_uuid128_t CHAR_ROVER_TX_UUID = BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x03, 0x00, 0x40, 0x6E);
static const ble_uuid128_t CHAR_ROVER_RX_UUID = BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x02, 0x00, 0x40, 0x6E);

static const ble_uuid128_t SVC_BASE_UUID = BLE_UUID128_INIT(0xDE, 0x74, 0x2D, 0xF0, 0x70, 0x13, 0x12, 0xB5, 0x44, 0x4B, 0xB1, 0xC5, 0x01, 0x00, 0x95, 0xA4);
static const ble_uuid128_t CHAR_BASE_TX_UUID = BLE_UUID128_INIT(0xDE, 0x74, 0x2D, 0xF0, 0x70, 0x13, 0x12, 0xB5, 0x44, 0x4B, 0xB1, 0xC5, 0x03, 0x00, 0x95, 0xA4);

static void bleHostTask(void* param) {
    ESP_LOGI(TAG, "BLE Stack Runloop Spun Up");
    nimble_port_run();
    nimble_port_deinit(); // Replaced deprecated nimble_port_freertos_deinit()
}

BLEBridge::BLEBridge(Bridge* bridgeInstance)
    : m_bridge(bridgeInstance)
    , m_connHandle(BLE_HS_CONN_HANDLE_NONE)
    , m_mtu(23)
    , m_connected(false)
    , m_handleRoverTx(0)
    , m_handleRoverRx(0)
    , m_handleBaseTx(0)
{
    s_instance = this;
}

BLEBridge::~BLEBridge() {
    if (s_instance == this) {
        s_instance = nullptr;
    }
}

int BLEBridge::gapEventCallback(struct ble_gap_event* event, void* arg) {
    auto* self = static_cast<BLEBridge*>(arg);
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                struct ble_gap_conn_desc desc;
                if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0) {
                    ESP_LOGI(TAG, "BLE Connection established! peer=%02x:%02x:%02x:%02x:%02x:%02x",
                             desc.peer_id_addr.val[5], desc.peer_id_addr.val[4], desc.peer_id_addr.val[3],
                             desc.peer_id_addr.val[2], desc.peer_id_addr.val[1], desc.peer_id_addr.val[0]);
                } else {
                    ESP_LOGI(TAG, "BLE Connection established!");
                }
                self->handleConnect(event->connect.conn_handle);
            } else {
                ESP_LOGE(TAG, "BLE Connection failed; status=%d", event->connect.status);
                self->handleDisconnect();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "BLE client disconnected.");
            self->handleDisconnect();
            break;

        case BLE_GAP_EVENT_MTU:
            self->handleMtuChange(event->mtu.conn_handle, event->mtu.value);
            break;

        case BLE_GAP_EVENT_SUBSCRIBE:
            // attr_handle 16 = Rover TX, 24 = Base TX (matches m_handleRoverTx/m_handleBaseTx
            // logged at startup would be nicer, but these are stable given our fixed svc table).
            ESP_LOGI(TAG, "Subscribe: attr_handle=%d cur_notify=%d cur_indicate=%d (was notify=%d indicate=%d) reason=%d",
                     event->subscribe.attr_handle,
                     event->subscribe.cur_notify, event->subscribe.cur_indicate,
                     event->subscribe.prev_notify, event->subscribe.prev_indicate,
                     event->subscribe.reason);
            break;
    }
    return 0;
}

int BLEBridge::gattServerAccessCallback(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt* ctxt, void* arg) {
    auto* self = static_cast<BLEBridge*>(arg);
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        if (attr_handle == self->m_handleRoverRx) {
            // Push incoming NTRIP / RTCM data into our pipeline
            // A write can arrive as a chain of buffers, so walk all of them;
            // the first alone may hold only part of it. The uplink router
            // accepts any chunking.
            for (const struct os_mbuf* om = ctxt->om; om != nullptr; om = SLIST_NEXT(om, om_next)) {
                self->handleRxWrite(om->om_data, om->om_len);
            }
            return 0;
        }
    }
    return BLE_ATT_ERR_UNLIKELY;
}

void BLEBridge::onSyncCallback() {
    ESP_LOGI(TAG, "NimBLE Host/Controller synced. Starting advertisements.");
    // Force device address security context setup
    uint8_t addr_type;
    int rc = ble_hs_id_infer_auto(0, &addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "Address resolution failed; rc=%d", rc);
    }
    ESP_LOGI(TAG, "Characteristic handles: roverTx=%d roverRx=%d baseTx=%d",
             s_instance->m_handleRoverTx, s_instance->m_handleRoverRx, s_instance->m_handleBaseTx);
    s_instance->startAdvertising();
}

void BLEBridge::onResetCallback(int reason) {
    ESP_LOGW(TAG, "NimBLE stack reset occurred! Reason code: %d", reason);
}

void BLEBridge::setupServices() {
    ble_svc_gap_init();
    ble_svc_gatt_init();

    ble_svc_gap_device_name_set("ELK-F9P-Bridge");

    // Fully initialized structures to avoid -Werror=missing-field-initializers
    //
    // All three tables below must be `static`: ble_gatts_add_svcs() stores a
    // raw pointer to gattServices (and each svc entry's `characteristics`
    // pointer) without copying. Those pointers aren't actually read until
    // ble_gatts_start() runs later on the NimBLE host task during sync, so
    // stack-local storage here would be dangling by that point. A nested
    // compound literal (e.g. `(struct ble_gatt_chr_def[]){...}`) does NOT
    // inherit staticness from the outer array, so each characteristics list
    // must be its own named static array rather than an inline literal.
    static const struct ble_gatt_chr_def roverCharacteristics[] = {
        {
            .uuid = &CHAR_ROVER_TX_UUID.u,
            .access_cb = gattServerAccessCallback,
            .arg = this,
            .descriptors = NULL,
            .flags = BLE_GATT_CHR_F_NOTIFY,
            .min_key_size = 0,
            .val_handle = &m_handleRoverTx,
            .cpfd = NULL
        },
        {
            .uuid = &CHAR_ROVER_RX_UUID.u,
            .access_cb = gattServerAccessCallback,
            .arg = this,
            .descriptors = NULL,
            .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            .min_key_size = 0,
            .val_handle = &m_handleRoverRx,
            .cpfd = NULL
        },
        {
            .uuid = NULL,
            .access_cb = NULL,
            .arg = NULL,
            .descriptors = NULL,
            .flags = 0,
            .min_key_size = 0,
            .val_handle = NULL,
            .cpfd = NULL
        }
    };

    static const struct ble_gatt_chr_def baseCharacteristics[] = {
        {
            .uuid = &CHAR_BASE_TX_UUID.u,
            .access_cb = gattServerAccessCallback,
            .arg = this,
            .descriptors = NULL,
            .flags = BLE_GATT_CHR_F_NOTIFY,
            .min_key_size = 0,
            .val_handle = &m_handleBaseTx,
            .cpfd = NULL
        },
        {
            .uuid = NULL,
            .access_cb = NULL,
            .arg = NULL,
            .descriptors = NULL,
            .flags = 0,
            .min_key_size = 0,
            .val_handle = NULL,
            .cpfd = NULL
        }
    };

    static const struct ble_gatt_svc_def gattServices[] = {
        {
            .type = BLE_GATT_SVC_TYPE_PRIMARY,
            .uuid = &SVC_ROVER_UUID.u,
            .includes = NULL,
            .characteristics = roverCharacteristics
        },
        {
            .type = BLE_GATT_SVC_TYPE_PRIMARY,
            .uuid = &SVC_BASE_UUID.u,
            .includes = NULL,
            .characteristics = baseCharacteristics
        },
        {
            .type = 0,
            .uuid = NULL,
            .includes = NULL,
            .characteristics = NULL
        }
    };

    ble_gatts_count_cfg(gattServices);
    ble_gatts_add_svcs(gattServices);
}

void BLEBridge::startAdvertising() {
    struct ble_gap_adv_params adv_params{};
    struct ble_hs_adv_fields fields{};
    struct ble_hs_adv_fields rsp_fields{};

    // Legacy advertising PDUs cap out at 31 bytes. Flags (3B) + the 128-bit
    // service UUID (18B) already use 21 of those; the device name (16B)
    // doesn't fit alongside them, so it goes in the scan response instead.
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    fields.uuids128 = &SVC_ROVER_UUID;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Field configurations rejected; rc=%d", rc);
        return;
    }

    memset(&rsp_fields, 0, sizeof(rsp_fields));
    rsp_fields.name = (uint8_t*)"ELK-F9P-Bridge";
    rsp_fields.name_len = strlen("ELK-F9P-Bridge");
    rsp_fields.name_is_complete = 1;

    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Scan response configuration rejected; rc=%d", rc);
        return;
    }

    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(
        BLE_OWN_ADDR_PUBLIC, 
        nullptr, 
        BLE_HS_FOREVER, 
        &adv_params, 
        gapEventCallback, 
        this
    );
    if (rc != 0) {
        ESP_LOGE(TAG, "Ad launch failed; rc=%d", rc);
    }
}

bool BLEBridge::begin() {
    // NimBLE logs two INFO lines per notification sent (~80 KB of console
    // text per 30 s at our data rate), which slows the bridge loop. The
    // sdkconfig sets NimBLE's level to WARNING; this also covers its log tag
    // if a rebuilt sdkconfig ever drops that.
    esp_log_level_set("NimBLE", ESP_LOG_WARN);
    nimble_port_init();
    setupServices();

    ble_hs_cfg.sync_cb = onSyncCallback;
    ble_hs_cfg.reset_cb = onResetCallback;

    xTaskCreate(bleHostTask, "nimble_host", 4096, nullptr, 6, nullptr);
    return true;
}

void BLEBridge::handleConnect(uint16_t conn_handle) {
    m_connHandle = conn_handle;
    m_connected = true;
}

void BLEBridge::handleDisconnect() {
    m_connHandle = BLE_HS_CONN_HANDLE_NONE;
    m_connected = false;
    m_mtu = 23;
    startAdvertising();
}

void BLEBridge::handleMtuChange(uint16_t conn_handle, uint16_t mtu) {
    m_mtu = mtu;
    ESP_LOGI(TAG, "Negotiated Max Transmit Unit: %d bytes", m_mtu);
}

void BLEBridge::handleRxWrite(const uint8_t* data, size_t length) {
    if (m_bridge && length > 0) {
        m_bridge->handleUplinkWrite(data, length);
    }
}

size_t BLEBridge::sendRoverData(const uint8_t* data, size_t length) {
    return notifyChunked(m_handleRoverTx, data, length);
}

size_t BLEBridge::sendBaseData(const uint8_t* data, size_t length) {
    return notifyChunked(m_handleBaseTx, data, length);
}

size_t BLEBridge::notifyChunked(uint16_t attr_handle, const uint8_t* data, size_t length) {
    if (!m_connected || attr_handle == 0) return 0;

    const size_t chunk_size = m_mtu - 3;
    size_t accepted = 0;

    for (size_t offset = 0; offset < length; offset += chunk_size) {
        const size_t to_send = (length - offset > chunk_size) ? chunk_size : (length - offset);
        struct os_mbuf* om = ble_hs_mbuf_from_flat(data + offset, to_send);
        // NimBLE frees om whether or not the notify succeeds.
        if (om != nullptr && ble_gattc_notify_custom(m_connHandle, attr_handle, om) == 0) {
            accepted += to_send;
        }
    }
    return accepted;
}
