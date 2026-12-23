#pragma once

#include <stdint.h>
#include <stddef.h>
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"

class Bridge;

class BLEBridge {
public:
    BLEBridge(Bridge* bridgeInstance);
    ~BLEBridge();

    bool begin();
    
    // Sends raw bytes out via the Rover TX characteristic (divided into MTU chunks).
    // Returns how many bytes the BLE stack accepted; the rest were dropped.
    size_t sendRoverData(const uint8_t* data, size_t length);
    
    // Sends raw bytes out via the Base TX characteristic (same return value)
    size_t sendBaseData(const uint8_t* data, size_t length);

    bool isConnected() const { return m_connected; }
    uint16_t getMtu() const { return m_mtu; }

    // Event hooks mapped back from NimBLE callbacks
    void handleConnect(uint16_t conn_handle);
    void handleDisconnect();
    void handleMtuChange(uint16_t conn_handle, uint16_t mtu);
    void handleRxWrite(const uint8_t* data, size_t length);
    void startAdvertising();

private:
    static int gattServerAccessCallback(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt* ctxt, void* arg);
    static int gapEventCallback(struct ble_gap_event* event, void* arg);
    static void onSyncCallback();
    static void onResetCallback(int reason);
    
    void setupServices();
    size_t notifyChunked(uint16_t attr_handle, const uint8_t* data, size_t length);

    Bridge* m_bridge;
    uint16_t m_connHandle;
    uint16_t m_mtu;
    volatile bool m_connected;

    // Attribute handles populated during GATT registration
    uint16_t m_handleRoverTx;
    uint16_t m_handleRoverRx;
    uint16_t m_handleBaseTx;

    // Static pointer for context recovery in global NimBLE callbacks
    static BLEBridge* s_instance;
};