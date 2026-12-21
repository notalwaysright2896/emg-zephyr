#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/gatt.h>

#include "ble.h"
#include "emg_proto.h"

LOG_MODULE_REGISTER(ble, LOG_LEVEL_INF);


static bool diag_notify_on;

static void diag_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    diag_notify_on = (value & BT_GATT_CCC_NOTIFY) != 0;
    LOG_INF("notificaciones %s", diag_notify_on ? "activadas" : "desactivadas");
}

BT_GATT_SERVICE_DEFINE(emg_svc,
    BT_GATT_PRIMARY_SERVICE(BT_UUID_EMG_SVC),
    BT_GATT_CHARACTERISTIC(BT_UUID_EMG_DIAG, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(diag_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

#define DEVICE_NAME CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_EMG_SVC_VAL),
};

static const struct bt_data sd[] = {
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

/* Arranca el advertising conectable. Con BT_LE_ADV_OPT_CONN el controlador
 * lo detiene solo al crearse una conexion, asi que hay que volver a llamarla
 * cuando el objeto de conexion queda libre (ver on_recycled). */
static int start_adv(void)
{
    int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

    if (err) {
        LOG_ERR("Advertising failed to start (err %d)", err);
        return err;
    }
    LOG_INF("Advertising successfully started as %s", DEVICE_NAME);
    return 0;
}

static void on_connected(struct bt_conn *conn, uint8_t err)
{
    struct bt_conn_info info;

    if (err)
    {
        LOG_ERR("conexion fallida: %u", err);
        return;
    }
    if (bt_conn_get_info(conn, &info) == 0)
    {
        LOG_INF("connectado intervalo = %u.%02u ms latency=%u timeout=%u ms",
                info.le.interval * 125 / 100,
                (info.le.interval * 125) % 100,
                info.le.latency,
                info.le.timeout * 10);
    }
}


static void on_disconnected(struct bt_conn *conn, uint8_t reason)
{
    LOG_INF("desconectado, razon 0x%02x", reason);
}

/* El stack libera el objeto de conexion despues de on_disconnected; con
 * CONFIG_BT_MAX_CONN=1 reiniciar el advertising dentro de on_disconnected
 * fallaria con -ENOMEM. recycled llega cuando el objeto ya volvio al pool. */
static void on_recycled(void)
{
    start_adv();
}

BT_CONN_CB_DEFINE(conn_cbs) = {
    .connected    = on_connected,
    .disconnected = on_disconnected,
    .recycled     = on_recycled,
};

int ble_notify_diag(const struct emg_diag *d)
{
    if (!diag_notify_on) {
        return -ENOTCONN;
    }
    return bt_gatt_notify(NULL,  &emg_svc.attrs[2], d, sizeof(*d));
}

int ble_start(void)
{
    int err;

    err = bt_enable(NULL);
    if (err) {
        LOG_ERR("Bluetooth init failed (err %d)", err);
        return err;
    }

    return start_adv();
}
