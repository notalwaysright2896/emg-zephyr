#ifndef BLE_H
#define BLE_H
#include "emg_proto.h"

int ble_notify_diag(const struct emg_diag *d);
int ble_start(void);

#endif