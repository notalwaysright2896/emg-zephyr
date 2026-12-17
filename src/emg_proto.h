#ifndef EMG_PROTO_H
#define EMG_PROTO_H

#include <zephyr/bluetooth/uuid.h>

/*
* Client contract (Rapberry Pi or Mac m1)
* Any change here breaks on the other side as well
* Servicio de telemetria EAEB58A7-EE79-4A15-8178-24671C8D4795
* Caract diag EAEB58A8-EE79-4A15-8178-24671C8D4795
*/
#define BT_UUID_EMG_SVC_VAL \
BT_UUID_128_ENCODE(0xEAEB58A7, 0xEE79, 0x4A15, 0x8178, 0x24671C8D4795)

#define BT_UUID_EMG_DIAG_VAL \
BT_UUID_128_ENCODE(0xEAEB58A8, 0xEE79, 0x4A15, 0x8178, 0x24671C8D4795)

#define BT_UUID_EMG_SVC BT_UUID_DECLARE_128(BT_UUID_EMG_SVC_VAL)
#define BT_UUID_EMG_DIAG BT_UUID_DECLARE_128(BT_UUID_EMG_DIAG_VAL)

/*
* Diagnostics char payload:
* Python: struct.unpack('<IIIIHBB', data) 16 bytes
*/
struct emg_diag {
    uint32_t seq;
    uint32_t perdidas;
    uint32_t descartadas;
    uint16_t proc_us;
    uint8_t cls;
    uint8_t flags;
} __attribute__((packed));


#endif