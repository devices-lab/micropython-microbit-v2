#include "main.h"
#include "microbithal.h"
#include "jacdac.h"

extern "C" {

void app_init_services(void) {
    jd_role_manager_init();
}

static void client_event(void *, int event, void *arg0, void *arg1) {
    if (event == JD_CLIENT_EV_SERVICE_PACKET && jd_is_event((jd_packet_t *)arg1)) {
        if (jd_role_t *role = jd_role_by_service((jd_device_service_t *)arg0))
            microbit_hal_jacdac_event_callback(role, jd_event_code((jd_packet_t *)arg1));
    } else if (event == JD_CLIENT_EV_ROLE_CHANGED) {
        jd_role_t *role = (jd_role_t *)arg1;
        microbit_hal_jacdac_event_callback(role, role->service ? JD_ROLE_EV_CONNECTED : JD_ROLE_EV_DISCONNECTED);
    }
}

void microbit_hal_jacdac_init(void) {
    jacdac_init(uBit.io.P12);
    jd_client_subscribe(client_event, NULL);
}

void *microbit_hal_jacdac_role_alloc(const char *name, uint32_t service_class) {
    return jd_role_alloc(name, service_class);
}

void microbit_hal_jacdac_role_free_all(void) {
    jd_role_free_all();
}

bool microbit_hal_jacdac_is_connected(void *role) {
    return jd_is_connected((jd_role_t *)role);
}

const uint8_t *microbit_hal_jacdac_read(void *role, int reg, int refresh_ms, size_t *len) {
    jd_role_t *r = (jd_role_t *)role;
    if (!jd_is_connected(r))
        return NULL;
    const jd_register_query_t *q = jd_service_query(r->service, reg, refresh_ms);
    if (!q || !q->resp_size)
        return NULL;
    *len = q->resp_size;
    return (const uint8_t *)jd_register_data(q);
}

int microbit_hal_jacdac_command(void *role, int cmd, const uint8_t *data, size_t len) {
    return jd_send_command((jd_role_t *)role, cmd, data, len);
}
}
