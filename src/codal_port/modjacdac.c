#include "py/runtime.h"
#include "py/mphal.h"
#include "modmicrobit.h"

typedef struct _jacdac_role_obj_t {
    mp_obj_base_t base;
    void *role;
    qstr name;
    mp_obj_t handlers;
} jacdac_role_obj_t;

// Runs inside Jacdac processing (MicroPython's idle hook), so it must not allocate.
void microbit_hal_jacdac_event_callback(void *role, int code) {
    if (MP_STATE_PORT(jacdac_roles) == MP_OBJ_NULL) {
        return;
    }
    size_t n;
    mp_obj_t *items;
    mp_obj_list_get(MP_STATE_PORT(jacdac_roles), &n, &items);
    for (size_t i = 0; i < n; ++i) {
        jacdac_role_obj_t *r = MP_OBJ_TO_PTR(items[i]);
        if (r->role == role) {
            mp_map_elem_t *e = mp_map_lookup(mp_obj_dict_get_map(r->handlers), MP_OBJ_NEW_SMALL_INT(code), MP_MAP_LOOKUP);
            if (e && e->value != mp_const_none) {
                mp_sched_schedule(e->value, MP_OBJ_NEW_SMALL_INT(code));
            }
        }
    }
}

// Roles live on CODAL's heap and outlive a soft reboot, so free them before the GC heap goes.
void microbit_jacdac_deinit(void) {
    if (MP_STATE_PORT(jacdac_roles) != MP_OBJ_NULL) {
        MP_STATE_PORT(jacdac_roles) = MP_OBJ_NULL;
        microbit_hal_jacdac_role_free_all();
    }
}

static mp_obj_t jacdac_role_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *args) {
    static bool started;
    mp_arg_check_num(n_args, n_kw, 2, 2, false);
    qstr name = mp_obj_str_get_qstr(args[0]);
    if (MP_STATE_PORT(jacdac_roles) == MP_OBJ_NULL) {
        microbit_obj_pin_acquire(&microbit_p12_obj, microbit_pin_mode_jacdac);
        if (!started) {
            microbit_hal_jacdac_init();
            started = true;
        }
        MP_STATE_PORT(jacdac_roles) = mp_obj_new_list(0, NULL);
    }
    size_t n;
    mp_obj_t *items;
    mp_obj_list_get(MP_STATE_PORT(jacdac_roles), &n, &items);
    for (size_t i = 0; i < n; ++i) {
        if (((jacdac_role_obj_t *)MP_OBJ_TO_PTR(items[i]))->name == name) {
            return items[i];
        }
    }
    jacdac_role_obj_t *self = mp_obj_malloc(jacdac_role_obj_t, type);
    self->name = name;
    self->handlers = mp_obj_new_dict(0);
    // jacdac-c keeps the name pointer; the qstr lives until the soft reboot that frees the role.
    self->role = microbit_hal_jacdac_role_alloc(qstr_str(name), mp_obj_get_int_truncated(args[1]));
    mp_obj_list_append(MP_STATE_PORT(jacdac_roles), MP_OBJ_FROM_PTR(self));
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t jacdac_role_is_connected(mp_obj_t self_in) {
    jacdac_role_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_bool(microbit_hal_jacdac_is_connected(self->role));
}
static MP_DEFINE_CONST_FUN_OBJ_1(jacdac_role_is_connected_obj, jacdac_role_is_connected);

static mp_obj_t jacdac_role_read(size_t n_args, const mp_obj_t *args) {
    jacdac_role_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    size_t len;
    int reg = mp_obj_get_int(args[1]);
    int refresh_ms = n_args > 2 ? mp_obj_get_int(args[2]) : 1000;
    const uint8_t *data = microbit_hal_jacdac_read(self->role, reg, refresh_ms, &len);
    // A sensor ignores requests until it has a reading, so ask every 100 ms for up to 1 s.
    uint32_t start = mp_hal_ticks_ms();
    while (!data && mp_hal_ticks_ms() - start < 1000 && microbit_hal_jacdac_is_connected(self->role)) {
        mp_hal_delay_ms(10);
        data = microbit_hal_jacdac_read(self->role, reg, 100, &len);
    }
    return data ? mp_obj_new_bytes(data, len) : mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(jacdac_role_read_obj, 2, 3, jacdac_role_read);

static mp_obj_t jacdac_send(mp_obj_t self_in, int cmd, mp_obj_t data) {
    jacdac_role_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_buffer_info_t buf = { NULL, 0, 0 };
    if (data != mp_const_none) {
        mp_get_buffer_raise(data, &buf, MP_BUFFER_READ);
    }
    return mp_obj_new_bool(microbit_hal_jacdac_command(self->role, cmd, buf.buf, buf.len) == 0);
}

static mp_obj_t jacdac_role_write(mp_obj_t self_in, mp_obj_t reg, mp_obj_t data) {
    return jacdac_send(self_in, 0x2000 | mp_obj_get_int(reg), data);
}
static MP_DEFINE_CONST_FUN_OBJ_3(jacdac_role_write_obj, jacdac_role_write);

static mp_obj_t jacdac_role_command(size_t n_args, const mp_obj_t *args) {
    return jacdac_send(args[0], mp_obj_get_int(args[1]), n_args > 2 ? args[2] : mp_const_none);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(jacdac_role_command_obj, 2, 3, jacdac_role_command);

static mp_obj_t jacdac_role_on(mp_obj_t self_in, mp_obj_t event, mp_obj_t handler) {
    jacdac_role_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_obj_dict_store(self->handlers, MP_OBJ_NEW_SMALL_INT(mp_obj_get_int(event)), handler);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_3(jacdac_role_on_obj, jacdac_role_on);

static const mp_rom_map_elem_t jacdac_role_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_is_connected), MP_ROM_PTR(&jacdac_role_is_connected_obj) },
    { MP_ROM_QSTR(MP_QSTR_read), MP_ROM_PTR(&jacdac_role_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_write), MP_ROM_PTR(&jacdac_role_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_command), MP_ROM_PTR(&jacdac_role_command_obj) },
    { MP_ROM_QSTR(MP_QSTR_on), MP_ROM_PTR(&jacdac_role_on_obj) },
};
static MP_DEFINE_CONST_DICT(jacdac_role_locals_dict, jacdac_role_locals_dict_table);

static MP_DEFINE_CONST_OBJ_TYPE(
    jacdac_role_type,
    MP_QSTR_Role,
    MP_TYPE_FLAG_NONE,
    make_new, jacdac_role_make_new,
    locals_dict, &jacdac_role_locals_dict
    );

static const mp_rom_map_elem_t jacdac_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_jacdac) },
    { MP_ROM_QSTR(MP_QSTR_Role), MP_ROM_PTR(&jacdac_role_type) },
    { MP_ROM_QSTR(MP_QSTR_CONNECTED), MP_ROM_INT(0x100) },
    { MP_ROM_QSTR(MP_QSTR_DISCONNECTED), MP_ROM_INT(0x101) },
};
static MP_DEFINE_CONST_DICT(jacdac_module_globals, jacdac_module_globals_table);

const mp_obj_module_t jacdac_module = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&jacdac_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_jacdac, jacdac_module);
MP_REGISTER_ROOT_POINTER(mp_obj_t jacdac_roles);
