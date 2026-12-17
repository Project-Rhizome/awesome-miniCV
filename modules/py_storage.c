#include "storage.h"

#include "py/obj.h"
#include "py/runtime.h"

/* ============================================================================
 * Built-in `storage` Python Module (Bank 2 Flash Persistence)
 *
 *   - storage.has_main()        -> bool
 *   - storage.load_main()       -> str or None
 *   - storage.save_main(code)   -> int (bytes saved)
 *   - storage.clear_main()      -> None
 *   - storage.has_config()      -> bool
 *   - storage.load_config()     -> str or None
 *   - storage.save_config(text) -> int (bytes saved)
 *   - storage.clear_config()    -> None
 * ============================================================================ */

static void raise_storage_err(int rc) {
    if (rc == STORAGE_ERR_TOO_LARGE) {
        mp_raise_ValueError(MP_ERROR_TEXT("payload exceeds Flash slot capacity"));
    } else if (rc == STORAGE_ERR_INVALID) {
        mp_raise_ValueError(MP_ERROR_TEXT("empty or invalid storage payload"));
    } else if (rc == STORAGE_ERR_VERIFY) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Flash CRC32 verify failed"));
    } else {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Flash erase/program error"));
    }
}

static mp_obj_t py_storage_has_main(void) {
    return mp_obj_new_bool(storage_has_main() != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_storage_has_main_obj, py_storage_has_main);

static mp_obj_t py_storage_load_main(void) {
    size_t len = 0U;
    const char *src = storage_get_main(&len);
    if (src == NULL) {
        return mp_const_none;
    }
    return mp_obj_new_str(src, len);
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_storage_load_main_obj, py_storage_load_main);

static mp_obj_t py_storage_save_main(mp_obj_t src_obj) {
    size_t len = 0U;
    const char *src = mp_obj_str_get_data(src_obj, &len);
    int rc = storage_save_main(src, len);
    if (rc != STORAGE_OK) {
        raise_storage_err(rc);
    }
    return mp_obj_new_int_from_uint(len);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_storage_save_main_obj, py_storage_save_main);

static mp_obj_t py_storage_clear_main(void) {
    int rc = storage_clear_main();
    if (rc != STORAGE_OK) {
        raise_storage_err(rc);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_storage_clear_main_obj, py_storage_clear_main);

static mp_obj_t py_storage_has_config(void) {
    return mp_obj_new_bool(storage_has_config() != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_storage_has_config_obj, py_storage_has_config);

static mp_obj_t py_storage_load_config(void) {
    size_t len = 0U;
    const char *src = storage_get_config(&len);
    if (src == NULL) {
        return mp_const_none;
    }
    return mp_obj_new_str(src, len);
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_storage_load_config_obj, py_storage_load_config);

static mp_obj_t py_storage_save_config(mp_obj_t src_obj) {
    size_t len = 0U;
    const char *src = mp_obj_str_get_data(src_obj, &len);
    int rc = storage_save_config(src, len);
    if (rc != STORAGE_OK) {
        raise_storage_err(rc);
    }
    return mp_obj_new_int_from_uint(len);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_storage_save_config_obj, py_storage_save_config);

static mp_obj_t py_storage_clear_config(void) {
    int rc = storage_clear_config();
    if (rc != STORAGE_OK) {
        raise_storage_err(rc);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_storage_clear_config_obj, py_storage_clear_config);

static const mp_rom_map_elem_t storage_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),     MP_ROM_QSTR(MP_QSTR_storage) },
    { MP_ROM_QSTR(MP_QSTR_has_main),     MP_ROM_PTR(&py_storage_has_main_obj) },
    { MP_ROM_QSTR(MP_QSTR_load_main),    MP_ROM_PTR(&py_storage_load_main_obj) },
    { MP_ROM_QSTR(MP_QSTR_save_main),    MP_ROM_PTR(&py_storage_save_main_obj) },
    { MP_ROM_QSTR(MP_QSTR_clear_main),   MP_ROM_PTR(&py_storage_clear_main_obj) },
    { MP_ROM_QSTR(MP_QSTR_has_config),   MP_ROM_PTR(&py_storage_has_config_obj) },
    { MP_ROM_QSTR(MP_QSTR_load_config),  MP_ROM_PTR(&py_storage_load_config_obj) },
    { MP_ROM_QSTR(MP_QSTR_save_config),  MP_ROM_PTR(&py_storage_save_config_obj) },
    { MP_ROM_QSTR(MP_QSTR_clear_config), MP_ROM_PTR(&py_storage_clear_config_obj) },
};
static MP_DEFINE_CONST_DICT(storage_module_globals, storage_module_globals_table);

const mp_obj_module_t storage_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&storage_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_storage, storage_user_cmodule);
