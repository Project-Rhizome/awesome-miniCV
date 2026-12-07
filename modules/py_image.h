#ifndef MINORCV_PY_IMAGE_H
#define MINORCV_PY_IMAGE_H

#include "framebuffer.h"
#include "imlib.h"
#include "py/obj.h"

extern const mp_obj_type_t py_image_type;
extern const mp_obj_type_t py_blob_type;

/* Create a zero-copy Python Image wrapper pointing directly to img->data in AXI SRAM */
mp_obj_t py_image_new(const image_t *img);

/* Extract imlib_blob_t from a Python Blob object (returns 0 on success, -1 if wrong type) */
int py_blob_extract(mp_obj_t obj, imlib_blob_t *out_blob);

#endif /* MINORCV_PY_IMAGE_H */
