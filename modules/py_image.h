#ifndef MINORCV_PY_IMAGE_H
#define MINORCV_PY_IMAGE_H

#include "framebuffer.h"
#include "imlib.h"
#include "py/obj.h"

extern const mp_obj_type_t py_image_type;
extern const mp_obj_type_t py_blob_type;

/* Create a zero-copy Python Image wrapper pointing directly to img->data in AXI SRAM */
mp_obj_t py_image_new(const image_t *img);

/* Create a CSI-managed zero-copy Image bound to framebuffer generation `fb_gen` */
mp_obj_t py_image_new_csi(const image_t *img, uint32_t fb_gen);

/* Extract const image_t * from a Python Image object (returns NULL if wrong type;
 * raises RuntimeError if the underlying CSI framebuffer has been invalidated) */
const image_t *py_image_get_c(mp_obj_t obj);

/* Create a Python Blob object from imlib_blob_t */
mp_obj_t py_blob_new_from_c(const imlib_blob_t *b);

/* Extract imlib_blob_t from a Python Blob object (returns 0 on success, -1 if wrong type) */
int py_blob_extract(mp_obj_t obj, imlib_blob_t *out_blob);

/* Parse Python threshold list (RGB, CIE Lab, or Grayscale) into C array */
size_t py_parse_thresholds(
    pixformat_t        pixfmt,
    imlib_color_space_t color_space,
    mp_obj_t           thresh_obj,
    imlib_threshold_t *out_thresholds
);

#endif /* MINORCV_PY_IMAGE_H */
