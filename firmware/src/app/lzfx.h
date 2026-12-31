/**
 * @file    lzfx.h
 * @brief   LZFX decompressor. Own implementation of the LZFX/LZF stream
 *          format (format: LZFX by Andrew Collette, LZF by Marc Lehmann; as
 *          described in RedBoard io_dll/src/utils/hid_impl.c).
 *
 * @layer   app (pure logic, host-tested)
 * @errors  -1 on truncated input, output overflow or a bad back-reference.
 *          Never reads or writes outside the given buffers.
 * @traces  SR-I-07, SR-C-05
 */
#ifndef LZFX_H
#define LZFX_H

#include <stddef.h>
#include <stdint.h>

/** @return number of bytes written to out, or -1. */
int lzfx_unpack(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap);

#endif /* LZFX_H */
