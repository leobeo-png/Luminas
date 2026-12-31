/**
 * @file    lzfx.c
 * @brief   LZFX decompressor. Contract: lzfx.h
 *
 * Stream = sequence of items, each starting with a control byte LLLooooo:
 *   LLL = 0      literal run: the next ooooo + 1 bytes are copied
 *   LLL = 1..6   back-reference, length LLL + 2
 *   LLL = 7      back-reference, length 7 + next byte + 2
 * A back-reference ends with the low offset byte; distance = offset + 1.
 */
#include "app/lzfx.h"

int lzfx_unpack(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap)
{
    size_t i = 0;
    size_t o = 0;

    while (i < in_len)
    {
        uint8_t ctrl = in[i++];
        size_t  len = ctrl >> 5;

        if (len == 0u)
        {
            len = (size_t)ctrl + 1u;
            if (len > in_len - i || len > out_cap - o)
            {
                return -1;
            }
            while (len-- > 0u)
            {
                out[o++] = in[i++];
            }
        }
        else
        {
            if (len == 7u)
            {
                if (i >= in_len)
                {
                    return -1;
                }
                len += in[i++];
            }
            len += 2u;
            if (i >= in_len)
            {
                return -1;
            }
            size_t dist = (((size_t)ctrl & 0x1Fu) << 8) + in[i++] + 1u;
            if (dist > o || len > out_cap - o)
            {
                return -1;
            }
            while (len-- > 0u)              /* may overlap: byte by byte */
            {
                out[o] = out[o - dist];
                o++;
            }
        }
    }
    return (int)o;
}
