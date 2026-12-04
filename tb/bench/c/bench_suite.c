/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: bench_suite.c
 * Description: Benchmark suite.
 *
 * Small, deterministic workloads chosen for different instruction mixes. Each
 * returns a checksum; main() brackets every benchmark with MARK_START/STOP and
 * reports the checksum, so the testbench measures each one separately and the
 * checksums can be compared across cores.
 */
#include "../bench.h"

/* exact-width types without libc headers; the same on the target and the host */
typedef __UINT8_TYPE__  u8;
typedef __UINT16_TYPE__ u16;
typedef __UINT32_TYPE__ u32;
typedef __INT16_TYPE__  s16;
typedef __INT32_TYPE__  s32;

static u32 seed;
static u32 lcg(void)
{
    seed = seed * 1103515245u + 12345u;
    return seed >> 8;
}

/* bitwise CRC-32: shifts, logic, short loops */
static u8 buf[512];
static u32 b_crc32(void)
{
    u32 c = 0xFFFFFFFFu;
    int i, k;
    for (i = 0; i < 256; i++) {
        c ^= buf[i];
        for (k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
    }
    return ~c;
}

/* block copies: word and long moves, post-increment addressing */
static u16 src16[256], dst16[256];
static u32 src32[128], dst32[128];
static u32 b_copy(void)
{
    u32 s = 0;
    int r, i;
    for (r = 0; r < 4; r++) {
        const u16 *a = src16; u16 *b = dst16;
        for (i = 0; i < 256; i++) *b++ = *a++;
        {
            const u32 *c = src32; u32 *d = dst32;
            for (i = 0; i < 128; i++) *d++ = *c++ + r;
        }
    }
    for (i = 0; i < 256; i++) s += dst16[i];
    for (i = 0; i < 128; i++) s ^= dst32[i];
    return s;
}

/* insertion sort: compares, branches, indexed memory access */
static s16 arr[96];
static u32 b_sort(void)
{
    int i, j;
    u32 s = 0;
    for (i = 0; i < 96; i++) arr[i] = (s16)lcg();
    for (i = 1; i < 96; i++) {
        s16 v = arr[i];
        for (j = i - 1; j >= 0 && arr[j] > v; j--)
            arr[j + 1] = arr[j];
        arr[j + 1] = v;
    }
    for (i = 0; i < 96; i++) s = s * 31 + (u16)arr[i];
    return s;
}

/* string handling: byte loads, compares, pointer walks */
static const char text[] =
    "the quick brown fox jumps over the lazy dog while the lazy dog "
    "sleeps under the old oak tree and the fox keeps on running far away "
    "into the forest where no dog has ever been seen before today";
static const char *words[] = { "the", "dog", "fox", "tree", "forest", "zebra" };
static int my_strlen(const char *s) { const char *p = s; while (*p) p++; return p - s; }
static int my_strncmp(const char *a, const char *b, int n)
{
    while (n-- > 0) {
        if (*a != *b) return (u8)*a - (u8)*b;
        if (!*a) return 0;
        a++; b++;
    }
    return 0;
}
static u32 b_strings(void)
{
    u32 s = my_strlen(text);
    int w, i;
    for (w = 0; w < 6; w++) {
        int n = my_strlen(words[w]), hits = 0;
        for (i = 0; text[i]; i++)
            if (my_strncmp(text + i, words[w], n) == 0) hits++;
        s = s * 7 + hits;
    }
    return s;
}

/* 16-bit matrix multiply: MULS, word arithmetic */
static s16 ma[8][8], mb[8][8];
static s32 mc[8][8];
static u32 b_matmul(void)
{
    int i, j, k, r;
    u32 s = 0;
    for (i = 0; i < 8; i++)
        for (j = 0; j < 8; j++) {
            ma[i][j] = (s16)(lcg() & 0x3FF) - 512;
            mb[i][j] = (s16)(lcg() & 0x3FF) - 512;
        }
    for (r = 0; r < 2; r++)
        for (i = 0; i < 8; i++)
            for (j = 0; j < 8; j++) {
                s32 acc = 0;
                for (k = 0; k < 8; k++) acc += (s32)ma[i][k] * mb[k][j];
                mc[i][j] = acc + r;
            }
    for (i = 0; i < 8; i++)
        for (j = 0; j < 8; j++) s ^= (u32)mc[i][j] + (u32)(i * 8 + j);
    return s;
}

/* linked list: pointer chasing, struct field access */
struct node { struct node *next; s16 val; u8 tag; };
static struct node nodes[64];
static u32 b_list(void)
{
    int i, r;
    u32 s = 0;
    for (i = 0; i < 64; i++) {
        int j = (i * 37 + 11) & 63;  /* permuted order */
        nodes[i].next = &nodes[j];
        nodes[i].val = (s16)(i * 91 - 1000);
        nodes[i].tag = (u8)i;
    }
    for (r = 0; r < 12; r++) {
        struct node *p = &nodes[r];
        for (i = 0; i < 64; i++) {
            s += p->val + p->tag;
            p = p->next;
        }
    }
    return s;
}

/* calls: recursion, argument passing, stack frames */
static s32 fib(int n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }
struct pt { s16 x, y; };
static struct pt add(struct pt a, struct pt b) { struct pt c = { a.x + b.x, a.y + b.y }; return c; }
static u32 b_calls(void)
{
    struct pt p = { 1, 2 }, q = { 3, -4 };
    int i;
    for (i = 0; i < 40; i++) p = add(p, q);
    return (u32)fib(13) * 65536u + (u16)p.x + (u16)p.y;
}

/* decimal conversion: 32-bit division and modulo, unsigned and signed
 * (__udivsi3 / __umodsi3 / __divsi3 / __modsi3, which reduce to DIVU) */
static char out[16];
static u32 b_itoa(void)
{
    u32 s = 1;
    int i;
    for (i = 0; i < 40; i++) {
        u32 v = lcg() * 3u + (u32)i, t = v, back = 0;
        s32 sv = (s32)(lcg() ^ 0x55AA55AAu) - 0x40000000, st = sv;
        int n = 0, k;
        do { out[n++] = (char)('0' + t % 10u); t /= 10u; } while (t);
        for (k = n; k--; ) back = back * 10u + (u32)(out[k] - '0');
        s = s * 31u + (back ^ v) + (u32)n * 7u + (u32)out[0];     /* back == v */
        n = 0;
        do { out[n++] = (char)('0' + (st % 10 < 0 ? -(st % 10) : st % 10)); st /= 10; } while (st);
        s = s * 31u + (u32)n + (u32)(out[0] - '0') + (u32)(sv / 7) + (u32)(sv % 13);
    }
    return s;
}

typedef u32 (*bench_fn)(void);
static const bench_fn benches[] = {
    b_crc32, b_copy, b_sort, b_strings, b_matmul, b_list, b_calls, b_itoa
};

int main(void)
{
    unsigned i;
    seed = 12345u;
    for (i = 0; i < sizeof buf; i++) buf[i] = (u8)lcg();
    for (i = 0; i < 256; i++) src16[i] = (u16)lcg();
    for (i = 0; i < 128; i++) src32[i] = lcg();

    for (i = 0; i < sizeof benches / sizeof benches[0]; i++) {
        u32 r;
        MARK_START(i + 1);
        r = benches[i]();
        MARK_STOP(i + 1);
        RESULT(r);
    }
    return 0;
}
