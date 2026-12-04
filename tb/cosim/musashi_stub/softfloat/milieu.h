/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: milieu.h
 * Description: Stands in for SoftFloat's milieu.h, which Musashi's
 *              m68kcpu.h includes after its own integer types. SoftFloat is
 *              not part of this repository; Musashi takes its signed integer
 *              types from it (int8, int16 and int32 appear in casts outside
 *              the FPU too).
 */

#ifndef MILIEU_STUB_H
#define MILIEU_STUB_H

typedef sint8  int8;
typedef sint16 int16;
typedef sint32 int32;
typedef sint64 int64;

#endif
