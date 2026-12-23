// Run one layer on the accelerator: write the descriptor, START, poll DONE.
#pragma once
#include "soc.h"
#ifndef MODEL_PARAMS_H
#define MODEL_PARAMS_H "model_params.h"
#endif
#include MODEL_PARAMS_H

// ACCEL_IDLE(): defined before this file by a program with work that can't wait for a whole
// layer (fw/sar.c answers the flight controller's commands; its interrupt handler has already
// moved the bytes out of the UART, guide 25)
#ifndef ACCEL_IDLE
#define ACCEL_IDLE() ((void)0)
#endif

// MODE bits added to every layer's: zero skipping (MODE_ZSKIP) is on unless a program turns it
// off. The same outputs either way, only RUN_CYCLES changes; builds without it ignore the bit
static uint32_t accel_mode_or = MODE_ZSKIP;

// returns 0 on success, -1 if the accelerator rejected the descriptor
static inline int run_layer(const layer_desc_t *d) {
    ACC_SHAPE_IN = d->shape_in;
    ACC_SHAPE_K  = d->shape_k;
    ACC_MODE     = d->mode | accel_mode_or;
    ACC_W_BASE   = d->w_base;
    ACC_B_BASE   = d->b_base;
    ACC_REQ_M    = d->req_m;
    ACC_REQ_CFG  = d->req_cfg;
    ACC_CTRL     = CTRL_START;                  // clears DONE
    uint32_t st;
    while (!((st = ACC_STATUS) & STATUS_DONE)) ACCEL_IDLE();
    return (st & STATUS_ERR) ? -1 : 0;
}
