// Run one layer on the accelerator: write the descriptor, START, poll DONE.
#pragma once
#include "soc.h"
#ifndef MODEL_PARAMS_H
#define MODEL_PARAMS_H "model_params.h"
#endif
#include MODEL_PARAMS_H

// returns 0 on success, -1 if the accelerator rejected the descriptor
static inline int run_layer(const layer_desc_t *d) {
    ACC_SHAPE_IN = d->shape_in;
    ACC_SHAPE_K  = d->shape_k;
    ACC_MODE     = d->mode;
    ACC_W_BASE   = d->w_base;
    ACC_B_BASE   = d->b_base;
    ACC_REQ_M    = d->req_m;
    ACC_REQ_CFG  = d->req_cfg;
    ACC_CTRL     = CTRL_START;                  // clears DONE
    uint32_t st;
    while (!((st = ACC_STATUS) & STATUS_DONE)) ;
    return (st & STATUS_ERR) ? -1 : 0;
}
