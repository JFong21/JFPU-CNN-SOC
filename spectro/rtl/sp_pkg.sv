// Spectrogram constants. The numbers come from model/spmodel.py through sp_cfg.svh.
package sp_pkg;
`include "sp_cfg.svh"
    localparam int SP_N    = 1 << SP_LOG2N;
    localparam int SP_NBIN = SP_N / 2;
endpackage
