// Noise-removing microphone constants. The numbers come from model/dnmodel.py (and the trained
// network's scales) through dn_cfg.svh, written by model/gen.py.
package dn_pkg;
`include "dn_cfg.svh"
    localparam int DN_N = 1 << DN_LOG2N;
endpackage
