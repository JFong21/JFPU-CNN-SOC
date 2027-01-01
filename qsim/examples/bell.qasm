// A Bell pair: (|00> + |11>) / sqrt 2, then both measured (always the same result).
OPENQASM 2.0;
include "qelib1.inc";
qreg q[2];
creg c[2];
h q[0];
cx q[0], q[1];
measure q -> c;
