// Quantum teleportation: qubit 0's state (ry(1.1) rz(0.7) |0>) moves to qubit 2, through a Bell
// pair (1, 2), two measurements and two gates conditioned on their results.
OPENQASM 2.0;
include "qelib1.inc";
qreg q[3];
creg a[1];
creg b[1];
creg out[1];
ry(1.1) q[0];
rz(0.7) q[0];
h q[1];
cx q[1], q[2];
cx q[0], q[1];
h q[0];
measure q[0] -> a[0];
measure q[1] -> b[0];
if (b == 1) x q[2];
if (a == 1) z q[2];
