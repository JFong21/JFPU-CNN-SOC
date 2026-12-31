// Grover search on 8 qubits for |11011110> (222): 12 rounds of the oracle and the diffusion.
// Each multi-controlled Z (mcz, any number of controls) is one instruction on the board.
OPENQASM 2.0;
include "qelib1.inc";
qreg q[8];
creg c[8];
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
// oracle: flip the phase of |11011110>
x q[0];
x q[5];
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q[0];
x q[5];
// diffusion: flip the phase of |00000000> between two layers of H
h q;
x q;
mcz q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7];
x q;
h q;
measure q -> c;
