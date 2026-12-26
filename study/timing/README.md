# Timing and size estimates without Vivado

Open-source synthesis (Yosys), a post-synthesis path estimator (depth.py) and, for the core
alone, place and route (nextpnr-xilinx) for the Nexys A7-100T. Results and how far to trust
them: docs/learn/31-open-source-timing.md. **Estimates, not Vivado sign-off.**

    setup.sh              build the tools into $TOOLS (default ~/fpga-tools), ~40 min
    core/run_core.sh      rv32i_core at any commit of ip/riscv-core, out of context
    core/run_core_os.sh   the core built for an OS (caches, MMU / A_EXT), via read_slang
    core/core_wrap_os.sv  its wrapper
    core/core_wrap.sv     registers every core port (nextpnr needs pins; only reg2reg paths matter)
    core/wrap.xdc         4 pins and the 100 MHz clock for core_wrap
    soc/run_soc.sh        the detector build (nexys_a7_det_top, WMEM=1) through synthesis
    soc/mig_stub.sv       stands in for the MIG: makes ui_clk, loops the app port (MIG not counted)
    soc/prims.sv          black boxes so read_slang can elaborate the board top
    soc/mk_est_copies.py  estimation-only copies of the board top and video_eth (Yosys limits)
    llm/run_mve.sh        the language model's matrix-vector engine alone
    llm/run_llm_top.sh    the language model's board build (nexys_a7_llm_top, guide 47)
    depth.py              worst register-to-register paths on a synth_xilinx JSON netlist
    group.py              depth.py output -> worst path per (start block, end block)
    hier.py               per-block LUT/FF/DSP/BRAM table from a hierarchical stat
    crit.py               names the start/end registers of nextpnr's critical path
    results/              the numbers in the guide

Outputs go to build/timing/. depth.py's "raw" nanoseconds x 0.865 ~ Vivado's post-synth
estimate (calibrated on the core, results/calibration.csv).
