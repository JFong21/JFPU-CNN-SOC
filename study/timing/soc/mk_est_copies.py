# mk_est_copies.py <soc repo> <outdir> [top]: estimation-only copies of two files Yosys can't take
# as is. top: det (default, -> det_top_est.sv), llm or learn (board/nexys_a7_<top>_top.sv -> <top>_top_est.sv)
import re, sys
R, O = sys.argv[1], sys.argv[2]
top = sys.argv[3] if len(sys.argv) > 3 else "det"
s = open(f"{R}/board/nexys_a7_{top}_top.sv").read()
i = s.index("MMCME2_BASE #("); j = s.index(") u_mmcm", i)
s = s[:i] + re.sub(r"\((\d+)\.\d+\)", r"(\1)", s[i:j]) + s[j:]
old = "always_ff @(posedge clk or negedge CPU_RESETN or negedge locked) begin\n        if (!CPU_RESETN || !locked)"
assert old in s
s = s.replace(old, "wire rst_any_n = CPU_RESETN & locked;\n    always_ff @(posedge clk or negedge rst_any_n) begin\n        if (!rst_any_n)")
open(f"{O}/{top}_top_est.sv", "w").write(s)
s = open(f"{R}/rtl/video_eth.sv").read()
i = s.index("module tdp_ram2"); j = s.index("endmodule", i)
b = s[i:j].replace("a_rdata <= mem[a_addr];", "if (a_we == 4'd0) a_rdata <= mem[a_addr];") \
          .replace("b_rdata <= mem[b_addr];", "if (b_we == 4'd0) b_rdata <= mem[b_addr];")
assert b != s[i:j]
open(f"{O}/video_eth_est.sv", "w").write(s[:i] + b + s[j:])
