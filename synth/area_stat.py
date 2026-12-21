import re, sys
t = open(sys.argv[1]).read()
area = float(re.search(r"Chip area for (?:top )?module.*?:\s*([\d.]+)", t).group(1))
cells = flops = macros = 0
for m in re.finditer(r"^\s+(\d+)\s+(\S+)\s+(sg13g2_\S+|RM_IHPSG13\S+)\s*$", t, re.M):
    n, name = int(m.group(1)), m.group(3)
    if name.startswith("RM_"):
        macros += n
    else:
        cells += n
        if "_df" in name or "_sdf" in name or "_dl" in name:
            flops += n
U = (1.3 * area + 1.05 * 178696) / 1208170
print(f"{sys.argv[2]:12s} cells={cells} flops={flops} cell_area_um2={area:.0f} macros={macros} U(2x256x32+512x32)={U:.3f}  [{sys.argv[3]}]")
