"""Insert counters into the pinned, hash-verified upstream source in the build directory."""
from pathlib import Path
import shutil
import sys

source = Path(sys.argv[1])
shutil.copyfile(Path(__file__).with_name('counter.hpp'), source.with_name('counter.hpp'))
code = source.read_text()
include = '#include "nav2_navfn_planner/navfn.hpp"'
assert code.count(include)==1
code = code.replace(include, include+'\n#include "counter.hpp"')
line = '  COSTTYPE * cm = costarr;'
assert code.count(line)==1
code = code.replace(line, '  gpl_trace::counter.reset(cmap, ns);\n'+line)
for method, flag in [('updateCell','false'), ('updateCellAstar','true')]:
    line = '      '+method+'(*pb++);'
    assert code.count(line)==1
    code = code.replace(line, '      ++gpl_trace::counter.visits.at(*pb);\n'+line)
    end = code.index('  RCLCPP_DEBUG(', code.index(line))
    code = code[:end]+f'  gpl_trace::counter.save({flag}, nx, ny, goal, start, nc);\n'+code[end:]
source.write_text(code)
