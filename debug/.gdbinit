python
import sys
sys.path.insert(0, 'EIGEN_PRINTERS_PATH')
from printers import register_eigen_printers
register_eigen_printers(None)
end