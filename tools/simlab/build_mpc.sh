set -e
cd /opt/sp
PY=/opt/venv312/bin/python
/root/.local/bin/uv pip install -q --python $PY casadi cython future-fstrings
export PYTHONPATH=/opt/sp:/opt/sp/third_party/acados
export ACADOS_SOURCE_DIR=/opt/sp/third_party/acados ACADOS_PYTHON_INTERFACE_PATH=/opt/sp/third_party/acados/acados_template
export PATH=/opt/sp/third_party/acados/x86_64/bin:/opt/venv312/bin:$PATH
export LD_LIBRARY_PATH=/opt/sp/third_party/acados/x86_64/lib
mkdir -p third_party/acados/bin
cd selfdrive/controls/lib/longitudinal_mpc_lib
$PY long_mpc.py
G=c_generated_code
A=/opt/sp/third_party/acados
gcc -O2 -fPIC -shared -DACADOS_WITH_QPOASES -Wno-unused -I$A/include -I$A/include/acados -I$A/include/blasfeo/include -I$A/include/hpipm/include -I$A/include/qpOASES_e \
  $G/acados_solver_long.c $G/long_model/*.c $G/long_cost/*.c $G/long_constraints/*.c \
  -L$A/x86_64/lib -lacados -lhpipm -lblasfeo -lqpOASES_e -lm -Wl,-rpath,$A/x86_64/lib -o $G/libacados_ocp_solver_long.so
cython -3 -o $G/acados_ocp_solver_pyx.c -I $G -I $A/acados_template $A/acados_template/acados_ocp_solver_pyx.pyx
PYINC=$($PY -c "import sysconfig;print(sysconfig.get_paths()['include'])")
NPINC=$($PY -c "import numpy;print(numpy.get_include())")
gcc -O2 -fPIC -shared -I$PYINC -I$NPINC -I$A/include -I$A/include/acados -I$A/include/blasfeo/include -I$A/include/hpipm/include -I$G \
  $G/acados_ocp_solver_pyx.c -L$G -lacados_ocp_solver_long -Wl,-rpath,'$ORIGIN' -Wl,-rpath,$A/x86_64/lib -o $G/acados_ocp_solver_pyx.so
touch $G/__init__.py
cd /opt/sp && $PY -c "from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc; LongitudinalMpc(); print('MPC OK')"
